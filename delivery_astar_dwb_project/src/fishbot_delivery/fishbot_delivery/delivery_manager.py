import math
import os
from dataclasses import dataclass
from typing import List, Optional

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


@dataclass
class DeliveryPoint:
    name: str
    x: float
    y: float
    yaw: float
    receiver: str = ''
    message: str = ''
    need_pickup: bool = True


def yaw_to_quaternion(yaw: float):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def parse_bool(value, default=True):
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    return str(value).strip().lower() in ('1', 'true', 'yes', 'y', '是')


class DeliveryManager(Node):
    """无人快递小车多点导航任务节点。稳定版逻辑：
    1. 先等待 NavigateToPose 动作服务器；
    2. 再等待 map -> base_footprint TF，确保 AMCL 已经发布定位；
    3. 按 yaml 顺序执行过渡点和取件点；
    4. need_pickup=false 的点只导航，不提示取件；
    5. need_pickup=true 的点到达后发布取件通知；
    6. 导航失败时暂停在当前目标，不误跳到下一个点。
    """

    def __init__(self):
        super().__init__('delivery_manager')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('auto_confirm_after', 8.0)
        self.declare_parameter('return_to_depot', True)
        self.declare_parameter('start_delay', 5.0)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('tf_wait_timeout', 0.2)

        self.frame_id = str(self.get_parameter('frame_id').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.auto_confirm_after = float(self.get_parameter('auto_confirm_after').value)
        self.return_to_depot = bool(self.get_parameter('return_to_depot').value)
        self.start_delay = float(self.get_parameter('start_delay').value)
        self.tf_wait_timeout = float(self.get_parameter('tf_wait_timeout').value)

        waypoints_file = str(self.get_parameter('waypoints_file').value)
        if not waypoints_file:
            raise RuntimeError('参数 waypoints_file 不能为空。')

        self.delivery_points, self.depot = self.load_points(waypoints_file)
        if not self.delivery_points:
            raise RuntimeError('配送点配置文件中没有 waypoints。')

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.notice_pub = self.create_publisher(String, 'delivery_notice', 10)
        self.state_pub = self.create_publisher(String, 'delivery_state', 10)
        self.pickup_sub = self.create_subscription(Bool, 'pickup_done', self.pickup_callback, 10)

        self.index = -1
        self.current_point: Optional[DeliveryPoint] = None
        self.current_goal_handle = None
        self.waiting_for_pickup = False
        self.wait_start_time = None
        self.returning = False
        self.task_started = False
        self.task_finished = False
        self.failed = False
        self.last_feedback_log_time = self.get_clock().now()
        self.last_wait_log_time = self.get_clock().now()

        self.timer = self.create_timer(1.0, self.timer_callback)
        self.get_logger().info('无人快递任务节点已启动，正在等待 Nav2 与 AMCL 定位就绪...')

    def load_points(self, yaml_path: str):
        if not os.path.exists(yaml_path):
            raise FileNotFoundError(f'找不到配送点配置文件: {yaml_path}')
        with open(yaml_path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}

        points: List[DeliveryPoint] = []
        for item in data.get('waypoints', []):
            if item is None:
                continue
            points.append(DeliveryPoint(
                name=str(item.get('name', '未命名导航点')),
                x=float(item['x']),
                y=float(item['y']),
                yaw=float(item.get('yaw', 0.0)),
                receiver=str(item.get('receiver', '')),
                message=str(item.get('message', '快递到了，请取件。')),
                need_pickup=parse_bool(item.get('need_pickup', True), default=True),
            ))

        depot = None
        depot_data = data.get('depot')
        if depot_data:
            depot = DeliveryPoint(
                name=str(depot_data.get('name', '快递驿站')),
                x=float(depot_data['x']),
                y=float(depot_data['y']),
                yaw=float(depot_data.get('yaw', 0.0)),
                message='全部快递配送完成，返回快递驿站。',
                need_pickup=False,
            )
        return points, depot

    def make_pose(self, point: DeliveryPoint) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(point.x)
        pose.pose.position.y = float(point.y)
        pose.pose.position.z = 0.0
        qz, qw = yaw_to_quaternion(float(point.yaw))
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def publish_state(self, text: str):
        msg = String(); msg.data = text
        self.state_pub.publish(msg)
        self.get_logger().info(text)

    def publish_notice(self, text: str):
        msg = String(); msg.data = text
        self.notice_pub.publish(msg)
        self.get_logger().warn(text)

    def nav_ready(self) -> bool:
        now = self.get_clock().now()
        if not self.nav_client.server_is_ready():
            if (now - self.last_wait_log_time).nanoseconds / 1e9 > 3.0:
                self.last_wait_log_time = now
                self.get_logger().info('等待 /navigate_to_pose 动作服务器...')
            return False
        try:
            self.tf_buffer.lookup_transform(
                self.frame_id,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=self.tf_wait_timeout))
        except TransformException:
            if (now - self.last_wait_log_time).nanoseconds / 1e9 > 3.0:
                self.last_wait_log_time = now
                self.get_logger().info(f'等待定位 TF：{self.frame_id} -> {self.base_frame}。如果一直等待，请检查 /amcl 是否 active。')
            return False
        return True

    def timer_callback(self):
        if self.task_finished or self.failed:
            return
        now = self.get_clock().now()

        if not self.task_started:
            if now.nanoseconds / 1e9 < self.start_delay:
                return
            if not self.nav_ready():
                return
            self.task_started = True
            self.publish_state('开始执行无人快递多点配送任务。')
            self.start_next_point()
            return

        if self.waiting_for_pickup and self.auto_confirm_after > 0.0:
            elapsed = (now - self.wait_start_time).nanoseconds / 1e9
            if elapsed >= self.auto_confirm_after:
                self.finish_pickup('自动演示：模拟用户已取件。')

    def start_next_point(self):
        self.waiting_for_pickup = False
        self.current_point = None
        self.current_goal_handle = None
        self.index += 1

        if self.index < len(self.delivery_points):
            point = self.delivery_points[self.index]
            self.returning = False
            self.send_nav_goal(point, f'前往第 {self.index + 1}/{len(self.delivery_points)} 个导航点：{point.name}')
            return

        if self.return_to_depot and self.depot is not None and not self.returning:
            self.returning = True
            self.send_nav_goal(self.depot, f'全部配送点已完成，返回 {self.depot.name}')
            return

        self.task_finished = True
        self.publish_notice('全部快递配送任务完成。')
        self.publish_state('任务结束。')

    def send_nav_goal(self, point: DeliveryPoint, task_text: str):
        self.current_point = point
        self.publish_state(task_text)
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.make_pose(point)
        goal_msg.behavior_tree = ''
        future = self.nav_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if self.current_point is None:
            return
        if not goal_handle.accepted:
            self.failed = True
            self.publish_state(f'导航目标被拒绝：{self.current_point.name}。任务暂停，请检查该点是否位于白色可通行区域。')
            return
        self.current_goal_handle = goal_handle
        self.publish_state(f'导航目标已接受：{self.current_point.name}')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        now = self.get_clock().now()
        if (now - self.last_feedback_log_time).nanoseconds / 1e9 < 5.0:
            return
        self.last_feedback_log_time = now
        if self.current_point is None:
            return
        distance = getattr(feedback_msg.feedback, 'distance_remaining', None)
        if distance is not None and distance > 0.05:
            self.publish_state(f'正在前往 {self.current_point.name}，剩余距离约 {distance:.2f} m。')

    def result_callback(self, future):
        if self.current_point is None:
            return
        result = future.result()
        status = result.status
        point = self.current_point

        if status == GoalStatus.STATUS_SUCCEEDED:
            if point.need_pickup:
                self.publish_notice(f'{point.receiver}：{point.message}')
                self.publish_state(f'已到达 {point.name}，等待取件确认。')
                self.waiting_for_pickup = True
                self.wait_start_time = self.get_clock().now()
            else:
                self.publish_state(f'已通过 {point.name}。')
                self.start_next_point()
            return

        self.failed = True
        self.publish_state(f'导航失败：{point.name}，状态码 {status}。为避免误跳点，任务暂停在当前目标。')

    def pickup_callback(self, msg: Bool):
        if msg.data and self.waiting_for_pickup:
            self.finish_pickup('收到 /pickup_done=True，用户已取件。')

    def finish_pickup(self, reason: str):
        if not self.waiting_for_pickup or self.current_point is None:
            return
        point = self.current_point
        self.waiting_for_pickup = False
        self.publish_notice(f'{point.name} 取件完成，准备前往下一个导航点。')
        self.publish_state(reason)
        self.start_next_point()


def main(args=None):
    rclpy.init(args=args)
    node = DeliveryManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
