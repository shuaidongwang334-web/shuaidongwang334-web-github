#!/usr/bin/env python3
"""Simulation-only AMCL compensation node.

When a Gazebo collision pushes the robot, Gazebo's true model pose can jump
while AMCL still believes the robot is elsewhere. This node compares Gazebo
truth with the map->base_footprint TF and republishes /initialpose when the
error is too large. This is only for simulation debugging and demonstration.
"""
import math
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node

from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.srv import ClearEntireCostmap

import tf2_ros


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float):
    from geometry_msgs.msg import Quaternion
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


class SimLocalizationGuard(Node):
    def __init__(self):
        super().__init__('sim_localization_guard')

        self.declare_parameter('enabled', True)
        self.declare_parameter('robot_entity', 'fishbot')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('model_states_topic', '/model_states')
        self.declare_parameter('check_rate', 2.0)
        self.declare_parameter('distance_threshold', 0.65)
        self.declare_parameter('yaw_threshold', 0.85)
        self.declare_parameter('reset_cooldown', 6.0)
        self.declare_parameter('repeat_initialpose_count', 5)
        self.declare_parameter('clear_costmaps_after_reset', True)
        self.declare_parameter('required_consecutive_errors', 3)

        self.enabled = bool(self.get_parameter('enabled').value)
        self.robot_entity = str(self.get_parameter('robot_entity').value)
        self.global_frame = str(self.get_parameter('global_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.model_states_topic = str(self.get_parameter('model_states_topic').value)
        self.check_rate = max(float(self.get_parameter('check_rate').value), 0.5)
        self.distance_threshold = float(self.get_parameter('distance_threshold').value)
        self.yaw_threshold = float(self.get_parameter('yaw_threshold').value)
        self.reset_cooldown = float(self.get_parameter('reset_cooldown').value)
        self.repeat_count = int(self.get_parameter('repeat_initialpose_count').value)
        self.clear_after_reset = bool(self.get_parameter('clear_costmaps_after_reset').value)
        self.required_consecutive_errors = int(self.get_parameter('required_consecutive_errors').value)
        self.error_count = 0

        self.true_pose = None
        self.last_reset_time = None
        self.pending_initialpose = []

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(ModelStates, self.model_states_topic, self.on_model_states, 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.safe_cmd_pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.local_clear_client = self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.global_clear_client = self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.timer = self.create_timer(1.0 / self.check_rate, self.on_timer)

        if self.enabled:
            self.get_logger().info(f'仿真定位补偿节点已启动：监测 Gazebo 真值与 AMCL/TF 偏差，model_states={self.model_states_topic}。')
        else:
            self.get_logger().info('仿真定位补偿节点已关闭。')

    def on_model_states(self, msg: ModelStates):
        try:
            idx = msg.name.index(self.robot_entity)
        except ValueError:
            return
        self.true_pose = msg.pose[idx]

    def estimated_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            trans = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05),
            )
        except Exception:
            return None
        x = trans.transform.translation.x
        y = trans.transform.translation.y
        yaw = quat_to_yaw(trans.transform.rotation)
        return x, y, yaw

    def true_pose_xyyaw(self) -> Optional[Tuple[float, float, float]]:
        if self.true_pose is None:
            return None
        return (
            float(self.true_pose.position.x),
            float(self.true_pose.position.y),
            quat_to_yaw(self.true_pose.orientation),
        )

    def publish_initial_pose(self, x: float, y: float, yaw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation = yaw_to_quat(yaw)
        cov = [0.0] * 36
        cov[0] = 0.04
        cov[7] = 0.04
        cov[35] = 0.10
        msg.pose.covariance = cov
        self.initialpose_pub.publish(msg)

    def clear_costmaps(self):
        if not self.clear_after_reset:
            return
        req = ClearEntireCostmap.Request()
        if self.local_clear_client.service_is_ready():
            self.local_clear_client.call_async(req)
        if self.global_clear_client.service_is_ready():
            self.global_clear_client.call_async(req)

    def on_timer(self):
        if not self.enabled:
            return

        # Repeat /initialpose a few times to make AMCL accept it reliably.
        if self.pending_initialpose:
            x, y, yaw, n = self.pending_initialpose[0]
            self.publish_initial_pose(x, y, yaw)
            n -= 1
            if n <= 0:
                self.pending_initialpose.pop(0)
            else:
                self.pending_initialpose[0] = (x, y, yaw, n)
            return

        true_pose = self.true_pose_xyyaw()
        est_pose = self.estimated_pose()
        if true_pose is None or est_pose is None:
            return

        tx, ty, tyaw = true_pose
        ex, ey, eyaw = est_pose
        dist_err = math.hypot(tx - ex, ty - ey)
        yaw_err = abs(angle_diff(tyaw, eyaw))

        now = self.get_clock().now()
        if self.last_reset_time is not None:
            elapsed = (now - self.last_reset_time).nanoseconds / 1e9
            if elapsed < self.reset_cooldown:
                return

        if dist_err > self.distance_threshold or yaw_err > self.yaw_threshold:
            self.error_count += 1
        else:
            self.error_count = 0
            return

        if self.error_count >= self.required_consecutive_errors:
            self.error_count = 0
            self.get_logger().error(
                f'检测到 AMCL/仿真位姿偏差过大，执行补偿：dist={dist_err:.2f}m, yaw={yaw_err:.2f}rad, '
                f'true=({tx:.2f},{ty:.2f}), amcl=({ex:.2f},{ey:.2f})'
            )
            # Stop robot before resetting localization.
            self.cmd_pub.publish(Twist())
            self.safe_cmd_pub.publish(Twist())
            self.pending_initialpose.append((tx, ty, tyaw, self.repeat_count))
            self.clear_costmaps()
            self.last_reset_time = now


def main(args=None):
    rclpy.init(args=args)
    node = SimLocalizationGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
