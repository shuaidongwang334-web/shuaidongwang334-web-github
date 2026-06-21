import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


def yaw_to_quaternion(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__('initial_pose_publisher')
        self.declare_parameter('x', -5.4)
        self.declare_parameter('y', -3.6)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('publish_count', 60)
        self.declare_parameter('period', 1.0)

        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        self.yaw = float(self.get_parameter('yaw').value)
        self.publish_count = int(self.get_parameter('publish_count').value)
        self.sent = 0

        self.pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.timer = self.create_timer(float(self.get_parameter('period').value), self.timer_callback)
        self.get_logger().info('准备发布 AMCL 初始位姿 /initialpose。')

    def timer_callback(self):
        if self.sent >= self.publish_count:
            self.get_logger().info('初始位姿发布完成。')
            self.destroy_timer(self.timer)
            return

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        # 使用 0 时间戳，让 TF 使用最新可用变换，避免 AMCL 报 extrapolation into the future。
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        qz, qw = yaw_to_quaternion(self.yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self.pub.publish(msg)
        self.sent += 1
        self.get_logger().info(f'发布初始位姿 {self.sent}/{self.publish_count}: x={self.x:.2f}, y={self.y:.2f}, yaw={self.yaw:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
