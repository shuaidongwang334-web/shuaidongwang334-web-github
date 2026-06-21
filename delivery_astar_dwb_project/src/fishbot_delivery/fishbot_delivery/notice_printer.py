import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class NoticePrinter(Node):
    def __init__(self):
        super().__init__('notice_printer')
        self.create_subscription(String, 'delivery_notice', self.notice_callback, 10)
        self.create_subscription(String, 'delivery_state', self.state_callback, 10)
        self.get_logger().info('通知显示节点已启动，监听 /delivery_notice 和 /delivery_state。')

    def notice_callback(self, msg):
        self.get_logger().warn('[用户通知] ' + msg.data)

    def state_callback(self, msg):
        self.get_logger().info('[配送状态] ' + msg.data)


def main(args=None):
    rclpy.init(args=args)
    node = NoticePrinter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
