import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class PickupConsole(Node):
    def __init__(self):
        super().__init__('pickup_console')
        self.pub = self.create_publisher(Bool, 'pickup_done', 10)
        self.get_logger().info('取件确认节点已启动。终端输入 y 后回车，表示当前快递已取走。')
        thread = threading.Thread(target=self.input_loop, daemon=True)
        thread.start()

    def input_loop(self):
        while rclpy.ok():
            try:
                text = input('取件完成请输入 y 并回车：').strip().lower()
            except EOFError:
                return
            if text in ['y', 'yes', '1', 'done']:
                msg = Bool()
                msg.data = True
                self.pub.publish(msg)
                self.get_logger().info('已发布 /pickup_done=True。')


def main(args=None):
    rclpy.init(args=args)
    node = PickupConsole()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
