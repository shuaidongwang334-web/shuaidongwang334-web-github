#!/usr/bin/env python3
import math
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class TraversabilityGridNode(Node):
    """Build a simple 2.5D traversability grid from point cloud height variation.

    说明：这是课程/仿真级实现。真实机器人应使用 TF 将点云变换到 map/odom，
    并使用更稳定的地面分割与坡度估计算法。
    """

    def __init__(self):
        super().__init__('traversability_grid_node')
        self.declare_parameter('input_topic', '/points_filtered')
        self.declare_parameter('grid_topic', '/traversability_grid')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('resolution', 0.20)
        self.declare_parameter('width_m', 50.0)
        self.declare_parameter('height_m', 36.0)
        self.declare_parameter('origin_x', -25.0)
        self.declare_parameter('origin_y', -18.0)
        self.declare_parameter('max_step_height', 0.10)
        self.declare_parameter('max_slope_deg', 15.0)
        self.declare_parameter('publish_rate', 2.0)

        self.input_topic = self.get_parameter('input_topic').value
        self.grid_topic = self.get_parameter('grid_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.resolution = float(self.get_parameter('resolution').value)
        self.width_m = float(self.get_parameter('width_m').value)
        self.height_m = float(self.get_parameter('height_m').value)
        self.origin_x = float(self.get_parameter('origin_x').value)
        self.origin_y = float(self.get_parameter('origin_y').value)
        self.max_step_height = float(self.get_parameter('max_step_height').value)
        self.max_slope_deg = float(self.get_parameter('max_slope_deg').value)
        self.width = int(self.width_m / self.resolution)
        self.height = int(self.height_m / self.resolution)
        self.cells: Dict[Tuple[int, int], List[float]] = {}

        self.pub = self.create_publisher(OccupancyGrid, self.grid_topic, 1)
        self.sub = self.create_subscription(PointCloud2, self.input_topic, self.cloud_callback, 10)
        self.timer = self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self.publish_grid)
        self.get_logger().info(f'可通行栅格启动：{self.input_topic} -> {self.grid_topic}')

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        mx = int(math.floor((x - self.origin_x) / self.resolution))
        my = int(math.floor((y - self.origin_y) / self.resolution))
        return mx, my

    def cloud_callback(self, msg: PointCloud2):
        cells: Dict[Tuple[int, int], List[float]] = {}
        try:
            for p in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
                x, y, z = float(p[0]), float(p[1]), float(p[2])
                # 仿真简化：假设点云已经在 map/odom 平面坐标下；真实项目应先做 TF 变换。
                mx, my = self.world_to_grid(x, y)
                if 0 <= mx < self.width and 0 <= my < self.height:
                    cells.setdefault((mx, my), []).append(z)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'可通行栅格点云解析失败：{exc}')
            return
        self.cells = cells

    def publish_grid(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.orientation.w = 1.0
        data = [0] * (self.width * self.height)

        for (mx, my), zs in self.cells.items():
            if not zs:
                continue
            zmin = min(zs)
            zmax = max(zs)
            height_diff = zmax - zmin
            cost = 0
            if height_diff > self.max_step_height:
                cost = 100
            elif height_diff > self.max_step_height * 0.5:
                cost = 60
            idx = my * self.width + mx
            if 0 <= idx < len(data):
                data[idx] = cost

        msg.data = data
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = TraversabilityGridNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
