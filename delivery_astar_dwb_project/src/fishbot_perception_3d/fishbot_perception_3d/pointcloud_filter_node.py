#!/usr/bin/env python3
import math
from typing import Dict, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class PointCloudFilterNode(Node):
    """Filter simulated 3D LiDAR points and split obstacle points.

    这个节点只做轻量级处理：距离裁剪、高度裁剪、体素降采样。
    真实项目里可以把这里替换成 PCL/点云分割算法。
    """

    def __init__(self):
        super().__init__('pointcloud_filter_node')
        self.declare_parameter('input_topic', '/points_raw')
        self.declare_parameter('filtered_topic', '/points_filtered')
        self.declare_parameter('obstacle_topic', '/points_obstacles')
        self.declare_parameter('max_range', 10.0)
        self.declare_parameter('min_range', 0.20)
        self.declare_parameter('min_z', -1.2)
        self.declare_parameter('max_z', 2.0)
        self.declare_parameter('obstacle_min_z', -0.35)
        self.declare_parameter('obstacle_max_z', 1.7)
        self.declare_parameter('voxel_size', 0.08)
        self.declare_parameter('max_points_per_cloud', 35000)

        self.input_topic = self.get_parameter('input_topic').value
        self.filtered_topic = self.get_parameter('filtered_topic').value
        self.obstacle_topic = self.get_parameter('obstacle_topic').value
        self.max_range = float(self.get_parameter('max_range').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.min_z = float(self.get_parameter('min_z').value)
        self.max_z = float(self.get_parameter('max_z').value)
        self.obstacle_min_z = float(self.get_parameter('obstacle_min_z').value)
        self.obstacle_max_z = float(self.get_parameter('obstacle_max_z').value)
        self.voxel_size = float(self.get_parameter('voxel_size').value)
        self.max_points_per_cloud = int(self.get_parameter('max_points_per_cloud').value)

        self.pub_filtered = self.create_publisher(PointCloud2, self.filtered_topic, 10)
        self.pub_obstacles = self.create_publisher(PointCloud2, self.obstacle_topic, 10)
        self.sub = self.create_subscription(PointCloud2, self.input_topic, self.cloud_callback, 10)
        self.get_logger().info(f'3D点云滤波启动：{self.input_topic} -> {self.filtered_topic}, {self.obstacle_topic}')

    def voxel_key(self, x: float, y: float, z: float) -> Tuple[int, int, int]:
        v = self.voxel_size
        return (int(math.floor(x / v)), int(math.floor(y / v)), int(math.floor(z / v)))

    def cloud_callback(self, msg: PointCloud2):
        voxels: Dict[Tuple[int, int, int], Tuple[float, float, float]] = {}
        obstacle_voxels: Dict[Tuple[int, int, int], Tuple[float, float, float]] = {}

        try:
            iterator = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            for p in iterator:
                x, y, z = float(p[0]), float(p[1]), float(p[2])
                r = math.sqrt(x * x + y * y + z * z)
                if r < self.min_range or r > self.max_range:
                    continue
                if z < self.min_z or z > self.max_z:
                    continue
                k = self.voxel_key(x, y, z)
                if k not in voxels:
                    voxels[k] = (x, y, z)
                if self.obstacle_min_z <= z <= self.obstacle_max_z:
                    if k not in obstacle_voxels:
                        obstacle_voxels[k] = (x, y, z)
                if len(voxels) >= self.max_points_per_cloud:
                    break
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'点云解析失败：{exc}')
            return

        header = msg.header
        filtered_points = list(voxels.values())
        obstacle_points = list(obstacle_voxels.values())
        self.pub_filtered.publish(point_cloud2.create_cloud_xyz32(header, filtered_points))
        self.pub_obstacles.publish(point_cloud2.create_cloud_xyz32(header, obstacle_points))


def main():
    rclpy.init()
    node = PointCloudFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
