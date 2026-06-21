import os

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('fishbot_perception_3d')
    params = os.path.join(pkg_dir, 'config', 'perception_3d.yaml')

    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='fishbot_perception_3d',
            executable='pointcloud_filter_node',
            name='pointcloud_filter_node',
            output='screen',
            parameters=[params]),
        launch_ros.actions.Node(
            package='fishbot_perception_3d',
            executable='traversability_grid_node',
            name='traversability_grid_node',
            output='screen',
            parameters=[params]),
    ])
