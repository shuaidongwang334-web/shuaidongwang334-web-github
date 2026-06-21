import os

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('fishbot_delivery')
    points_file = os.path.join(pkg_dir, 'config', 'delivery_points.yaml')

    auto_confirm_after = launch.substitutions.LaunchConfiguration('auto_confirm_after', default='0.0')
    start_delay = launch.substitutions.LaunchConfiguration('start_delay', default='3.0')

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            'auto_confirm_after',
            default_value='0.0',
            description='>0 表示自动等待指定秒数后模拟取件完成；0 表示必须手动发布 /pickup_done'),
        launch.actions.DeclareLaunchArgument(
            'start_delay',
            default_value='3.0',
            description='任务启动前等待时间，给 Nav2 一点初始化时间'),

        launch_ros.actions.Node(
            package='fishbot_delivery',
            executable='delivery_manager',
            name='delivery_manager',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'waypoints_file': points_file,
                'auto_confirm_after': auto_confirm_after,
                'return_to_depot': True,
                'start_delay': start_delay,
            }]),

        launch_ros.actions.Node(
            package='fishbot_delivery',
            executable='notice_printer',
            name='notice_printer',
            output='screen',
            parameters=[{'use_sim_time': True}]),
    ])
