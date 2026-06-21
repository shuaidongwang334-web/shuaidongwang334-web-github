import os

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    delivery_dir = get_package_share_directory('fishbot_delivery')
    navigation_dir = get_package_share_directory('fishbot_navigation2')
    description_dir = get_package_share_directory('fishbot_description')

    points_file = os.path.join(delivery_dir, 'config', 'delivery_points.yaml')
    map_file = os.path.join(navigation_dir, 'maps', 'delivery_map.yaml')
    params_file = os.path.join(navigation_dir, 'config', 'nav2_params.yaml')

    auto_confirm_after = launch.substitutions.LaunchConfiguration('auto_confirm_after', default='8.0')

    gazebo_launch = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(description_dir, 'launch', 'gazebo_delivery.launch.py')))

    nav2_launch = launch.actions.TimerAction(
        period=8.0,
        actions=[launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(navigation_dir, 'launch', 'navigation2.launch.py')),
            launch_arguments={
                'map': map_file,
                'params_file': params_file,
                'use_sim_time': 'true',
                'autostart': 'true',
            }.items())])

    initial_pose_node = launch.actions.TimerAction(
        period=14.0,
        actions=[launch_ros.actions.Node(
            package='fishbot_delivery',
            executable='initial_pose_publisher',
            name='initial_pose_publisher',
            output='screen',
            parameters=[{'use_sim_time': True, 'x': -5.4, 'y': -3.6, 'yaw': 0.0, 'publish_count': 60, 'period': 1.0}])])

    delivery_nodes = launch.actions.TimerAction(
        period=25.0,
        actions=[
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
                    'start_delay': 1.0,
                }]),
            launch_ros.actions.Node(
                package='fishbot_delivery',
                executable='notice_printer',
                name='notice_printer',
                output='screen',
                parameters=[{'use_sim_time': True}]),
        ])

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            'auto_confirm_after',
            default_value='8.0',
            description='自动演示取件等待秒数；设为0则需要手动发布 /pickup_done'),
        gazebo_launch,
        nav2_launch,
        initial_pose_node,
        delivery_nodes,
    ])
