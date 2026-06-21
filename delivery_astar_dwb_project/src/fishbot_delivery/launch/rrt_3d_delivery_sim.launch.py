import os

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    delivery_dir = get_package_share_directory('fishbot_delivery')
    navigation_dir = get_package_share_directory('fishbot_navigation2')
    description_dir = get_package_share_directory('fishbot_description')
    perception_dir = get_package_share_directory('fishbot_perception_3d')

    scene_file = os.path.join(delivery_dir, 'config', 'realistic_scene.yaml')
    points_file = os.path.join(delivery_dir, 'config', 'large_delivery_points.yaml')
    map_file = os.path.join(navigation_dir, 'maps', 'large_delivery_map.yaml')
    params_file = os.path.join(navigation_dir, 'config', 'nav2_params_rrt_3d.yaml')
    world_file = os.path.join(description_dir, 'world', 'large_delivery_world.world')

    auto_confirm_after = launch.substitutions.LaunchConfiguration('auto_confirm_after')
    enable_dynamic_obstacles = launch.substitutions.LaunchConfiguration('enable_dynamic_obstacles')
    enable_3d_perception = launch.substitutions.LaunchConfiguration('enable_3d_perception')
    use_rviz = launch.substitutions.LaunchConfiguration('use_rviz')

    gazebo_launch = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(description_dir, 'launch', 'gazebo_delivery.launch.py')),
        launch_arguments={
            'world': world_file,
            'x': '-18.0',
            'y': '-12.0',
            'yaw': '0.0',
        }.items())

    dynamic_obstacles = launch.actions.TimerAction(
        period=6.0,
        actions=[launch_ros.actions.Node(
            package='fishbot_delivery',
            executable='dynamic_obstacle_manager',
            name='dynamic_obstacle_manager',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'scene_file': scene_file,
                'enabled': enable_dynamic_obstacles,
                'update_rate': 20.0,
            }])])

    perception_launch = launch.actions.TimerAction(
        period=8.0,
        actions=[launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(perception_dir, 'launch', 'perception_3d.launch.py')))],
        condition=IfCondition(enable_3d_perception))

    nav2_launch = launch.actions.TimerAction(
        period=10.0,
        actions=[launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(navigation_dir, 'launch', 'navigation2.launch.py')),
            launch_arguments={
                'map': map_file,
                'params_file': params_file,
                'use_sim_time': 'true',
                'autostart': 'true',
                'use_rviz': use_rviz,
            }.items())])

    delivery_nodes = launch.actions.TimerAction(
        period=50.0,
        actions=[
            launch_ros.actions.Node(
                package='fishbot_delivery',
                executable='notice_printer',
                name='notice_printer',
                output='screen',
                parameters=[{'use_sim_time': True}]),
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
                    'start_delay': 2.0,
                    'frame_id': 'map',
                    'base_frame': 'base_footprint',
                }]),
        ])

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            'auto_confirm_after', default_value='8.0',
            description='自动演示取件等待秒数；设为0则需要手动发布 /pickup_done'),
        launch.actions.DeclareLaunchArgument(
            'enable_dynamic_obstacles', default_value='false',
            description='是否生成动态障碍物'),
        launch.actions.DeclareLaunchArgument(
            'enable_3d_perception', default_value='false',
            description='是否启动 3D 点云处理；稳定演示默认关闭'),
        launch.actions.DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否启动 RViz'),
        gazebo_launch,
        dynamic_obstacles,
        perception_launch,
        nav2_launch,
        delivery_nodes,
    ])
