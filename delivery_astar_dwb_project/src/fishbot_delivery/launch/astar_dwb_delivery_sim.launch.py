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
    params_file = os.path.join(navigation_dir, 'config', 'nav2_params_rrt_star_mppi.yaml')
    world_file = os.path.join(description_dir, 'world', 'large_delivery_world.world')

    auto_confirm_after = launch.substitutions.LaunchConfiguration('auto_confirm_after')
    enable_dynamic_obstacles = launch.substitutions.LaunchConfiguration('enable_dynamic_obstacles')
    enable_3d_perception = launch.substitutions.LaunchConfiguration('enable_3d_perception')
    enable_safety_guard = launch.substitutions.LaunchConfiguration('enable_safety_guard')
    enable_localization_guard = launch.substitutions.LaunchConfiguration('enable_localization_guard')
    enable_costmap_fast_clear = launch.substitutions.LaunchConfiguration('enable_costmap_fast_clear')
    use_rviz = launch.substitutions.LaunchConfiguration('use_rviz')

    gazebo_launch = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(description_dir, 'launch', 'gazebo_delivery.launch.py')),
        launch_arguments={
            'world': world_file,
            'x': '-18.0',
            'y': '-12.0',
            'yaw': '0.0',
        }.items())

    # Safety guard starts before Nav2. If no /cmd_vel is present it publishes zero velocity.
    safety_guard = launch.actions.TimerAction(
        period=6.0,
        actions=[launch_ros.actions.Node(
            package='fishbot_delivery',
            executable='collision_guard',
            name='collision_guard',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'input_cmd_topic': '/cmd_vel',
                'output_cmd_topic': '/cmd_vel_safe',
                'scan_topic': '/scan',
                'control_rate': 30.0,
                'emergency_angle_deg': 14.0,
                'stop_angle_deg': 24.0,
                'slow_angle_deg': 38.0,
                'robot_radius': 0.20,
                'emergency_distance': 0.24,
                'stop_distance': 0.42,
                'slow_distance': 1.00,
                'ttc_stop': 0.90,
                'allow_turn_when_stopping': True,
                'min_turn_abs_when_stopped': 0.10,
                'spin_escape_enabled': True,
                'spin_detect_linear_max': 0.035,
                'spin_detect_angular_min': 0.42,
                'spin_detect_duration': 5.0,
                'spin_escape_duration': 1.0,
                'spin_escape_speed': -0.055,
                'spin_escape_cooldown': 8.0,
                'rear_angle_deg': 35.0,
                'rear_clear_distance': 0.70,
                'cmd_timeout': 0.50,
                'scan_timeout': 0.35,
            }])],
        condition=IfCondition(enable_safety_guard))

    dynamic_obstacles = launch.actions.TimerAction(
        period=8.0,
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
                'avoid_robot_collision': True,
                'robot_entity': 'fishbot',
                'model_states_topic': '/model_states',
                'robot_safety_radius': 1.05,
                'spawn_retry_interval': 2.0,
                'spawn_confirm_timeout': 6.0,
                'cleanup_existing': False,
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

    localization_guard = launch.actions.TimerAction(
        period=18.0,
        actions=[launch_ros.actions.Node(
            package='fishbot_delivery',
            executable='sim_localization_guard',
            name='sim_localization_guard',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'enabled': True,
                'robot_entity': 'fishbot',
                'global_frame': 'map',
                'base_frame': 'base_footprint',
                'model_states_topic': '/model_states',
                'check_rate': 2.0,
                'distance_threshold': 1.00,
                'yaw_threshold': 1.20,
                'reset_cooldown': 15.0,
                'repeat_initialpose_count': 2,
                'required_consecutive_errors': 3,
                'clear_costmaps_after_reset': True,
            }])],
        condition=IfCondition(enable_localization_guard))

    costmap_fast_clear = launch.actions.TimerAction(
        period=22.0,
        actions=[launch_ros.actions.Node(
            package='fishbot_delivery',
            executable='costmap_fast_clearer',
            name='costmap_fast_clearer',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'enabled': True,
                'local_interval': 1.0,
                'startup_delay': 25.0,
                'cmd_topic': '/cmd_vel_safe',
                'scan_topic': '/scan',
                'min_stopped_duration': 2.5,
                'front_angle_deg': 35.0,
                'front_block_distance': 0.90,
                'sector_count': 72,
                'track_angle_deg': 170.0,
                'dynamic_obstacle_distance': 1.25,
                'sector_clear_distance': 1.70,
                'min_seen_duration': 0.35,
                'clear_confirm_duration': 1.50,
                'event_recent_timeout': 8.0,
                'clear_cooldown': 8.0,
                'max_tracking_linear': 0.04,
                'max_tracking_angular': 0.12,
            }])],
        condition=IfCondition(enable_costmap_fast_clear))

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
            'enable_safety_guard', default_value='true',
            description='是否启用 /cmd_vel -> /cmd_vel_safe 安全制动层'),
        launch.actions.DeclareLaunchArgument(
            'enable_localization_guard', default_value='true',
            description='是否启用仿真 AMCL 定位补偿'),
        launch.actions.DeclareLaunchArgument(
            'enable_costmap_fast_clear', default_value='true',
            description='是否启用基于雷达时序的动态残影清理；不依赖 Gazebo 模型名称'),
        launch.actions.DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否启动 RViz'),
        gazebo_launch,
        safety_guard,
        dynamic_obstacles,
        perception_launch,
        nav2_launch,
        localization_guard,
        costmap_fast_clear,
        delivery_nodes,
    ])
