import os

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    fishbot_navigation2_dir = get_package_share_directory('fishbot_navigation2')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    default_map = os.path.join(fishbot_navigation2_dir, 'maps', 'delivery_map.yaml')
    default_params = os.path.join(fishbot_navigation2_dir, 'config', 'nav2_params.yaml')
    default_rviz = os.path.join(nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')

    use_sim_time = launch.substitutions.LaunchConfiguration('use_sim_time')
    map_yaml_path = launch.substitutions.LaunchConfiguration('map')
    nav2_param_path = launch.substitutions.LaunchConfiguration('params_file')
    autostart = launch.substitutions.LaunchConfiguration('autostart')
    use_rviz = launch.substitutions.LaunchConfiguration('use_rviz')

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use simulation clock'),
        launch.actions.DeclareLaunchArgument(
            'map', default_value=default_map,
            description='Full path to map yaml file'),
        launch.actions.DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Full path to Nav2 params yaml file'),
        launch.actions.DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically configure and activate Nav2 lifecycle nodes'),
        launch.actions.DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz'),

        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': map_yaml_path,
                'use_sim_time': use_sim_time,
                'params_file': nav2_param_path,
                'autostart': autostart,
                'slam': 'False',
                # 关闭组合容器，调试时每个 Nav2 节点单独显示日志，报错更清楚。
                'use_composition': 'False',
            }.items(),
        ),

        launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', default_rviz],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=launch.conditions.IfCondition(use_rviz)),
    ])
