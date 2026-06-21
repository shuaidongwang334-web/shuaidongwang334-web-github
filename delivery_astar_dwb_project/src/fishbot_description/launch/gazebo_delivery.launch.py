import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    robot_name_in_model = 'fishbot'
    pkg_dir = get_package_share_directory('fishbot_description')
    default_model_path = pkg_dir + '/urdf/fishbot/fishbot.urdf.xacro'
    default_world_path = pkg_dir + '/world/delivery_world.world'

    model_arg = launch.actions.DeclareLaunchArgument(
        name='model', default_value=str(default_model_path),
        description='URDF/Xacro model path')
    world_arg = launch.actions.DeclareLaunchArgument(
        name='world', default_value=str(default_world_path),
        description='Gazebo world path')
    x_arg = launch.actions.DeclareLaunchArgument('x', default_value='-5.4')
    y_arg = launch.actions.DeclareLaunchArgument('y', default_value='-3.6')
    yaw_arg = launch.actions.DeclareLaunchArgument('yaw', default_value='0.0')

    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(['xacro ', launch.substitutions.LaunchConfiguration('model')]),
        value_type=str)

    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    launch_gazebo = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource([get_package_share_directory('gazebo_ros'), '/launch', '/gazebo.launch.py']),
        launch_arguments={'world': launch.substitutions.LaunchConfiguration('world'), 'verbose': 'true'}.items())

    spawn_entity_node = launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', '/robot_description',
            '-entity', robot_name_in_model,
            '-x', launch.substitutions.LaunchConfiguration('x'),
            '-y', launch.substitutions.LaunchConfiguration('y'),
            '-z', '0.08',
            '-Y', launch.substitutions.LaunchConfiguration('yaw')
        ],
        output='screen')

    load_joint_state_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
             'fishbot_joint_state_broadcaster'],
        output='screen')

    load_diff_drive_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
             'fishbot_diff_drive_controller'],
        output='screen')

    return launch.LaunchDescription([
        model_arg,
        world_arg,
        x_arg,
        y_arg,
        yaw_arg,
        robot_state_publisher_node,
        launch_gazebo,
        spawn_entity_node,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=spawn_entity_node,
                on_exit=[load_joint_state_controller])),
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=load_joint_state_controller,
                on_exit=[load_diff_drive_controller])),
    ])
