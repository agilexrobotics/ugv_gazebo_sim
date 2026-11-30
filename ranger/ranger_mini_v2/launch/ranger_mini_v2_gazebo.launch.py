import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_name = 'ranger_mini_v2'
    robot_name_in_model = 'ranger_mini_v2'

    pkg_share = get_package_share_directory(package_name)
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_four_ws_control = get_package_share_directory('four_ws_control')

    default_urdf_model_path = os.path.join(pkg_share, 'urdf', 'ranger_mini_gazebo.xacro')
    default_rviz_config_path = os.path.join(pkg_share, 'rviz', 'urdf.rviz')
    # The old default (worlds/neighborhood.world) does not exist in this package.
    default_world_path = os.path.join(pkg_gazebo_ros, 'worlds', 'empty.world')

    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless')
    rviz_config_file = LaunchConfiguration('rviz_config_file')
    urdf_model = LaunchConfiguration('urdf_model')
    use_rviz = LaunchConfiguration('use_rviz')
    use_simulator = LaunchConfiguration('use_simulator')
    world = LaunchConfiguration('world')

    declare_args = [
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument('headless', default_value='False',
                              description='Run without gzclient'),
        DeclareLaunchArgument('rviz_config_file', default_value=default_rviz_config_path,
                              description='Full path to the RVIZ config file to use'),
        DeclareLaunchArgument('urdf_model', default_value=default_urdf_model_path,
                              description='Absolute path to robot urdf file'),
        DeclareLaunchArgument('use_rviz', default_value='True',
                              description='Whether to start RVIZ'),
        DeclareLaunchArgument('use_simulator', default_value='True',
                              description='Whether to start the simulator'),
        DeclareLaunchArgument('world', default_value=default_world_path,
                              description='Full path to the world model file to load'),
    ]

    # ParameterValue(value_type=str) is required: without it launch_ros parses the URDF
    # text as YAML, which fails as soon as the URDF contains "key: value"-like text.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', urdf_model]), value_type=str),
            'use_sim_time': use_sim_time,
        }],
    )

    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
        condition=IfCondition(use_simulator),
        launch_arguments={'world': world}.items())

    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')),
        condition=IfCondition(PythonExpression([use_simulator, ' and not ', headless])))

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', robot_name_in_model,
                   '-topic', 'robot_description',
                   '-x', '0.0', '-y', '0.0', '-z', '0.0', '-Y', '0.0'],
        output='screen')

    # Start the controllers only after the robot (and gazebo_ros2_control) is in Gazebo;
    # otherwise the spawners can time out while gzserver is still loading.
    controller_spawners = [
        Node(package='controller_manager', executable='spawner', arguments=[name])
        for name in ('joint_state_broadcaster',
                     'forward_position_controller',
                     'forward_velocity_controller')
    ]
    start_controllers = RegisterEventHandler(
        OnProcessExit(target_action=spawn_entity, on_exit=controller_spawners))

    four_ws_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_four_ws_control, 'launch', 'four_ws_control.launch.py')))

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}])

    return LaunchDescription(declare_args + [
        gazebo_server,
        gazebo_client,
        robot_state_publisher,
        spawn_entity,
        start_controllers,
        four_ws_control,
        rviz,
    ])
