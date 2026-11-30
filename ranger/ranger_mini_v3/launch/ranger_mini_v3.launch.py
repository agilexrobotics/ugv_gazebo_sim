import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    default_world = os.path.join(
        get_package_share_directory('gazebo_ros'), 'worlds', 'empty.world')

    gazebo_simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={'world': LaunchConfiguration('world'), 'verbose': 'true'}.items()
    )

    spawn_car = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ranger_mini_v3'),
                         'launch', 'ranger_mini_v3_spawn.launch.py')
        ]),
        launch_arguments={
            'start_x': '0',
            'start_y': '0',
            'start_z': '0',
            'start_yaw': '0',
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Full path to the Gazebo world file'),
        gazebo_simulator,
        spawn_car,
    ])
