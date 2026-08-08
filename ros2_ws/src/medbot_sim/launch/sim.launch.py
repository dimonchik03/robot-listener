import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_sim = get_package_share_directory('medbot_sim')
    pkg_desc = get_package_share_directory('medbot_description')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    world = os.path.join(pkg_sim, 'worlds', 'apartment.sdf')
    headless = LaunchConfiguration('headless')

    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')),
        condition=IfCondition(headless),
        launch_arguments={
            'gz_args': f'-r -s --headless-rendering {world}'
        }.items(),
    )
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')),
        condition=UnlessCondition(headless),
        launch_arguments={'gz_args': f'-r {world}'}.items(),
    )

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(pkg_desc, 'urdf', 'medbot.urdf.xacro')]),
        value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'medbot',
            '-x', '-0.5', '-y', '-1.8', '-z', '0.05',
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_sim, 'config', 'bridge.yaml'),
            'use_sim_time': True,
        }],
        output='screen',
    )

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        parameters=[{
            'port': 8765,
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        gz_headless,
        gz_gui,
        robot_state_publisher,
        spawn,
        bridge,
        foxglove,
    ])
