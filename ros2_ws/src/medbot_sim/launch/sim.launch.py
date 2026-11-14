import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_sim = get_package_share_directory('medbot_sim')
    pkg_desc = get_package_share_directory('medbot_description')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    world = os.path.join(pkg_sim, 'worlds', 'apartment.sdf')
    headless = LaunchConfiguration('headless')
    scan_model = LaunchConfiguration('scan_model')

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

    # The bridge delivers the ideal Gazebo scan on /scan_raw; this node applies
    # the X3's range-proportional noise and dark-surface dropout and republishes
    # /scan. Everything downstream keeps pointing at /scan, exactly as it will on
    # hardware where the real driver publishes it directly.
    scan_noise = Node(
        package='medbot_sim',
        executable='x3_scan_noise_node.py',
        arguments=[],
        parameters=[{'use_sim_time': True}],
        condition=UnlessCondition(PythonExpression(["'", scan_model, "' == 'ideal'"])),
        output='screen',
    )
    scan_passthrough = Node(
        package='medbot_sim',
        executable='x3_scan_noise_node.py',
        arguments=['--ideal'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(PythonExpression(["'", scan_model, "' == 'ideal'"])),
        output='screen',
    )

    gt_pose = Node(
        package='medbot_sim',
        executable='gt_pose_node.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # SLAM maps from /scan_static: /scan without the person models, so people
    # placed for a trial never become permanent obstacles in /map. Everything
    # that perceives people keeps the full /scan (see people_mask.py).
    scan_static = Node(
        package='medbot_sim',
        executable='scan_static_node.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    person_spawner = Node(
        package='medbot_sim',
        executable='person_spawner_node.py',
        parameters=[{'use_sim_time': True}],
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
        # 'x3' (default) applies the measured-class sensor model; 'ideal' is the
        # control arm for the sim-fidelity comparison in the thesis.
        DeclareLaunchArgument('scan_model', default_value='x3'),
        gz_headless,
        gz_gui,
        robot_state_publisher,
        spawn,
        bridge,
        scan_noise,
        scan_passthrough,
        gt_pose,
        scan_static,
        person_spawner,
        foxglove,
    ])
