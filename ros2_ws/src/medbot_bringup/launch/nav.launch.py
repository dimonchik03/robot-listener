import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('medbot_bringup'), 'config', 'nav2.yaml')
    behavior_tree = os.path.join(
        get_package_share_directory('medbot_bringup'), 'config', 'navigate_monitored.xml')

    # Explicit node set (instead of nav2_bringup navigation_launch.py) so only
    # the servers we configure are started: RPP controller, NavFn planner,
    # behaviors, BT navigator, velocity smoother.
    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            parameters=[params],
            remappings=[('cmd_vel', 'cmd_vel_nav')],
            output='screen',
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            parameters=[params],
            output='screen',
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            parameters=[params],
            remappings=[('cmd_vel', 'cmd_vel_nav')],
            output='screen',
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            parameters=[params, {'default_nav_to_pose_bt_xml': behavior_tree}],
            output='screen',
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            parameters=[params],
            remappings=[
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', 'cmd_vel_auto'),
            ],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': lifecycle_nodes,
            }],
            output='screen',
        ),
    ]

    return LaunchDescription(nodes)
