"""Everything the simulated robot needs, in one launch.

Composition is deliberately three slots:

    [platform]  medbot_sim/sim.launch.py     - world, bridge, sensor model, ground truth
    [stack]     slam + nav + the nodes that also ship to hardware
    [mocks]     courier_sim                  - the nodes hardware drivers replace

bringup_real.launch.py swaps only the first and last slot; the stack slot is
byte-identical. That is the structural form of the project's governing rule
("the two bringups differ ONLY by the swapped audio nodes"), and it is what
makes the claim checkable instead of aspirational.

Startup is staged rather than simultaneous: Nav2's costmaps want /map and a
populated TF tree, and slam_toolbox wants /scan, which only exists once the
sensor model node is up behind the bridge.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

# Staging delays (seconds). Generous on purpose: headless Gazebo renders the
# lidar in software on this host, so first-scan latency is variable.
SLAM_DELAY_S = 10.0
STACK_DELAY_S = 14.0
NAV_DELAY_S = 20.0

SIM_TIME = {'use_sim_time': True}


def generate_launch_description():
    pkg_sim = get_package_share_directory('medbot_sim')
    pkg_bringup = get_package_share_directory('medbot_bringup')

    headless = LaunchConfiguration('headless')
    scan_model = LaunchConfiguration('scan_model')

    platform = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sim, 'launch', 'sim.launch.py')),
        launch_arguments={
            'headless': headless,
            'scan_model': scan_model,
        }.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'slam.launch.py')))

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'nav.launch.py')))

    # --- stack slot: identical on hardware -----------------------------------
    location_memory = Node(
        package='courier_memory',
        executable='location_memory_node.py',
        parameters=[SIM_TIME],
        output='screen',
    )

    intent_router = Node(
        package='robot_speech',
        executable='intent_router.py',
        parameters=[SIM_TIME, {'intent_mode': LaunchConfiguration('intent_mode')}],
        output='screen',
    )

    # Speech segments -> WhisperX (Replicate). Idle unless audio arrives, i.e.
    # unless the mock speaks in audio mode or a real microphone is attached.
    asr = Node(
        package='robot_speech',
        executable='asr_node.py',
        parameters=[SIM_TIME],
        output='screen',
    )

    doa_estimator = Node(
        package='robot_approach',
        executable='doa_utterance_estimator.py',
        parameters=[SIM_TIME],
        output='screen',
    )

    grounder = Node(
        package='robot_approach',
        executable='acoustic_grounder.py',
        parameters=[SIM_TIME],
        output='screen',
    )

    approach = Node(
        package='robot_approach',
        executable='approach_manager.py',
        parameters=[SIM_TIME, {'object_mode': LaunchConfiguration('object_mode')}],
        output='screen',
    )
    # RGB-D object perception (YOLOX + depth). Answers /objects/query for the
    # manager in every object_mode except 'memory'; idles at 0.2 Hz when no
    # task is active to leave the CPU to Gazebo. Runs niced: perception may lag,
    # the control loop may not - starved of CPU for 0.5 s, the manager's
    # heartbeat lapsed and the motion gate stopped the robot mid-route
    # (2 of 8 pilot episodes, 2026-11-14).
    perception = Node(
        package='robot_vision',
        executable='object_perception_node.py',
        prefix='nice -n 10',
        parameters=[SIM_TIME, {
            'object_mode': PythonExpression([
                "'rgbd' if '", LaunchConfiguration('object_mode'),
                "' == 'memory' else '", LaunchConfiguration('object_mode'), "'"]),
        }],
        output='screen',
    )
    motion_gate = Node(
        package='medbot_bringup', executable='motion_gate.py',
        parameters=[SIM_TIME], output='screen')
    feedback = Node(
        package='robot_feedback', executable='feedback_node.py',
        parameters=[SIM_TIME], output='screen')

    # --- mock slot: replaced one-for-one by the audio drivers on hardware ----
    mock_doa = Node(
        package='courier_sim',
        executable='mock_doa_node.py',
        parameters=[SIM_TIME, {'speech_mode': LaunchConfiguration('speech_mode')}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('scan_model', default_value='x3',
                              description="'x3' or 'ideal' (fidelity A/B control arm)"),
        DeclareLaunchArgument('speech_mode', default_value='text',
                              description="'text' (mock transcript) or 'audio' (Piper voice "
                                          "-> WhisperX; needs REPLICATE_API_TOKEN)"),
        DeclareLaunchArgument('intent_mode', default_value='auto',
                              description="'grammar' (B0), 'llm' (S*), 'llm_raw', or 'auto' "
                                          "(llm when OPENAI_API_KEY is set)"),
        DeclareLaunchArgument('object_mode', default_value='rgbd',
                              description="'memory' (B0: taught points only), 'rgbd' (S*), "
                                          "'rgb_lidar' (A3 V1) or 'oracle' (ground truth)"),
        platform,
        motion_gate,
        TimerAction(period=SLAM_DELAY_S, actions=[slam]),
        TimerAction(period=STACK_DELAY_S,
                    actions=[location_memory, intent_router, asr, doa_estimator,
                             grounder, approach, perception, mock_doa, feedback]),
        TimerAction(period=NAV_DELAY_S, actions=[nav]),
    ])
