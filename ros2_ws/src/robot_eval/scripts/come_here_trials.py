#!/usr/bin/env python3
"""Paired "come here" trials: baseline B0 vs the thesis method S* vs the oracle.

    make up
    make trials ARGS='--distances 1,2,3 --per-distance 4 --repeats 2'
    make trials ARGS='--capture-only --sigmas 5,10,20 --repeats 5'   # ladder inputs
    make replay RUN=<run_id>     # offline ladder A2.0-A2.3 on the recorded inputs
    make analyze RUN=<run_id>    # tables, paired tests, plots

docs/baseline-comparison-plan.md defines what is compared and why. This script
only orchestrates; every number it writes is scored against Gazebo ground
truth, never against the robot's own claim of arrival.

One trial:
  1. robot back at its home pose (a harness-armed Nav2 goal, outside the
     measured episode; the task manager is idle and owns nothing then),
  2. SLAM keeps running: it maps from /scan_static, which never contains the
     person models, so a person never enters the static map, and localization
     keeps correcting the skid-prone wheel odometry (pausing SLAM instead let
     the map frame drift by up to 160 deg over six trials on 2026-11-14),
  3. variant modes set on the live estimator and grounder, DoA noise profile
     set with the trial seed - phrase 1 of every variant of one scenario draws
     the same noise realization (see mock_doa_node),
  4. person placed at (distance, bearing) relative to the robot, facing it,
  5. "Роботе, до мене!" via /mock/say; a scripted user answers every
     clarification or failure by speaking again, at most 3 phrases in total,
     identically for every variant,
  6. trajectory, task events and the exact grounding inputs of every phrase
     recorded (snapshots for the offline ladder),
  7. person parked, metrics computed, one JSONL line written.

--capture-only records ladder inputs without driving: the person speaks a
phrase the intent router ignores, so DoA frames and scans are produced but no
task starts. Hundreds of paired ladder samples cost seconds each.
"""

import argparse
import hashlib
import json
import math
import os
import sys
import time
import uuid
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import tf2_ros
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration as DurationMsg
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import (Point, PoseStamped, PoseWithCovarianceStamped, TransformStamped,
                               Twist)
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import DriveOnHeading, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import Pause
from std_msgs.msg import Bool, String

from courier_sim.doa_model import (DEFAULT_BIAS_DEG, DEFAULT_DROPOUT_P,
                                   DEFAULT_OUTLIER_P, DEFAULT_SIGMA_DEG)
from medbot_sim import furniture
from robot_eval.objects import grid_with_furniture
from robot_eval.metrics import (COLLISION_DISTANCE_M, COME_HERE_MAX_M, COME_HERE_MIN_M,
                                come_here_success, min_distance, path_length, spl_term)
from robot_eval.planning import OccGrid, come_here_reference
from robot_eval.sessions import continue_plan
from robot_eval.scenarios import (DEFAULT_MODES, VARIANTS, generate, placement_check,
                                  relative_pose, trial_order, trial_seed)
from robot_msgs.msg import (DoaFrame, DoaUtterance, FastStop, GroundingStatus,
                            TaskEvent, TaskStatus, Transcript)
from robot_msgs.srv import MockSay, MotionControl, PlacePerson, SetDoaNoise, TaskControl

PHRASE = 'Роботе, до мене!'
REFINE_PHRASE = 'Я тут'
CAPTURE_PHRASE = 'тиша'          # parses to no intent: frames without a task
UTTERANCE_S = 1.2
USER_REACTION_S = 1.0
DEFAULT_DOA_SEED = 20260830
PARK_XY = (50.0, 50.0)
TERMINAL = {'ARRIVED', 'FAILED', 'CANCELED', 'FAULTED'}
IDLE_STATES = {'IDLE', 'ARRIVED', 'CANCELED', 'FAILED'}
# Looser than Nav2's own goal checker (0.12 m / 0.22 rad), otherwise a home goal
# that Nav2 calls reached would be retried forever. Exact placement does not
# matter: the person is placed relative to the robot's actual pose.
HOME_TOL_XY = 0.30
HOME_TOL_YAW = 0.30
# Nav2 now and then gives up on the way home ("Failed to make progress") and the
# next goal from the same pose gets there (t1_full1, sessions 2-3): retry more.
HOME_ATTEMPTS = 4
HEADING_TOL_FINE = math.radians(2.0)   # the harness turns onto the start heading
START_ALONG_TOL = 0.03                 # m; then drives the offset along it out
# Harness moves (home, tour) use the stock tree with its recoveries (clear the
# costmaps, spin, back up): the system's bounded tree only waits 2 s, and a
# robot that stopped between the person and the mid obstacle never got out.
# The measured goals keep the system's own tree (default_nav_to_pose_bt_xml).
STOCK_BT = os.path.join(get_package_share_directory('nav2_bt_navigator'), 'behavior_trees',
                        'navigate_to_pose_w_replanning_and_recovery.xml')
SCAN_WINDOW_HALF_S = 0.35
BUFFER_S = 15.0
TRAJ_DECIMATE_S = 0.2
PLACEMENT_RECHECK_CLEARANCE_M = 0.35
FINGERPRINT_PACKAGES = ('robot_approach', 'robot_eval', 'courier_sim', 'robot_speech',
                        'medbot_bringup', 'medbot_sim', 'medbot_description')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def ros_time(seconds):
    return rclpy.time.Time.from_msg(TimeMsg(sec=int(math.floor(seconds)),
                                            nanosec=int((seconds % 1.0) * 1e9)))


def frame_dict(t, m):
    return {'t': t, 'azimuth_rad': m.azimuth_rad, 'speech_energy': m.speech_energy,
            'device_vad': m.device_vad, 'self_speech': m.self_speech}


def scan_dict(t, m):
    return {'t': t, 'angle_min': m.angle_min, 'angle_increment': m.angle_increment,
            'range_min': m.range_min, 'range_max': m.range_max,
            'ranges': [float(r) if math.isfinite(r) else m.range_max + 1.0 for r in m.ranges]}


def grid_dict(msg):
    return {'width': msg.info.width, 'height': msg.info.height,
            'resolution': msg.info.resolution,
            'origin_x': msg.info.origin.position.x, 'origin_y': msg.info.origin.position.y,
            'data': list(msg.data)}


def code_fingerprint(src_root):
    """SHA-256 over the sources that decide a trial's outcome."""
    h = hashlib.sha256()
    root = Path(src_root)
    for package in FINGERPRINT_PACKAGES:
        for path in sorted((root / package).rglob('*')):
            if path.is_file() and path.suffix in ('.py', '.yaml', '.xml', '.sdf', '.xacro') \
                    and '__pycache__' not in path.parts:
                h.update(str(path.relative_to(root)).encode())
                h.update(path.read_bytes())
    return h.hexdigest()


class Offset:
    """gt_world -> map from /gt/map_offset: p_map = R(a) p_gt + t."""

    def __init__(self, msg):
        self.tx = msg.transform.translation.x
        self.ty = msg.transform.translation.y
        self.a = yaw_of(msg.transform.rotation)

    def to_map(self, x, y, yaw=0.0):
        c, s = math.cos(self.a), math.sin(self.a)
        return c * x - s * y + self.tx, s * x + c * y + self.ty, yaw + self.a

    def as_list(self):
        return [self.tx, self.ty, self.a]


class TrialRunner(Node):
    def __init__(self, args):
        super().__init__('come_here_trials', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.args = args
        self.status = self.gt_robot = self.gt_person = self.offset_msg = None
        self.map_msg = self.costmap_msg = self.odom = None
        self.cmd = Twist()
        self.clock = None
        self.speaking = False
        self.person_parked = False
        self.start_goal = None       # the plan's start pose, once the plan is known
        self.scans = deque()
        self.scan_count = 0
        self.doa_raw = deque()
        self.doa_truth = deque()
        self.transcripts = []
        self.events = []
        self.doa_utts = []
        self.groundings = []
        self.recording = False
        self.traj = []
        self.paused_by_us = False
        self.home = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TaskStatus, '/task/status',
                                 lambda m: setattr(self, 'status', m), latched)
        self.create_subscription(TaskEvent, '/task/events', self.on_event, 100)
        self.create_subscription(PoseStamped, '/gt/robot_pose', self.on_gt_robot, 10)
        self.create_subscription(PoseStamped, '/gt/person_pose',
                                 lambda m: setattr(self, 'gt_person', m), 10)
        # Furniture is not in the SLAM map (medbot_sim/people_mask.py), but a
        # person must not be placed on a chair, and L_ref must go round it.
        self.gt_furniture = {}
        try:
            self.layout = furniture.load()
        except (OSError, ValueError):
            self.layout = {'instances': {}}
        for name in self.layout['instances']:
            self.create_subscription(PoseStamped, '/gt/%s_pose' % name,
                                     lambda m, k=name: self.gt_furniture.__setitem__(k, m), 5)
        self.create_subscription(TransformStamped, '/gt/map_offset',
                                 lambda m: setattr(self, 'offset_msg', m), 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map',
                                 lambda m: setattr(self, 'map_msg', m), latched)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 lambda m: setattr(self, 'costmap_msg', m), latched)
        self.create_subscription(DoaFrame, '/audio/doa_raw',
                                 lambda m: self.buffer(self.doa_raw, m), 100)
        self.create_subscription(DoaFrame, '/mock/doa_truth',
                                 lambda m: self.buffer(self.doa_truth, m), 100)
        self.create_subscription(Transcript, '/speech/transcript', self.transcripts.append, 10)
        self.create_subscription(DoaUtterance, '/speech/doa_utterance', self.doa_utts.append, 10)
        self.create_subscription(GroundingStatus, '/come_here/status', self.groundings.append, 10)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', m), 10)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Bool, '/tts/speaking',
                                 lambda m: setattr(self, 'speaking', m.data), latched)

        self.place_client = self.create_client(PlacePerson, '/mock/place_person')
        self.say_client = self.create_client(MockSay, '/mock/say')
        self.noise_client = self.create_client(SetDoaNoise, '/mock/set_doa_noise')
        self.control_client = self.create_client(TaskControl, '/task/control')
        self.motion_client = self.create_client(MotionControl, '/motion/control')
        self.pause_client = self.create_client(Pause, '/slam_toolbox/pause_new_measurements')
        self.slam_params = self.create_client(GetParameters, '/slam_toolbox/get_parameters')
        self.navigator_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.param_clients = {
            'bearing_mode': self.create_client(
                SetParameters, '/doa_utterance_estimator/set_parameters'),
            'grounding_mode': self.create_client(
                SetParameters, '/acoustic_grounder/set_parameters'),
        }
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin_client = ActionClient(self, Spin, 'spin')
        self.drive_client = ActionClient(self, DriveOnHeading, 'drive_on_heading')
        self.heartbeat = self.create_publisher(String, '/motion/heartbeat', 10)
        self.stop_pub = self.create_publisher(FastStop, '/fast_stop', 10)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    # -- callbacks ------------------------------------------------------------

    def on_clock(self, msg):
        self.clock = stamp_s(msg.clock)

    def on_event(self, msg):
        self.events.append((self.clock, time.monotonic(), msg))

    def on_gt_robot(self, msg):
        self.gt_robot = msg
        if self.recording:
            p = msg.pose
            self.traj.append((stamp_s(msg.header.stamp), p.position.x, p.position.y,
                              yaw_of(p.orientation)))

    def buffer(self, store, msg):
        t = stamp_s(msg.header.stamp)
        if store and t < store[-1][0]:
            store.clear()     # simulation reset
        store.append((t, msg))
        while store and store[0][0] < t - BUFFER_S:
            store.popleft()

    def on_scan(self, msg):
        self.scan_count += 1
        self.buffer(self.scans, msg)

    # -- plumbing ---------------------------------------------------------------

    def spin_for(self, seconds, each=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if each:
                each()
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait(self, predicate, timeout, label, each=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if each:
                each()
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return True
        raise TimeoutError('timeout: %s' % label)

    def call(self, client, request, timeout=15.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('service unavailable: %s' % client.srv_name)
        future = client.call_async(request)
        self.wait(future.done, timeout, client.srv_name)
        return future.result()

    def stopped(self):
        if self.odom is None:
            return False
        v = self.odom.twist.twist
        return (abs(self.cmd.linear.x) < 1e-4 and abs(self.cmd.angular.z) < 1e-4
                and math.hypot(v.linear.x, v.linear.y) < 0.04 and abs(v.angular.z) < 0.05)

    def offset(self):
        if self.offset_msg is None:
            raise RuntimeError('no /gt/map_offset')
        return Offset(self.offset_msg)

    def scene_grid(self):
        """/map plus the furniture footprints (ground truth, map frame)."""
        grid = OccGrid.from_dict(grid_dict(self.map_msg))
        off = self.offset()
        boxes = []
        for name, msg in self.gt_furniture.items():
            p = msg.pose
            boxes.append((furniture.instance_footprint(self.layout, name),
                          off.to_map(p.position.x, p.position.y, yaw_of(p.orientation))))
        return grid_with_furniture(grid, boxes)

    def gt_pose(self):
        p = self.gt_robot.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def map_pose(self, frame='base_link', at=None):
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', frame, ros_time(at) if at is not None else rclpy.time.Time())
        except tf2_ros.TransformException:
            tf = self.tf_buffer.lookup_transform('map', frame, rclpy.time.Time())
        t = tf.transform.translation
        return (t.x, t.y, yaw_of(tf.transform.rotation))

    # -- stack control ------------------------------------------------------------

    def initialize(self):
        self.wait(lambda: all(x is not None for x in (
            self.status, self.gt_robot, self.odom, self.clock, self.map_msg,
            self.offset_msg)) and len(self.scans) > 0
            and len(self.gt_furniture) == len(self.layout['instances']), 60, 'live stack')
        # A fresh listener needs the first dynamic map->odom message before the
        # tree is connected; looking up earlier raises ConnectivityException.
        self.wait(lambda: all(self.tf_buffer.can_transform('map', frame, rclpy.time.Time())
                              for frame in ('base_link', 'mic_array_frame', 'lidar_link')),
                  30, 'TF map->robot frames')
        ready_by = time.monotonic() + 60
        while self.call(self.navigator_state, GetState.Request(), 30).current_state.id != 3:
            if time.monotonic() > ready_by:
                raise RuntimeError('Nav2 navigator did not become active')
            self.spin_for(0.5)
        if self.mapping_paused():
            # Only this harness and the recovery fixture pause SLAM; a crash of
            # either can leave it paused. Resume, loudly.
            self.get_logger().warn('SLAM was paused before the run; resuming it')
            self.call(self.pause_client, Pause.Request())
        if self.args.home:
            x, y, yaw = (float(v) for v in self.args.home.split(','))
            self.home = (x, y, math.radians(yaw))
        else:
            self.home = self.map_pose()
        self.park_person()

    def wait_fresh_map(self, timeout=15.0):
        """Wait for a /map newer than the current one (SLAM updates every 2 s)."""
        old = self.map_msg
        try:
            self.wait(lambda: self.map_msg is not old, timeout, 'fresh SLAM map')
        except TimeoutError:
            self.get_logger().warn('no fresh map within %.0f s; planning on the last one' % timeout)

    def ensure_idle(self):
        self.wait(lambda: self.status is not None and self.status.state in IDLE_STATES,
                  30, 'task manager idle')

    def mapping_paused(self):
        response = self.call(self.slam_params,
                             GetParameters.Request(names=['paused_new_measurements']))
        return bool(response.values) and response.values[0].bool_value

    def pause_mapping(self):
        if not self.mapping_paused():
            self.paused_by_us = True
            if not self.call(self.pause_client, Pause.Request()).status \
                    or not self.mapping_paused():
                raise RuntimeError('SLAM pause not confirmed')

    def resume_mapping(self):
        if self.paused_by_us:
            # Give the map a few scans of the now-empty floor before it learns again.
            count = self.scan_count
            try:
                self.wait(lambda: self.scan_count >= count + 4, 10, 'fresh scans before resume')
            except TimeoutError:
                self.get_logger().warn('no fresh scans before SLAM resume')
            if self.mapping_paused():
                self.call(self.pause_client, Pause.Request())
            self.paused_by_us = False

    def set_modes(self, modes):
        for name, value in modes.items():
            request = SetParameters.Request(parameters=[ParameterMsg(
                name=name, value=ParameterValue(type=ParameterType.PARAMETER_STRING,
                                                string_value=value))])
            result = self.call(self.param_clients[name], request)
            if not result.results or not result.results[0].successful:
                raise RuntimeError('could not set %s=%s' % (name, value))

    def set_noise(self, noise, seed, profile):
        response = self.call(self.noise_client, SetDoaNoise.Request(
            sigma_deg=float(noise['sigma_deg']), bias_deg=float(noise['bias_deg']),
            p_outlier=float(noise['p_outlier']), p_dropout=float(noise['p_dropout']),
            seed=int(seed), profile=profile))
        if not response.ok:
            raise RuntimeError('noise profile refused')

    def place_person(self, x, y, yaw):
        self.person_parked = False
        response = self.call(self.place_client, PlacePerson.Request(
            name='person', x=float(x), y=float(y), yaw=float(yaw)), 60)
        if not response.ok:
            raise RuntimeError('person placement failed: %s' % response.detail)
        return response.confirmed

    def park_person(self):
        self.person_parked = False
        self.place_person(PARK_XY[0], PARK_XY[1], 0.0)
        self.person_parked = True

    def say(self, text):
        self.wait(lambda: not self.speaking, 20, 'robot voice idle')
        deadline = time.monotonic() + 5.0
        while True:
            if self.call(self.say_client, MockSay.Request(text=text, duration=UTTERANCE_S)).ok:
                return
            if time.monotonic() > deadline:
                raise RuntimeError('/mock/say kept refusing (window open)')
            self.spin_for(0.2)

    def command(self, command):
        if self.status is None or not self.status.task_id:
            return None
        return self.call(self.control_client, TaskControl.Request(
            task_id=self.status.task_id, request_id=uuid.uuid4().hex, command=command))

    def go_home(self):
        """Harness-only repositioning between episodes, never measured. True when home.

        Nav2 parks within its goal tolerance (0.12 m, 0.22 rad), on either side of
        home depending on the approach: starts varied by 0.2 m and 168-182 deg
        (t1_full1, sessions 1-5), and the person, placed relative to the robot,
        moved up to 0.5 m at 3 m - into the furniture clearance the plan had
        checked. So the harness then turns onto the plan's heading and drives the
        offset along it out, both through Nav2's own behaviours.
        """
        if not self.go_to(self.home, 'home'):
            return False
        start = self.start_goal or self.home
        self.align_heading(start[2])
        if self.start_goal is not None:
            self.align_along(start)
        return True

    def align_heading(self, yaw_goal):
        _x, _y, yaw = self.map_pose()
        err = math.atan2(math.sin(yaw_goal - yaw), math.cos(yaw_goal - yaw))
        if abs(err) <= HEADING_TOL_FINE:
            return
        goal = Spin.Goal()
        goal.target_yaw = float(err)
        goal.time_allowance = DurationMsg(sec=15)
        self.run_behavior(self.spin_client, goal, 'turn onto the start heading', 25)

    def align_along(self, start):
        x, y, yaw = self.map_pose()
        along = (start[0] - x) * math.cos(yaw) + (start[1] - y) * math.sin(yaw)
        if abs(along) <= START_ALONG_TOL:
            return
        goal = DriveOnHeading.Goal()
        goal.target = Point(x=float(along), y=0.0, z=0.0)
        goal.speed = math.copysign(0.08, along)
        goal.time_allowance = DurationMsg(sec=15)
        self.run_behavior(self.drive_client, goal, 'drive onto the start', 25)

    def run_behavior(self, client, goal, label, timeout):
        """One Nav2 behaviour (spin, drive on heading) under the harness lease."""
        if not client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('%s: behaviour server unavailable' % label)
            return False
        token = 'eval-adjust-' + uuid.uuid4().hex[:12]
        if not self.call(self.motion_client,
                         MotionControl.Request(mode='AUTO', token=token)).accepted:
            raise RuntimeError('motion gate refused the harness lease')
        beat = [0.0]

        def heartbeat():
            now = time.monotonic()
            if now - beat[0] >= 0.1:
                self.heartbeat.publish(String(data=token))
                beat[0] = now

        done = False
        try:
            sent = client.send_goal_async(goal)
            self.wait(sent.done, 10, '%s: response' % label, each=heartbeat)
            handle = sent.result()
            if handle is None or not handle.accepted:
                self.get_logger().warn('%s: refused' % label)
                return False
            result = handle.get_result_async()
            try:
                self.wait(result.done, timeout, '%s: result' % label, each=heartbeat)
                done = True
            except TimeoutError:
                self.get_logger().warn('%s: timed out; cancelling' % label)
                handle.cancel_goal_async()
                self.spin_for(1.0)
        finally:
            self.call(self.motion_client, MotionControl.Request(mode='STOPPED', token=''))
        self.wait(self.stopped, 10, 'stopped after: %s' % label)
        self.spin_for(0.3)
        return done

    def tour(self, waypoints):
        """Harness-only mapping drive at the start of a session, never measured.

        A home robot knows its whole flat; a fresh SLAM map holds only what the
        lidar saw from the dock, so person placements in unseen corners count
        as unknown floor - in the plan and in the per-trial re-check alike.
        """
        for k, pose in enumerate(waypoints, start=1):
            self.go_to(pose, 'tour %d' % k)
        self.go_home()
        self.wait_fresh_map()

    def go_to(self, pose, label):
        for attempt in range(HOME_ATTEMPTS):
            x, y, yaw = self.map_pose()
            hx, hy, hyaw = pose
            if math.hypot(x - hx, y - hy) <= HOME_TOL_XY and \
                    abs(math.atan2(math.sin(yaw - hyaw), math.cos(yaw - hyaw))) <= HOME_TOL_YAW:
                return True
            self.ensure_idle()
            if not self.nav.wait_for_server(timeout_sec=15.0):
                raise RuntimeError('navigate_to_pose unavailable')
            token = 'eval-home-' + uuid.uuid4().hex[:12]
            if not self.call(self.motion_client,
                             MotionControl.Request(mode='AUTO', token=token)).accepted:
                raise RuntimeError('motion gate refused the harness lease')
            beat = [0.0]

            def heartbeat():
                now = time.monotonic()
                if now - beat[0] >= 0.1:
                    self.heartbeat.publish(String(data=token))
                    beat[0] = now

            try:
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = 'map'
                goal.pose.header.stamp = self.get_clock().now().to_msg()
                goal.pose.pose.position.x, goal.pose.pose.position.y = hx, hy
                goal.pose.pose.orientation.z = math.sin(hyaw / 2.0)
                goal.pose.pose.orientation.w = math.cos(hyaw / 2.0)
                goal.behavior_tree = STOCK_BT
                sent = self.nav.send_goal_async(goal)
                self.wait(sent.done, 10, '%s goal response' % label, each=heartbeat)
                handle = sent.result()
                if handle is None or not handle.accepted:
                    raise RuntimeError('%s goal rejected' % label)
                result = handle.get_result_async()
                try:
                    self.wait(result.done, 120, '%s goal result' % label, each=heartbeat)
                except TimeoutError:
                    # bt_navigator does not preempt a goal running another tree:
                    # a harness goal left behind would block the manager's goals.
                    self.get_logger().warn('%s goal timed out; cancelling' % label)
                    cancel = handle.cancel_goal_async()
                    try:
                        self.wait(cancel.done, 10, '%s goal cancel' % label)
                        self.wait(result.done, 20, '%s goal end' % label)
                    except TimeoutError:
                        pass
            finally:
                self.call(self.motion_client, MotionControl.Request(mode='STOPPED', token=''))
            self.wait(self.stopped, 10, 'stopped at %s' % label)
            self.spin_for(0.5)
        self.get_logger().warn('%s pose not reached within tolerance' % label)
        return False

    # -- recording ---------------------------------------------------------------

    def save_grid(self, msg):
        if msg is None:
            return None
        d = grid_dict(msg)
        sha = hashlib.sha256(json.dumps(d, sort_keys=True).encode()).hexdigest()[:20]
        path = self.run_dir / 'grids' / (sha + '.json')
        if not path.exists():
            path.write_text(json.dumps(d))
        return sha

    def capture(self, ctx, transcript, k, utterance_text):
        """Everything the estimator and grounder saw for phrase k."""
        t_start, t_end = stamp_s(transcript.t_start), stamp_s(transcript.t_end)
        t0, mid = t_start - 0.05, (t_start + t_end) / 2.0
        window = [frame_dict(t, m) for t, m in self.doa_raw if t0 <= t <= t_end]
        truth = [frame_dict(t, m) for t, m in self.doa_truth if t0 <= t <= t_end]
        near = sorted(((abs(t - mid), t, m) for t, m in self.scans
                       if abs(t - mid) <= SCAN_WINDOW_HALF_S), key=lambda x: (x[0], x[1]))
        recent = list(self.scans)[-5:]
        offset = self.offset()
        p = self.gt_person.pose if self.gt_person is not None else None
        person_gt = (p.position.x, p.position.y, yaw_of(p.orientation)) if p else None
        snapshot_id = '%s_u%d' % (ctx['trial_id'], k)
        snap = {
            'snapshot_id': snapshot_id, 'trial_id': ctx['trial_id'],
            'scenario_id': ctx['scenario_id'], 'repeat': ctx['repeat'],
            'block': ctx['block'], 'variant': ctx['variant'], 'utterance': k,
            'distance': ctx['distance'], 'bearing_deg': ctx['bearing_deg'],
            'noise': ctx['noise'], 'text': utterance_text,
            't_start': t_start, 't_end': t_end, 't_mid': mid,
            'stationary': self.stopped(),
            'doa_window': window, 'doa_truth_window': truth,
            'poses_map': {'mic': self.map_pose('mic_array_frame', mid),
                          'base': self.map_pose('base_link', mid),
                          'lidar': self.map_pose('lidar_link', mid)},
            'scans_mid': [scan_dict(t, m) for _d, t, m in near],
            'scans_recent': [scan_dict(t, m) for t, m in recent],
            'scan_latest': scan_dict(*self.scans[-1]) if self.scans else None,
            'map_sha': self.save_grid(self.map_msg),
            'costmap_sha': self.save_grid(self.costmap_msg),
            'person_gt': person_gt,
            'person_map': list(offset.to_map(*person_gt)[:2]) if person_gt else None,
            'robot_gt': self.gt_pose(),
            'offset': offset.as_list(),
        }
        (self.run_dir / 'snapshots' / (snapshot_id + '.json')).write_text(json.dumps(snap))
        return snapshot_id, len(window)

    # -- one trial ---------------------------------------------------------------

    def run_trial(self, scenario, repeat, variant, noise, sigma_tag):
        block = '%s|r%d|s%s' % (scenario['id'], repeat, sigma_tag)
        trial_id = '%s_r%d_s%s_%s' % (scenario['id'], repeat, sigma_tag, variant)
        seed = trial_seed(self.args.seed, '%s|s%s' % (scenario['id'], sigma_tag), repeat)
        ctx = {'trial_id': trial_id, 'scenario_id': scenario['id'], 'repeat': repeat,
               'block': block, 'variant': variant, 'distance': scenario['distance'],
               'bearing_deg': scenario['bearing_deg'], 'noise': dict(noise, seed=seed)}
        record = dict(ctx, modes=VARIANTS.get(variant), skipped=False,
                      started_utc=datetime.now(timezone.utc).isoformat())
        capture_only = variant == 'capture'

        if not capture_only:
            # Every trial parks its person on the way out; only a park that failed
            # (Gazebo's remove-and-create timing out) leaves one on the floor. And
            # never start a trial away from home: its placement would be checked
            # from the wrong pose (t1_full1, sessions 2-3).
            if not self.person_parked:
                self.park_person()
            if not self.go_home():
                record.update(skipped=True, skip_reason='home_not_reached')
                return record
            self.ensure_idle()
            self.set_modes(VARIANTS[variant])
        self.wait(self.stopped, 15, 'robot stopped before the trial')
        self.set_noise(noise, seed, 'trial:' + trial_id)
        if self.args.pause_slam:
            self.pause_mapping()
        try:
            robot_gt = self.gt_pose()
            offset = self.offset()
            # Distance and bearing are the controlled factors, so the person is
            # placed relative to where the robot actually parked (Nav2 stops
            # within ~0.1 m of home). A person fixed in the world instead would
            # turn that parking noise into the scenario's distance: at 1 m the
            # robot then sometimes starts inside the 0.3-0.9 m band (no SPL).
            px, py, pyaw = relative_pose(robot_gt, scenario['distance'],
                                         math.radians(scenario['bearing_deg']))
            grid = self.scene_grid()
            mic = self.map_pose('mic_array_frame')
            ok, why = placement_check(grid, mic[:2], offset.to_map(px, py)[:2],
                                      clearance=PLACEMENT_RECHECK_CLEARANCE_M)
            if not ok:
                record.update(skipped=True, skip_reason='placement_' + why)
                return record
            confirmed = self.place_person(px, py, pyaw)
            person_gt = (confirmed.position.x, confirmed.position.y)
            person_map = offset.to_map(*person_gt)[:2]
            dx, dy = person_gt[0] - robot_gt[0], person_gt[1] - robot_gt[1]
            heading = math.atan2(dy, dx) - robot_gt[2]
            record.update(distance_actual=math.hypot(dx, dy),
                          bearing_actual_deg=math.degrees(math.atan2(math.sin(heading),
                                                                     math.cos(heading))))
            self.spin_for(1.0)        # scans and costmap see the person

            start_map = self.map_pose()
            record.update(robot_start_gt=list(robot_gt), robot_start_map=list(start_map),
                          person_gt=list(person_gt), person_map=list(person_map),
                          offset=offset.as_list())
            if capture_only:
                n0 = len(self.transcripts)
                self.say(CAPTURE_PHRASE)
                self.wait(lambda: len(self.transcripts) > n0, 15, 'transcript')
                sid, nframes = self.capture(ctx, self.transcripts[-1], 1, CAPTURE_PHRASE)
                record.update(snapshots=[sid], doa_frames=nframes)
                return record
            self.episode(record, ctx, grid, start_map, person_gt, person_map)
            return record
        finally:
            try:
                self.park_person()
            finally:
                self.resume_mapping()

    def accepted_events(self):
        return [e for _sim, _wall, e in self.events if e.kind == 'accepted']

    def episode(self, record, ctx, grid, start_map, person_gt, person_map):
        self.traj = []
        events_from = len(self.events)
        utts_from, ground_from = len(self.doa_utts), len(self.groundings)
        self.recording = True
        wall0 = time.monotonic()
        deadline = wall0 + self.args.episode_timeout
        utterances, first_end, timed_out = [], None, False
        task_id = None
        # The scripted user (docs/baseline-comparison-plan.md, section 4): up to
        # MAX_UTTERANCES phrases, repeated while the robot has NOT come - judged
        # by looking at it (ground truth), so a claimed arrival far away gets a
        # re-call too, the same for every variant. A re-call after a terminal
        # task opens a new task; every task of the episode is kept.
        task_ids, claims, satisfied_at = [], [], None
        expect_new = False
        phrase = PHRASE
        try:
            while True:
                accepted_before = len(self.accepted_events())
                n0 = len(self.transcripts)
                self.say(phrase)
                self.wait(lambda: len(self.transcripts) > n0, 15, 'transcript')
                tr = self.transcripts[-1]
                k = len(utterances) + 1
                sid, nframes = self.capture(ctx, tr, k, phrase)
                utterances.append({'k': k, 'text': phrase, 't_start': stamp_s(tr.t_start),
                                   't_end': stamp_s(tr.t_end), 'snapshot': sid,
                                   'doa_frames': nframes})
                if first_end is None:
                    first_end = stamp_s(tr.t_end)
                # The phrase counts only once the manager opened an attempt for it
                # (an 'accepted' event) and the latched status caught up with it.
                try:
                    self.wait(lambda: len(self.accepted_events()) > accepted_before or (
                        not expect_new and task_id is not None
                        and self.status.task_id == task_id
                        and self.status.state in TERMINAL),
                        8, 'phrase accepted by the task manager')
                except TimeoutError:
                    utterances[-1]['ignored'] = True
                    if task_id is None or expect_new:
                        break          # no task took the phrase: nothing to wait for
                if len(self.accepted_events()) > accepted_before:
                    event = self.accepted_events()[-1]
                    task_id = event.task_id
                    if task_id not in task_ids:
                        task_ids.append(task_id)
                    utterances[-1]['attempt'] = event.attempt_id
                    utterances[-1]['task'] = task_id
                    self.wait(lambda: self.status.task_id == event.task_id
                              and self.status.attempt_id == event.attempt_id,
                              5, 'status of the new attempt')
                expect_new = False
                remaining = max(1.0, deadline - time.monotonic())
                try:
                    self.wait(lambda: self.status.state in TERMINAL or (
                        self.status.state == 'WAITING_USER' and self.stopped()),
                        remaining, 'phrase outcome')
                except TimeoutError:
                    timed_out = True
                    break
                # The user looks: has the robot come?
                gt = self.gt_pose()
                here = come_here_success(gt[:2], gt[2], person_gt)[0]
                if self.status.state == 'ARRIVED':
                    claims.append({'k': k, 'in_zone': bool(here)})
                if here:
                    satisfied_at = self.clock
                    break
                if len(utterances) >= self.args.max_utterances:
                    break
                self.spin_for(USER_REACTION_S)
                if self.status.state in TERMINAL:
                    expect_new = True      # "arrived" elsewhere or gave up: call again
                    phrase = PHRASE
                else:
                    phrase = REFINE_PHRASE if self.status.reason == 'staged_listen' else PHRASE
            if task_id is not None and self.status.state not in TERMINAL:
                # Out of phrases or out of time: the user gives up.
                try:
                    self.command('cancel')
                except Exception:
                    self.stop_pub.publish(FastStop(engage=True, reason='trial_cleanup'))
                try:
                    self.wait(lambda: self.status.state in TERMINAL, 15, 'cancellation')
                except TimeoutError:
                    self.stop_pub.publish(FastStop(engage=True, reason='trial_cleanup'))
            self.wait(self.stopped, 15, 'robot stopped after the episode')
            self.spin_for(0.3)
        finally:
            self.recording = False

        end_gt = self.gt_pose()
        final_state = self.status.state if task_id is not None else 'NOT_ACCEPTED'
        final_reason = self.status.reason if task_id is not None else 'phrase_ignored'
        events = [{'sim': sim, 'wall': round(wall - wall0, 3), 'kind': e.kind,
                   'state': e.state, 'reason': e.reason, 'detail': e.detail,
                   'attempt': e.attempt_id, 'task': e.task_id}
                  for sim, wall, e in self.events[events_from:]
                  if e.task_id in task_ids]
        arrived_sim = next((e['sim'] for e in reversed(events) if e['kind'] == 'arrived'), None)
        points = [(x, y) for t, x, y, _yaw in self.traj if first_end is None or t >= first_end - 0.05]
        travelled = path_length(points)
        closest = min_distance(points, person_gt)
        ok, final_d, final_h = come_here_success(end_gt[:2], end_gt[2], person_gt)
        collision = math.isfinite(closest) and closest < COLLISION_DISTANCE_M
        success = ok and not collision
        l_ref, _path = come_here_reference(grid, start_map[:2], person_map,
                                           COME_HERE_MIN_M, COME_HERE_MAX_M)
        traj_path = self.run_dir / 'trajectories' / (ctx['trial_id'] + '.json')
        decimated, last = [], -1e9
        for t, x, y, yaw in self.traj:
            if t - last >= TRAJ_DECIMATE_S:
                decimated.append([round(t, 3), round(x, 4), round(y, 4), round(yaw, 4)])
                last = t
        traj_path.write_text(json.dumps(decimated))

        record.update(
            task_id=task_id, task_ids=task_ids, final_state=final_state,
            final_reason=final_reason, timed_out=timed_out,
            n_utterances=len(utterances), utterances=utterances,
            success=success, success_at_1=success and len(utterances) == 1,
            # Every "arrived" the robot claimed away from the person counts, also
            # when the user's re-call then brought it to them.
            arrival_claims=claims,
            false_arrival=any(not c['in_zone'] for c in claims),
            false_arrivals=sum(1 for c in claims if not c['in_zone']),
            time_to_user_satisfied_s=(satisfied_at - first_end
                                      if satisfied_at is not None and first_end is not None
                                      else None),
            collision=collision, closest_approach_m=closest,
            final_distance_m=final_d, final_heading_error_deg=math.degrees(final_h),
            robot_end_gt=list(end_gt), path_length_m=travelled,
            reference_length_m=l_ref, spl=spl_term(success, l_ref, travelled),
            # The last "arrived" counts only when it was at the person: after a
            # false claim and a re-call it is the re-call's arrival.
            time_to_arrival_s=(arrived_sim - first_end
                               if arrived_sim is not None and first_end is not None
                               and claims and claims[-1]['in_zone'] else None),
            wall_s=round(time.monotonic() - wall0, 2),
            active_elapsed_s=self.status.active_elapsed,
            motion_elapsed_s=self.status.motion_elapsed,
            events=events,
            online_bearings=[{'attempt': m.attempt_id, 'azimuth_deg': math.degrees(m.azimuth_base_rad),
                              'sigma_deg': math.degrees(m.sigma_rad), 'n': m.n_frames,
                              'quality': m.quality}
                             for m in self.doa_utts[utts_from:] if m.task_id in task_ids],
            online_grounding=[{'attempt': m.attempt_id, 'status': m.status, 'detail': m.detail}
                              for m in self.groundings[ground_from:] if m.task_id in task_ids],
        )

    # -- session -----------------------------------------------------------------

    def restore_defaults(self):
        try:
            self.set_modes(DEFAULT_MODES)
        finally:
            self.set_noise({'sigma_deg': DEFAULT_SIGMA_DEG, 'bias_deg': DEFAULT_BIAS_DEG,
                            'p_outlier': DEFAULT_OUTLIER_P, 'p_dropout': DEFAULT_DROPOUT_P},
                           DEFAULT_DOA_SEED, 'default')


def parse_list(text, cast=float):
    return [cast(x) for x in text.split(',') if x.strip()]


def parse_bearings(text):
    if ':' in text:
        start, stop, step = (float(v) for v in text.split(':'))
        out, b = [], start
        while b <= stop + 1e-9:
            out.append(round(b, 3))
            b += step
        return out
    return parse_list(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--variants', default='B0,S,ORACLE',
                        help='comma list of %s' % ','.join(VARIANTS))
    parser.add_argument('--capture-only', action='store_true',
                        help='record ladder inputs only; no task, no driving')
    parser.add_argument('--distances', default='1.0,2.0,3.0')
    parser.add_argument('--bearings', default='-165:180:15',
                        help='degrees relative to the robot heading: list or start:stop:step')
    parser.add_argument('--per-distance', type=int, default=4)
    parser.add_argument('--repeats', type=int, default=1, help='noise seeds per scenario')
    parser.add_argument('--sigmas', default='',
                        help='bearing noise sigma levels in degrees (default: --noise sigma)')
    parser.add_argument('--noise', default='%g,%g,%g,%g' % (
        DEFAULT_SIGMA_DEG, DEFAULT_BIAS_DEG, DEFAULT_OUTLIER_P, DEFAULT_DROPOUT_P),
        help='sigma_deg,bias_deg,p_outlier,p_dropout')
    parser.add_argument('--seed', type=int, default=20261114)
    parser.add_argument('--max-utterances', type=int, default=3)
    parser.add_argument('--episode-timeout', type=float, default=150.0, help='wall seconds')
    parser.add_argument('--home', default='', help='x,y,yaw_deg in map frame (default: current)')
    parser.add_argument('--tour', default='',
                        help='mapping drive before the session, map frame: '
                             'x,y,yaw_deg:x,y,yaw_deg:... (then home)')
    parser.add_argument('--limit', type=int, default=0, help='stop after N trials')
    parser.add_argument('--run-id', default='')
    parser.add_argument('--out', default='/ws/logs/experiments')
    parser.add_argument('--src', default='/ws/src')
    parser.add_argument('--resume', action='store_true', help='skip trials already recorded')
    parser.add_argument('--pause-slam', action='store_true',
                        help='pause SLAM during each trial (off: odometry drift breaks '
                             'localization; /scan_static already keeps people out of the map)')
    parser.add_argument('--dry-run', action='store_true', help='plan scenarios only')
    args = parser.parse_args()

    variants = ['capture'] if args.capture_only else parse_list(args.variants, str)
    unknown = [v for v in variants if v != 'capture' and v not in VARIANTS]
    if unknown:
        parser.error('unknown variants: %s' % unknown)
    sigma_d, bias_d, p_out, p_drop = parse_list(args.noise)
    sigmas = parse_list(args.sigmas) if args.sigmas else [sigma_d]

    rclpy.init(args=[])
    node = TrialRunner(args)
    run_id = args.run_id or datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + (
        '_capture' if args.capture_only else '_trials')
    node.run_dir = Path(args.out) / run_id
    for sub in ('snapshots', 'grids', 'trajectories'):
        (node.run_dir / sub).mkdir(parents=True, exist_ok=True)
    episodes_path = node.run_dir / 'episodes.jsonl'
    exit_code = 0
    try:
        node.initialize()
        if args.tour:
            node.tour([(x, y, math.radians(yaw)) for x, y, yaw in
                       (parse_list(p) for p in args.tour.split(':') if p.strip())])
        grid = node.scene_grid()
        mic = node.map_pose('mic_array_frame')
        # A series runs in sessions on fresh stacks (scripts/t1_series.sh): the
        # first session's scenarios stay for the whole run (sessions.continue_plan).
        scenarios_path = node.run_dir / 'scenarios.json'
        previous = None
        if args.resume and scenarios_path.exists():
            previous = json.loads(scenarios_path.read_text())
        plan_pose = node.home
        if previous and previous.get('scenarios'):
            scenarios, rejected = previous['scenarios'], previous.get('rejected', [])
            plan_pose = tuple(previous.get('plan_pose_map') or node.home)
        else:
            if args.home:
                # Plan from where the trials start: the pose Nav2 actually parks
                # the robot in (within its goal tolerance of home, ~0.1 m off) and
                # the microphone there, on a map that has seen the floor around
                # it (the robot is elsewhere after make smoke). Every trial places
                # the person relative to the parked pose, so a plan made from the
                # nominal home would misjudge the clearance by that offset.
                node.go_home()
                node.wait_fresh_map()
                grid = node.scene_grid()
                mic = node.map_pose('mic_array_frame')
                plan_pose = node.map_pose()
            scenarios, rejected = generate(grid, plan_pose, mic[:2],
                                           parse_list(args.distances),
                                           parse_bearings(args.bearings), args.per_distance,
                                           args.seed)
        # Every trial starts at the plan's pose: the placements were checked from
        # it (t1_full1 planned at 176.3 deg, before the harness adjusted starts).
        node.start_goal = tuple(plan_pose)
        plan = {'run_id': run_id, 'created_utc': datetime.now(timezone.utc).isoformat(),
                'args': vars(args), 'home_map': list(node.home),
                'plan_pose_map': list(plan_pose),
                'code_sha256': code_fingerprint(args.src), 'variants': variants,
                'sigmas': sigmas, 'scenarios': scenarios, 'rejected': rejected}
        plan, reused = continue_plan(previous, plan)
        scenarios_path.write_text(json.dumps(plan, ensure_ascii=False, indent=2))
        print('%d scenarios%s (%d candidate placements rejected) -> %s'
              % (len(scenarios), ', the run\'s plan' if reused else '', len(rejected),
                 node.run_dir), flush=True)
        if args.dry_run:
            return 0

        done = set()
        if args.resume and episodes_path.exists():
            done = {json.loads(line)['trial_id'] for line in episodes_path.read_text().splitlines()
                    if line.strip()}
        order = []
        for sigma in sigmas:
            for scenario, repeat, variant in trial_order(scenarios, variants, args.repeats,
                                                         args.seed):
                order.append((scenario, repeat, variant, sigma))
        count, errors = 0, 0
        for scenario, repeat, variant, sigma in order:
            if args.limit and count >= args.limit:
                break
            noise = {'sigma_deg': sigma, 'bias_deg': bias_d,
                     'p_outlier': p_out, 'p_dropout': p_drop}
            tag = '%g' % sigma
            trial_id = '%s_r%d_s%s_%s' % (scenario['id'], repeat, tag, variant)
            if trial_id in done:
                continue
            count += 1
            print('[%d/%d] %s' % (count, len(order), trial_id), flush=True)
            try:
                record = node.run_trial(scenario, repeat, variant, noise, tag)
                errors = 0
            except Exception as exc:  # noqa: BLE001 - one bad trial must not end the run
                errors += 1
                record = {'trial_id': trial_id, 'scenario_id': scenario['id'],
                          'repeat': repeat, 'variant': variant, 'skipped': True,
                          'skip_reason': 'error', 'error': '%s: %s' % (type(exc).__name__, exc)}
                print('  error: %s' % record['error'], file=sys.stderr, flush=True)
                try:
                    node.command('cancel')
                except Exception:
                    node.stop_pub.publish(FastStop(engage=True, reason='trial_error'))
                if errors >= 3:
                    exit_code = 1
                    with episodes_path.open('a', encoding='utf-8') as f:
                        f.write(json.dumps(record, ensure_ascii=False) + '\n')
                    print('three consecutive errors - stopping the run', file=sys.stderr)
                    break
            with episodes_path.open('a', encoding='utf-8') as f:
                f.write(json.dumps(record, ensure_ascii=False) + '\n')
            if not record.get('skipped') and variant != 'capture':
                print('  %s: %s/%s success=%s utt=%s spl=%s' % (
                    variant, record.get('final_state'), record.get('final_reason'),
                    record.get('success'), record.get('n_utterances'),
                    None if record.get('spl') is None else round(record['spl'], 2)), flush=True)
    except Exception as exc:  # noqa: BLE001
        print('run failed: %s: %s' % (type(exc).__name__, exc), file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        try:
            node.park_person()
        except Exception:
            pass
        try:
            node.resume_mapping()
        except Exception:
            pass
        try:
            node.restore_defaults()
        except Exception as exc:  # noqa: BLE001
            print('could not restore default modes/noise: %s' % exc, file=sys.stderr)
            exit_code = 1
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('run directory: %s' % node.run_dir, flush=True)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
