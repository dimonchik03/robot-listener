#!/usr/bin/env python3
"""Paired A4 trials: the stock Nav2 tree (M0) against our task monitor (M1) under faults.

    make up
    make fault-trials ARGS='--repeats 3'
    make analyze RUN=<run_id>

robot_eval/faults.py fixes the scenes, the arms and every definition; the plan
is docs/baseline-comparison-plan.md (A4). Every number is scored on Gazebo
ground truth.

Once per run (skip with --skip-teach) the harness teaches «кухня» on the
default layout, parked within 0.10 m of the room's pose (Nav2's goal tolerance
narrowed for the drive, as in the T3 teaching).

One trial:
  1. the robot driven to the start (harness goal, not measured); props parked,
     Nav2 costmaps cleared; for 'glass' the pane is put into the door now -
     no sensor sees it, so it changes nothing until the robot touches it;
  2. M0: the harness takes the motion gate lease and sends the taught pose to
     navigate_to_pose with the stock behaviour tree, as any plain Nav2 client
     would; M1: the phrase via /mock/say, the task manager does the rest;
  3. 'temporary' / 'permanent': the barrier closes the door when the robot is
     TRIGGER_M from it; 'temporary' takes it away HOLD_S later;
  4. after every failure the robot reports, the scripted user re-commands
     after USER_REACTION_S, at most MAX_COMMANDS commands; EPISODE_CAP_S sim
     seconds after the first command the harness stops whatever still runs;
  5. ground truth, wheel odometry, the commanded velocity, task events, Nav2
     feedback and the robot's messages are recorded and scored (faults.score).
"""

import argparse
import hashlib
import json
import math
import os
import sys
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from medbot_sim import furniture
from robot_eval import faults
from robot_eval.scenarios import trial_order
from robot_msgs.msg import FastStop, TaskEvent, TaskStatus, Transcript
from robot_msgs.srv import (GetLocation, MockSay, MotionControl, PlaceObject, PlacePerson,
                            RememberLocation, TaskControl)

UTTERANCE_S = 1.2
TERMINAL = {'ARRIVED', 'FAILED', 'CANCELED', 'FAULTED'}
IDLE_STATES = {'IDLE', 'ARRIVED', 'CANCELED', 'FAILED'}
TEACH_GOAL_TOL_M = 0.08
TEACH_GOAL_TOL_RAD = 0.15
NAV_GOAL_TOL_M = 0.12          # medbot_bringup/config/nav2.yaml
NAV_GOAL_TOL_RAD = 0.22
START_TOL_XY = 0.30
START_TOL_YAW = 0.30
AT_DOOR_M = 0.10               # a prop's ground truth this close to the door = in it
PEOPLE = ('person', 'person_2')
PEOPLE_PARK = (50.0, 50.0)     # as `make person-clear`: nobody in the door but the props
TRAJ_DECIMATE_S = 0.1
FEEDBACK_EVERY_S = 1.0
STOCK_BT = os.path.join(get_package_share_directory('nav2_bt_navigator'), 'behavior_trees',
                        'navigate_to_pose_w_replanning_and_recovery.xml')
STATUS_NAMES = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'CANCELED',
                GoalStatus.STATUS_ABORTED: 'ABORTED'}
FINGERPRINT_PACKAGES = ('robot_approach', 'robot_eval', 'robot_feedback', 'robot_speech',
                        'medbot_bringup', 'medbot_sim', 'medbot_description')


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def code_fingerprint(src_root):
    h = hashlib.sha256()
    root = Path(src_root)
    for package in FINGERPRINT_PACKAGES:
        for path in sorted((root / package).rglob('*')):
            if path.is_file() and path.suffix in ('.py', '.yaml', '.xml', '.sdf', '.xacro') \
                    and '__pycache__' not in path.parts:
                h.update(str(path.relative_to(root)).encode())
                h.update(path.read_bytes())
    return h.hexdigest()


def decimate(samples, every=TRAJ_DECIMATE_S, digits=4):
    out, last = [], -1e9
    for s in samples:
        if s[0] - last >= every:
            out.append([round(s[0], 3)] + [round(v, digits) for v in s[1:]])
            last = s[0]
    return out


class VoiceListener:
    """The person's browser, without the person: holds the audio lease of the
    feedback panel and plays every clip for its real duration (Piper's
    measured clip length), acknowledging start and end like the web page.

    It records what the panel sends (text lines, clips, interruptions) on this
    host's monotonic clock, so one episode yields the text channel and the
    voice channel for the same events (A4, "text vs voice on the same log").
    """

    PING_S = 5.0

    def __init__(self, url):
        self.url = url
        self.packets = []
        self.error = ''
        self.lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.connected = threading.Event()
        self.thread = threading.Thread(target=self.run, name='voice-listener', daemon=True)

    def start(self):
        self.thread.start()
        return self.connected.wait(10.0)

    def close(self):
        self.stop_flag.set()
        self.thread.join(timeout=5.0)

    def since(self, t0):
        with self.lock:
            return [dict(p) for p in self.packets if p['wall'] >= t0]

    def note(self, packet):
        with self.lock:
            self.packets.append(packet)

    def run(self):
        try:
            from websockets.sync.client import connect
        except ImportError as exc:
            self.error = 'websockets client unavailable: %s' % exc
            return
        while not self.stop_flag.is_set():
            try:
                with connect(self.url, open_timeout=5.0) as ws:
                    ws.send(json.dumps({'type': 'enable_audio'}))
                    self.connected.set()
                    self.serve(ws)
            except Exception as exc:  # noqa: BLE001 - reconnect, keep the reason
                self.error = '%s: %s' % (type(exc).__name__, exc)
                self.connected.clear()
                time.sleep(1.0)

    def serve(self, ws):
        ending = {}                      # playback_id -> wall time the clip ends
        next_ping = time.monotonic() + self.PING_S
        while not self.stop_flag.is_set():
            now = time.monotonic()
            for playback_id, due in list(ending.items()):
                if now >= due:
                    del ending[playback_id]
                    ws.send(json.dumps({'type': 'audio_ack', 'playback_id': playback_id,
                                        'phase': 'ended'}))
                    self.note({'wall': now, 'type': 'ack_ended', 'playback_id': playback_id})
            if now >= next_ping:
                ws.send(json.dumps({'type': 'ping'}))
                next_ping = now + self.PING_S
            try:
                raw = ws.recv(timeout=0.02)
            except TimeoutError:
                continue
            packet = json.loads(raw)
            kind = packet.get('type')
            now = time.monotonic()
            if kind == 'feedback':
                self.note({'wall': now, 'type': 'text', 'event_id': packet.get('event_id', ''),
                           'kind': packet.get('kind', ''), 'text': packet.get('text', '')})
            elif kind == 'audio_play':
                playback_id = packet['playback_id']
                ws.send(json.dumps({'type': 'audio_ack', 'playback_id': playback_id,
                                    'phase': 'started'}))
                duration = float(packet.get('duration_s') or 0.0)
                ending[playback_id] = now + duration
                self.note({'wall': now, 'type': 'play', 'playback_id': playback_id,
                           'event_id': packet.get('event_id', ''), 'duration_s': duration})
            elif kind == 'audio_stop':
                playback_id = packet.get('playback_id', '')
                ending.pop(playback_id, None)
                self.note({'wall': now, 'type': 'stop', 'playback_id': playback_id,
                           'reason': packet.get('reason', '')})
            elif kind == 'audio_lease':
                self.note({'wall': now, 'type': 'lease', 'owner': packet.get('owner', '')})


class Offset:
    """gt_world -> map: p_map = R(a) p_gt + t (from /gt/map_offset)."""

    def __init__(self, msg):
        self.tx = msg.transform.translation.x
        self.ty = msg.transform.translation.y
        self.a = yaw_of(msg.transform.rotation)

    def to_map(self, x, y, yaw=0.0):
        c, s = math.cos(self.a), math.sin(self.a)
        return c * x - s * y + self.tx, s * x + c * y + self.ty, yaw + self.a

    def to_world(self, x, y, yaw=0.0):
        c, s = math.cos(self.a), math.sin(self.a)
        dx, dy = x - self.tx, y - self.ty
        return c * dx + s * dy, -s * dx + c * dy, yaw - self.a

    def as_list(self):
        return [self.tx, self.ty, self.a]


class FaultTrials(Node):
    def __init__(self, args):
        super().__init__('fault_trials', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.args = args
        self.layout = furniture.load()
        if not all(p in furniture.prop_names(self.layout) for p in faults.FAULT_PROPS.values()
                   if p):
            raise RuntimeError('fault props missing from furniture.yaml')
        self.status = self.gt_robot = self.offset_msg = self.odom = self.clock = None
        self.cmd = Twist()
        self.speaking = False
        self.events = []
        self.transcripts = []
        self.gt_props = {}
        self.recording = False
        self.traj, self.odom_traj, self.cmds = [], [], []
        self.voice, self.speaking_log, self.nav_feedback = [], [], []
        self.prop_log = []
        self.prop_at_door = {}
        self.goal_map = None
        self.goal_world = None      # fixed when taught: SLAM drift must not move the target
        self.lease = None
        self.last_beat = 0.0
        self.fault = None
        self.in_fault_tick = False
        self.voice_listener = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TaskStatus, '/task/status',
                                 lambda m: setattr(self, 'status', m), latched)
        self.create_subscription(TaskEvent, '/task/events',
                                 lambda m: self.events.append((self.clock, time.monotonic(), m)),
                                 100)
        self.create_subscription(PoseStamped, '/gt/robot_pose', self.on_gt_robot, 10)
        self.create_subscription(TransformStamped, '/gt/map_offset',
                                 lambda m: setattr(self, 'offset_msg', m), 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 20)
        self.create_subscription(Clock, '/clock',
                                 lambda m: setattr(self, 'clock', stamp_s(m.clock)),
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, '/tts/speaking', self.on_speaking, latched)
        self.create_subscription(String, '/voice_text', self.on_voice_text, 20)
        self.create_subscription(Transcript, '/speech/transcript', self.transcripts.append, 10)
        for name in furniture.prop_names(self.layout):
            self.create_subscription(PoseStamped, '/gt/%s_pose' % name,
                                     lambda m, k=name: self.on_gt_prop(k, m), 5)
        self.gt_people = {}
        for name in PEOPLE:
            self.create_subscription(PoseStamped, '/gt/%s_pose' % name,
                                     lambda m, k=name: self.gt_people.__setitem__(k, m), 5)
        self.say_client = self.create_client(MockSay, '/mock/say')
        self.control_client = self.create_client(TaskControl, '/task/control')
        self.motion_client = self.create_client(MotionControl, '/motion/control')
        self.remember_client = self.create_client(RememberLocation, '/locations/remember')
        self.location_client = self.create_client(GetLocation, '/locations/get')
        self.place_client = self.create_client(PlaceObject, '/sim/place_object')
        self.person_client = self.create_client(PlacePerson, '/mock/place_person')
        self.navigator_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.controller_params = self.create_client(SetParameters,
                                                    '/controller_server/set_parameters')
        self.clear_clients = [
            self.create_client(ClearEntireCostmap,
                               '/global_costmap/clear_entirely_global_costmap'),
            self.create_client(ClearEntireCostmap,
                               '/local_costmap/clear_entirely_local_costmap')]
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # Cancels every navigate_to_pose goal (empty goal info). bt_navigator will
        # not preempt a goal running another behaviour tree: a stock-tree goal
        # left by an M0 episode that failed blocked every later goal (pilot 1).
        self.cancel_all_client = self.create_client(CancelGoal,
                                                    '/navigate_to_pose/_action/cancel_goal')
        self.heartbeat = self.create_publisher(String, '/motion/heartbeat', 10)
        self.stop_pub = self.create_publisher(FastStop, '/fast_stop', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    # -- recording ------------------------------------------------------------------

    def on_gt_robot(self, msg):
        self.gt_robot = msg
        if self.recording:
            p = msg.pose
            self.traj.append((stamp_s(msg.header.stamp), p.position.x, p.position.y,
                              yaw_of(p.orientation)))

    def on_odom(self, msg):
        self.odom = msg
        if self.recording:
            p = msg.pose.pose
            self.odom_traj.append((stamp_s(msg.header.stamp), p.position.x, p.position.y,
                                   yaw_of(p.orientation)))

    def on_cmd(self, msg):
        self.cmd = msg
        if self.recording and self.clock is not None:
            self.cmds.append((self.clock, msg.linear.x, msg.angular.z))

    def on_speaking(self, msg):
        self.speaking = msg.data
        if self.recording:
            self.speaking_log.append({'sim': self.clock, 'wall': time.monotonic(),
                                      'speaking': bool(msg.data)})

    def on_voice_text(self, msg):
        if self.recording:
            self.voice.append({'sim': self.clock, 'wall': time.monotonic(), 'text': msg.data})

    def on_gt_prop(self, name, msg):
        self.gt_props[name] = msg
        p = msg.pose.position
        at_door = math.hypot(p.x - faults.DOOR_POSE[0], p.y - faults.DOOR_POSE[1]) <= AT_DOOR_M
        if at_door != self.prop_at_door.get(name, False):
            self.prop_at_door[name] = at_door
            if self.recording:
                self.prop_log.append({'sim': stamp_s(msg.header.stamp), 'prop': name,
                                      'what': 'placed' if at_door else 'removed'})

    def on_nav_feedback(self, msg):
        fb = msg.feedback
        if not self.recording:
            return
        last = self.nav_feedback[-1] if self.nav_feedback else None
        if (last is None or fb.number_of_recoveries != last['recoveries']
                or self.clock - last['sim'] >= FEEDBACK_EVERY_S):
            self.nav_feedback.append({'sim': self.clock, 'recoveries': fb.number_of_recoveries,
                                      'distance': round(fb.distance_remaining, 3)})

    # -- plumbing ---------------------------------------------------------------------

    def beat(self):
        """The harness's motion lease (M0, harness drives) needs a 10 Hz heartbeat
        through every wait, service calls included."""
        if self.lease is None:
            return
        now = time.monotonic()
        if now - self.last_beat >= 0.1:
            self.heartbeat.publish(String(data=self.lease))
            self.last_beat = now

    def spin_for(self, seconds, each=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.beat()
            if each:
                each()
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait(self, predicate, timeout, label, each=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.beat()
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
        return Offset(self.offset_msg)

    def gt_pose(self):
        p = self.gt_robot.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def map_pose(self):
        tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        t = tf.transform.translation
        return (t.x, t.y, yaw_of(tf.transform.rotation))

    def world_pose_map(self, x, y, yaw_deg):
        return self.offset().to_map(x, y, math.radians(yaw_deg))

    def initialize(self):
        props = furniture.prop_names(self.layout)
        self.wait(lambda: all(x is not None for x in (
            self.status, self.gt_robot, self.odom, self.clock, self.offset_msg))
            and all(p in self.gt_props for p in props), 90, 'live stack with fault props')
        self.wait(lambda: self.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()),
                  30, 'TF map->base_link')
        if not os.path.isfile(STOCK_BT):
            raise RuntimeError('stock behaviour tree not found: %s' % STOCK_BT)
        ready_by = time.monotonic() + 60
        while self.call(self.navigator_state, GetState.Request(), 30).current_state.id != 3:
            if time.monotonic() > ready_by:
                raise RuntimeError('Nav2 navigator did not become active')
            self.spin_for(0.5)

    def ensure_idle(self):
        if self.status is not None and self.status.state not in IDLE_STATES:
            self.command('cancel')
        self.wait(lambda: self.status is not None and self.status.state in IDLE_STATES,
                  30, 'task manager idle')

    def command(self, command):
        if self.status is None or not self.status.task_id:
            return None
        return self.call(self.control_client, TaskControl.Request(
            task_id=self.status.task_id, request_id=uuid.uuid4().hex, command=command))

    def cancel_navigation(self):
        """No navigate_to_pose goal may outlive an episode or a harness drive."""
        try:
            self.call(self.cancel_all_client, CancelGoal.Request(), 10)
        except (RuntimeError, TimeoutError):
            pass
        self.spin_for(0.3)

    def take_lease(self, prefix):
        token = prefix + uuid.uuid4().hex[:12]
        if not self.call(self.motion_client,
                         MotionControl.Request(mode='AUTO', token=token)).accepted:
            raise RuntimeError('motion gate refused the harness lease')
        self.lease = token
        self.beat()

    def release_lease(self):
        self.lease = None
        self.call(self.motion_client, MotionControl.Request(mode='STOPPED', token=''))

    def goal_msg(self, pose_map, behavior_tree=''):
        x, y, yaw = pose_map
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal.behavior_tree = behavior_tree
        return goal

    def drive_to(self, pose_map, tol_xy=START_TOL_XY, tol_yaw=START_TOL_YAW, attempts=2):
        """Harness-only motion under its own gate lease, never measured."""
        hx, hy, hyaw = pose_map
        for _ in range(attempts):
            x, y, yaw = self.map_pose()
            if math.hypot(x - hx, y - hy) <= tol_xy and \
                    abs(math.atan2(math.sin(yaw - hyaw), math.cos(yaw - hyaw))) <= tol_yaw:
                return True
            self.ensure_idle()
            self.cancel_navigation()
            if not self.nav.wait_for_server(timeout_sec=15.0):
                raise RuntimeError('navigate_to_pose unavailable')
            self.take_lease('eval-a4-drive-')
            try:
                sent = self.nav.send_goal_async(self.goal_msg(pose_map))
                self.wait(sent.done, 10, 'harness goal response')
                handle = sent.result()
                if handle is None or not handle.accepted:
                    raise RuntimeError('harness goal rejected')
                result = handle.get_result_async()
                self.wait(result.done, 150, 'harness goal result')
            finally:
                self.release_lease()
            self.wait(self.stopped, 10, 'stopped after a harness goal')
            self.spin_for(0.5)
        x, y, yaw = self.map_pose()
        return math.hypot(x - hx, y - hy) <= tol_xy

    def clear_costmaps(self):
        for client in self.clear_clients:
            self.call(client, ClearEntireCostmap.Request(), 15)

    def say(self, text):
        self.wait(lambda: not self.speaking, 20, 'robot voice idle', each=self.fault_tick)
        deadline = time.monotonic() + 5.0
        while True:
            if self.call(self.say_client, MockSay.Request(text=text, duration=UTTERANCE_S)).ok:
                return
            if time.monotonic() > deadline:
                raise RuntimeError('/mock/say kept refusing (window open)')
            self.spin_for(0.2, each=self.fault_tick)

    # -- props ------------------------------------------------------------------------

    def prop_footprint(self, name):
        return furniture.prop_footprint(self.layout, name)

    def place_prop(self, name, pose, attempts=2):
        """Gazebo's create can time out under load; the spawner removes the model
        first, so a second attempt starts clean."""
        detail = ''
        for _ in range(attempts):
            r = self.call(self.place_client, PlaceObject.Request(
                name=name, x=float(pose[0]), y=float(pose[1]), yaw=float(pose[2])), 60)
            if r.ok:
                return
            detail = r.detail
            self.spin_for(1.0)
        raise RuntimeError('placing %s failed: %s' % (name, detail))

    def park_props(self):
        for name in furniture.prop_names(self.layout):
            x, y, yaw = self.layout['props'][name]['pose']
            p = self.gt_props[name].pose.position
            if math.hypot(p.x - x, p.y - y) > 0.05:
                self.place_prop(name, (x, y, yaw))

    def park_people(self):
        """Person models left in the world (e.g. by `make smoke`) leave the scene."""
        for name in PEOPLE:
            msg = self.gt_people.get(name)
            if msg is not None and math.hypot(msg.pose.position.x - PEOPLE_PARK[0],
                                              msg.pose.position.y - PEOPLE_PARK[1]) < 1.0:
                continue
            r = self.call(self.person_client, PlacePerson.Request(
                name=name, x=PEOPLE_PARK[0], y=PEOPLE_PARK[1], yaw=0.0), 60)
            if not r.ok:
                raise RuntimeError('parking %s failed: %s' % (name, r.detail))

    def fault_tick(self):
        """Close / open the door on the scene's schedule (called while waiting)."""
        f = self.fault
        if f is None or f['fault'] not in ('temporary', 'permanent') or self.in_fault_tick:
            return
        if self.gt_robot is None or self.clock is None:
            return
        self.in_fault_tick = True
        try:
            if f['placed_at'] is None:
                pose = self.gt_pose()
                gap = faults.robot_gap(pose, self.prop_footprint(f['prop']), faults.DOOR_POSE_RAD)
                if gap <= faults.TRIGGER_M:
                    f['trigger'] = {'sim': self.clock, 'robot_gt': list(pose), 'gap_m': gap}
                    self.place_prop(f['prop'], faults.DOOR_POSE_RAD)
                    f['placed_at'] = self.clock
            elif (f['fault'] == 'temporary' and f['removed_at'] is None
                  and self.clock - f['placed_at'] >= faults.HOLD_S):
                x, y, yaw = self.layout['props'][f['prop']]['pose']
                self.place_prop(f['prop'], (x, y, yaw))
                f['removed_at'] = self.clock
        finally:
            self.in_fault_tick = False

    # -- teaching -----------------------------------------------------------------------

    def remember(self, name):
        r = self.call(self.remember_client, RememberLocation.Request(
            name=name, overwrite=True, raw_utterance='harness: %s' % name))
        if r.result == RememberLocation.Response.FAILED:
            raise RuntimeError('could not teach %s: %s' % (name, r.detail))
        return r

    def set_goal_tolerance(self, xy, yaw):
        params = []
        for name, value in (('goal_checker.xy_goal_tolerance', xy),
                            ('goal_checker.yaw_goal_tolerance', yaw)):
            params.append(ParameterMsg(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))))
        result = self.call(self.controller_params, SetParameters.Request(parameters=params))
        if not result.results or not all(r.successful for r in result.results):
            raise RuntimeError('controller_server refused the goal tolerance')

    def teach(self):
        self.set_goal_tolerance(TEACH_GOAL_TOL_M, TEACH_GOAL_TOL_RAD)
        try:
            self.ensure_idle()
            self.park_props()
            self.clear_costmaps()
            self.spin_for(1.0)
            x, y, yaw = faults.TEACH_POSE
            if not self.drive_to(self.world_pose_map(x, y, yaw), 0.10, 0.15, attempts=3):
                raise RuntimeError('could not reach %s' % faults.TARGET_PLACE)
            r = self.remember(faults.TARGET_PLACE)
            self.goal_map = list(self.map_pose())
            self.goal_world = list(self.gt_pose())
            print('  taught %s: %s (%s)' % (faults.TARGET_PLACE,
                                            [round(v, 2) for v in self.goal_map], r.message),
                  flush=True)
        finally:
            self.set_goal_tolerance(NAV_GOAL_TOL_M, NAV_GOAL_TOL_RAD)
        return self.goal_map

    def taught_goal(self):
        r = self.call(self.location_client, GetLocation.Request(name=faults.TARGET_PLACE))
        if not r.found or r.stale:
            raise RuntimeError('%s is not taught on this map (run without --skip-teach)'
                               % faults.TARGET_PLACE)
        p = r.pose.pose
        self.goal_map = [p.position.x, p.position.y, yaw_of(p.orientation)]
        # Best effort without teaching: assumes the map has not drifted since.
        self.goal_world = list(self.offset().to_world(*self.goal_map))
        return self.goal_map

    # -- one trial ------------------------------------------------------------------------

    def run_trial(self, fault, start_id, repeat, arm):
        block = '%s|%s|r%d' % (fault, start_id, repeat)
        trial_id = '%s_%s_r%d_%s' % (fault, start_id, repeat, arm)
        record = {'task': 'A4', 'trial_id': trial_id, 'scene_id': fault, 'fault': fault,
                  'start_id': start_id, 'repeat': repeat, 'block': block, 'variant': arm,
                  'phrase': faults.PHRASE if arm == 'M1' else None,
                  'behavior_tree': STOCK_BT if arm == 'M0' else 'navigate_monitored.xml',
                  'skipped': False, 'started_utc': datetime.now(timezone.utc).isoformat()}
        self.ensure_idle()
        self.park_people()
        self.park_props()
        sx, sy, syaw = faults.STARTS[start_id]
        if not self.drive_to(self.world_pose_map(sx, sy, syaw)):
            record.update(skipped=True, skip_reason='start_not_reached')
            return record
        self.park_props()
        prop = faults.FAULT_PROPS[fault]
        if fault == 'glass':
            self.place_prop(prop, faults.DOOR_POSE_RAD)
        self.clear_costmaps()
        self.wait(self.stopped, 15, 'robot stopped before the trial')
        self.spin_for(1.5)            # scans and costmaps settle
        offset = self.offset()
        record.update(robot_start_gt=list(self.gt_pose()), robot_start_map=list(self.map_pose()),
                      offset=offset.as_list(), goal_map=list(self.goal_map),
                      goal_world=list(self.goal_world),
                      goal_world_now=list(offset.to_world(*self.goal_map)))
        self.episode(record, fault, arm, prop)
        return record

    def accepted_events(self):
        return [e for _sim, _wall, e in self.events if e.kind == 'accepted']

    def episode(self, record, fault, arm, prop):
        self.traj, self.odom_traj, self.cmds = [], [], []
        self.voice, self.speaking_log, self.nav_feedback = [], [], []
        self.prop_log = []
        if prop:   # the pane is already in the door: log its state as the start
            self.prop_log.append({'sim': self.clock, 'prop': prop,
                                  'what': 'placed' if self.prop_at_door.get(prop) else 'removed',
                                  'initial': True})
        events_from = len(self.events)
        self.fault = {'fault': fault, 'prop': prop, 'placed_at': None, 'removed_at': None,
                      'trigger': None}
        commands, attempts = [], []
        wall0 = time.monotonic()
        self.recording = True
        task_id = None
        try:
            if arm == 'M0':
                final_state, timed_out = self.run_m0(commands, attempts)
            else:
                final_state, timed_out, task_id = self.run_m1(commands)
            end_sim = self.clock
            try:
                self.wait(self.stopped, 3.0, 'robot stopped by the system itself',
                          each=self.fault_tick)
                stopped_at_end = True
            except TimeoutError:
                stopped_at_end = False
            end_gt = self.gt_pose()
            offset_end = self.offset().as_list()
        finally:
            self.fault = None
            try:
                self.cleanup(arm, task_id)
            finally:
                self.recording = False
        self.park_props()

        events = [{'sim': sim, 'wall': round(wall - wall0, 3), 'kind': e.kind,
                   'state': e.state, 'reason': e.reason, 'detail': e.detail,
                   'attempt': e.attempt_id, 'event_id': e.event_id}
                  for sim, wall, e in self.events[events_from:]
                  if task_id is not None and e.task_id == task_id]
        # Ground truth of the prop decides when the door was closed / opened.
        prop_events = [p for p in self.prop_log if p['prop'] == prop and not p.get('initial')]
        record.update(
            final_state=final_state, timed_out=timed_out, stopped_at_end=stopped_at_end,
            offset_end=offset_end,
            end_sim=end_sim, robot_end_gt=list(end_gt),
            arrival_claimed=final_state in ('ARRIVED', 'SUCCEEDED'),
            commands=commands, attempts=attempts, nav_feedback=self.nav_feedback,
            events=events, voice_text=self.voice, speaking=self.speaking_log,
            prop_events=prop_events, task_id=task_id,
            wall_s=round(time.monotonic() - wall0, 2))
        if self.voice_listener is not None:
            # What the panel showed and said during the episode, same clock as events.
            record['channel'] = [dict(p, wall=round(p['wall'] - wall0, 3))
                                 for p in self.voice_listener.since(wall0)]
            record['voice_listener_error'] = self.voice_listener.error
        if arm == 'M1' and self.status is not None:
            record.update(active_elapsed_s=self.status.active_elapsed,
                          motion_elapsed_s=self.status.motion_elapsed)
        fp = self.prop_footprint(prop) if prop else None
        record.update(faults.score(record, self.traj, self.odom_traj, self.cmds, fp))
        traj_path = self.run_dir / 'trajectories' / (record['trial_id'] + '.json')
        traj_path.write_text(json.dumps({'gt': decimate(self.traj),
                                         'odom': decimate(self.odom_traj),
                                         'cmd': decimate(self.cmds, digits=3)}))

    def run_m0(self, commands, attempts):
        """The stock tree through a plain client; the user repeats after failures."""
        if not self.nav.wait_for_server(timeout_sec=15.0):
            raise RuntimeError('navigate_to_pose unavailable')
        self.take_lease('eval-a4-m0-')
        cap_at, final, timed_out = None, None, False
        while len(commands) < faults.MAX_COMMANDS:
            t_send = self.clock
            if cap_at is None:
                cap_at = t_send + faults.EPISODE_CAP_S
            commands.append({'k': len(commands) + 1, 'sim': t_send})
            attempt = {'k': len(commands), 'sent_sim': t_send, 'accepted': False,
                       'result_sim': None, 'status': None}
            attempts.append(attempt)
            sent = self.nav.send_goal_async(self.goal_msg(self.goal_map, STOCK_BT),
                                            feedback_callback=self.on_nav_feedback)
            self.wait(sent.done, 10, 'M0 goal response', each=self.fault_tick)
            handle = sent.result()
            if handle is None or not handle.accepted:
                attempt.update(result_sim=self.clock, status='REJECTED')
                final = 'REJECTED'
            else:
                attempt['accepted'] = True
                result = handle.get_result_async()
                self.wait(lambda: result.done() or self.clock >= cap_at,
                          2.0 * faults.EPISODE_CAP_S, 'M0 goal result', each=self.fault_tick)
                if not result.done():
                    timed_out = True
                    handle.cancel_goal_async()
                    try:
                        self.wait(result.done, 15, 'M0 goal cancel at the cap')
                    except TimeoutError:
                        pass
                    attempt.update(result_sim=cap_at, status='ACTIVE_AT_CAP')
                    final = 'ACTIVE_AT_CAP'
                    break
                status = result.result().status
                attempt.update(result_sim=self.clock,
                               status=STATUS_NAMES.get(status, 'STATUS_%d' % status))
                final = attempt['status']
            if final == 'SUCCEEDED' or len(commands) >= faults.MAX_COMMANDS:
                break
            react_until = self.clock + faults.USER_REACTION_S
            self.wait(lambda: self.clock >= react_until or self.clock >= cap_at,
                      2.0 * faults.USER_REACTION_S + 30.0, 'user reaction', each=self.fault_tick)
            if self.clock >= cap_at:
                break
        return final, timed_out

    def run_m1(self, commands):
        """Voice command to our task manager; the user repeats when asked."""
        cap_at, timed_out, task_id = None, False, None
        while True:
            accepted_before = len(self.accepted_events())
            n0 = len(self.transcripts)
            self.say(faults.PHRASE)
            self.wait(lambda: len(self.transcripts) > n0, 15, 'transcript', each=self.fault_tick)
            tr = self.transcripts[-1]
            t_cmd = stamp_s(tr.t_end)
            commands.append({'k': len(commands) + 1, 'sim': t_cmd, 'text': faults.PHRASE})
            if cap_at is None:
                cap_at = t_cmd + faults.EPISODE_CAP_S
            try:
                self.wait(lambda: len(self.accepted_events()) > accepted_before, 10,
                          'phrase accepted by the task manager', each=self.fault_tick)
            except TimeoutError:
                commands[-1]['ignored'] = True
                if task_id is None:
                    break
            if len(self.accepted_events()) > accepted_before:
                event = self.accepted_events()[-1]
                task_id = event.task_id
                commands[-1]['attempt'] = event.attempt_id
                self.wait(lambda: self.status.task_id == event.task_id
                          and self.status.attempt_id == event.attempt_id,
                          5, 'status of the new attempt', each=self.fault_tick)

            def outcome():
                return self.status.state in TERMINAL or (
                    self.status.state == 'WAITING_USER' and self.stopped())

            self.wait(lambda: outcome() or self.clock >= cap_at, 2.0 * faults.EPISODE_CAP_S,
                      'phrase outcome', each=self.fault_tick)
            if not outcome():
                timed_out = True
                break
            if self.status.state in TERMINAL or len(commands) >= faults.MAX_COMMANDS:
                break
            react_until = self.clock + faults.USER_REACTION_S
            self.wait(lambda: self.clock >= react_until or self.status.state in TERMINAL,
                      2.0 * faults.USER_REACTION_S + 30.0, 'user reaction', each=self.fault_tick)
            if self.status.state in TERMINAL or self.clock >= cap_at:
                break
        final = self.status.state if task_id is not None else 'NOT_ACCEPTED'
        return final, timed_out, task_id

    def cleanup(self, arm, task_id):
        if arm == 'M0':
            self.cancel_navigation()
            try:
                self.release_lease()
            except Exception:  # noqa: BLE001
                self.stop_pub.publish(FastStop(engage=True, reason='trial_cleanup'))
        elif task_id is not None and self.status.state not in TERMINAL:
            try:
                self.command('cancel')
                self.wait(lambda: self.status.state in TERMINAL, 15, 'cancellation')
            except Exception:  # noqa: BLE001
                self.stop_pub.publish(FastStop(engage=True, reason='trial_cleanup'))
        self.wait(self.stopped, 15, 'robot stopped after the episode')
        self.spin_for(0.3)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--arms', default=','.join(faults.ARMS))
    parser.add_argument('--faults', default=','.join(faults.FAULTS))
    parser.add_argument('--starts', default=','.join(faults.STARTS))
    parser.add_argument('--repeats', type=int, default=1)
    parser.add_argument('--seed', type=int, default=20261115)
    parser.add_argument('--skip-teach', action='store_true',
                        help='use «кухня» as already taught on this map')
    parser.add_argument('--teach-only', action='store_true')
    parser.add_argument('--limit', type=int, default=0)
    parser.add_argument('--run-id', default='')
    parser.add_argument('--out', default='/ws/logs/experiments')
    parser.add_argument('--src', default='/ws/src')
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--no-voice', action='store_true',
                        help='no browser stand-in on the feedback panel: text channel only')
    parser.add_argument('--panel', default='ws://127.0.0.1:8080/ws')
    args = parser.parse_args()

    arms = [a for a in args.arms.split(',') if a]
    fault_ids = [f for f in args.faults.split(',') if f]
    starts = [s for s in args.starts.split(',') if s]
    if any(a not in faults.ARMS for a in arms) or any(f not in faults.FAULTS for f in fault_ids) \
            or any(s not in faults.STARTS for s in starts) or not (arms and fault_ids and starts):
        parser.error('unknown or empty arms / faults / starts')

    rclpy.init(args=[])
    node = FaultTrials(args)
    run_id = args.run_id or datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_faults'
    node.run_dir = Path(args.out) / run_id
    (node.run_dir / 'trajectories').mkdir(parents=True, exist_ok=True)
    episodes_path = node.run_dir / 'episodes.jsonl'
    cases = [{'id': '%s|%s' % (f, s), 'fault': f, 'start': s} for f in fault_ids for s in starts]
    exit_code = 0
    try:
        node.initialize()
        if not args.no_voice and not args.dry_run:
            node.voice_listener = VoiceListener(args.panel)
            if not node.voice_listener.start():
                raise RuntimeError('feedback panel %s: no audio lease (%s)'
                                   % (args.panel, node.voice_listener.error or 'timeout'))
        plan = {'run_id': run_id, 'task': 'A4',
                'created_utc': datetime.now(timezone.utc).isoformat(), 'args': vars(args),
                'code_sha256': code_fingerprint(args.src), 'arms': arms, 'faults': fault_ids,
                'starts': {s: faults.STARTS[s] for s in starts}, 'stock_bt': STOCK_BT,
                'voice_channel': node.voice_listener is not None,
                'constants': {k: getattr(faults, k) for k in (
                    'TRIGGER_M', 'HOLD_S', 'MAX_COMMANDS', 'USER_REACTION_S', 'EPISODE_CAP_S',
                    'GOAL_TOL_M', 'GOAL_TOL_RAD', 'CONTACT_M', 'DOOR_POSE')}}
        print('%d fault/start cases x %d arms x %d repeats -> %s'
              % (len(cases), len(arms), args.repeats, node.run_dir), flush=True)
        if args.dry_run:
            (node.run_dir / 'scenarios.json').write_text(
                json.dumps(plan, ensure_ascii=False, indent=2))
            return 0
        if args.skip_teach:
            plan['taught'] = {faults.TARGET_PLACE: node.taught_goal()}
        else:
            print('teaching %s' % faults.TARGET_PLACE, flush=True)
            plan['taught'] = {faults.TARGET_PLACE: node.teach()}
        plan['taught_world'] = {faults.TARGET_PLACE: node.goal_world}
        # A series runs in several sessions (fresh stacks, see scripts/a4_series.sh):
        # every session is kept, none overwrites the previous ones.
        scenarios = node.run_dir / 'scenarios.json'
        sessions = []
        if args.resume and scenarios.exists():
            previous = json.loads(scenarios.read_text())
            sessions = previous.get('sessions', [previous])
        sessions.append(plan)
        scenarios.write_text(json.dumps({'run_id': run_id, 'task': 'A4', 'sessions': sessions},
                                        ensure_ascii=False, indent=2))
        if args.teach_only:
            return 0
        done = set()
        if args.resume and episodes_path.exists():
            done = {json.loads(line)['trial_id'] for line in episodes_path.read_text().splitlines()
                    if line.strip()}
        order = list(trial_order(cases, arms, args.repeats, args.seed))
        count, errors = 0, 0
        for case, repeat, arm in order:
            if args.limit and count >= args.limit:
                break
            trial_id = '%s_%s_r%d_%s' % (case['fault'], case['start'], repeat, arm)
            if trial_id in done:
                continue
            count += 1
            print('[%d/%d] %s' % (count, len(order), trial_id), flush=True)
            try:
                record = node.run_trial(case['fault'], case['start'], repeat, arm)
                errors = 0
            except Exception as exc:  # noqa: BLE001 - one bad trial must not end the run
                errors += 1
                record = {'task': 'A4', 'trial_id': trial_id, 'fault': case['fault'],
                          'start_id': case['start'], 'repeat': repeat, 'variant': arm,
                          'skipped': True, 'skip_reason': 'error',
                          'error': '%s: %s' % (type(exc).__name__, exc)}
                print('  error: %s' % record['error'], file=sys.stderr, flush=True)
                node.fault = None
                node.lease = None
                try:
                    node.cancel_navigation()
                    node.release_lease()
                    node.command('cancel')
                except Exception:  # noqa: BLE001
                    node.stop_pub.publish(FastStop(engage=True, reason='trial_error'))
                if errors >= 3:
                    exit_code = 1
                    with episodes_path.open('a', encoding='utf-8') as f:
                        f.write(json.dumps(record, ensure_ascii=False) + '\n')
                    print('three consecutive errors - stopping the run', file=sys.stderr)
                    break
            with episodes_path.open('a', encoding='utf-8') as f:
                f.write(json.dumps(record, ensure_ascii=False) + '\n')
            if not record.get('skipped'):
                print('  %s: %s correct=%s arrived=%s handover=%s moved=%.2f slip=%s cmds=%d'
                      % (arm, record['final_state'], record['correct_outcome'],
                         record['arrival_claimed'],
                         None if record['t_handover_s'] is None
                         else round(record['t_handover_s'], 1),
                         record['moved_after_fault_m'] or 0.0,
                         None if record['slip_after_fault_m'] is None
                         else round(record['slip_after_fault_m'], 2),
                         record['n_commands']), flush=True)
    except Exception as exc:  # noqa: BLE001
        print('run failed: %s: %s' % (type(exc).__name__, exc), file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        try:
            node.fault = None
            if node.lease is not None:
                node.release_lease()
            node.ensure_idle()
            node.park_props()
        except Exception as exc:  # noqa: BLE001
            print('could not restore the default props: %s' % exc, file=sys.stderr)
            exit_code = 1
        if node.voice_listener is not None:
            node.voice_listener.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('run directory: %s' % node.run_dir, flush=True)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
