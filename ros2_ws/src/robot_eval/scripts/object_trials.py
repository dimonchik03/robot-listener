#!/usr/bin/env python3
"""Paired T3 "find the object" trials: V0 memory / V1 RGB+lidar / V2 RGB-D / oracle.

    make up
    make object-trials ARGS='--repeats 1'
    make analyze RUN=<run_id>

docs/baseline-comparison-plan.md (A3) defines what is compared. Every number
is scored on Gazebo ground truth; robot_eval/objects.py holds the scenes, the
success definition and the tables.

Once per run (skip with --skip-teach): on the default furniture layout the
harness drives the robot to the rooms (search viewpoints for every variant)
and to the objects (the baseline's taught points, parked where the oracle
would park) and teaches each place through /locations/remember.

One trial:
  1. robot driven to the start pose (harness goal, not measured), THEN the
     furniture reset to the default layout and the scene's moves applied - the
     start poses are clear of every scene pose, so nothing spawns on the robot;
  2. Nav2 costmaps cleared, so a table moved away leaves no phantom obstacle;
     object memory cleared; the manager's object_mode set to the variant;
  3. the phrase via /mock/say; when the robot waits for the user, the scripted
     user repeats it, at most 3 phrases in total, identically for every variant;
  4. trajectory, events and the detector log of the episode recorded; scored.
"""

import argparse
import hashlib
import json
import math
import sys
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry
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
from robot_approach.goals import Grid, pick_object_goal
from robot_eval.metrics import path_length, spl_term
from robot_eval.objects import (BYSTANDER, BYSTANDER_PARK, OBJECT_COLLISION_M, OBJECT_POINTS,
                                ROOMS, SCENES, STARTS,
                                VARIANTS, add_session, chosen_instance, closest_to_furniture,
                                layout_problems, line_of_sight, object_success,
                                scene_poses)
from robot_eval.object_rescore import reference_length
from robot_eval.scenarios import trial_order
from robot_msgs.msg import FastStop, TaskEvent, TaskStatus, Transcript
from robot_msgs.srv import (MockSay, MotionControl, PlaceObject, PlacePerson, RememberLocation,
                            TaskControl)

UTTERANCE_S = 1.2
USER_REACTION_S = 1.0
TERMINAL = {'ARRIVED', 'FAILED', 'CANCELED', 'FAULTED'}
IDLE_STATES = {'IDLE', 'ARRIVED', 'CANCELED', 'FAILED'}
# A taught object point must lie well inside the success zone (0.10-0.60 m).
TEACH_EDGE_MIN_M = 0.15
TEACH_EDGE_MAX_M = 0.48
TEACH_GOAL_TOL_M = 0.08
TEACH_GOAL_TOL_RAD = 0.15
# Restore the default layout before a harness drive only when the robot keeps
# this much from every default footprint: nothing may spawn onto the robot.
FREE_RESET_M = 0.35
NAV_GOAL_TOL_M = 0.12          # medbot_bringup/config/nav2.yaml
NAV_GOAL_TOL_RAD = 0.22
START_TOL_XY = 0.30
START_TOL_YAW = 0.30
TRAJ_DECIMATE_S = 0.2
VISION_LOG = Path('/ws/logs/vision/detections.jsonl')
FINGERPRINT_PACKAGES = ('robot_approach', 'robot_eval', 'robot_vision', 'robot_speech',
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


class ObjectTrials(Node):
    def __init__(self, args):
        super().__init__('object_trials', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.args = args
        self.layout = furniture.load()
        self.status = self.gt_robot = self.offset_msg = self.map_msg = None
        self.costmap_msg = self.odom = self.clock = None
        self.cmd = Twist()
        self.speaking = False
        self.events = []
        self.transcripts = []
        self.recording = False
        self.traj = []
        self.gt_furniture = {}
        self.taught = {}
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
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map_msg', m),
                                 latched)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 lambda m: setattr(self, 'costmap_msg', m), latched)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', m), 10)
        self.create_subscription(Clock, '/clock',
                                 lambda m: setattr(self, 'clock', stamp_s(m.clock)),
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, '/tts/speaking',
                                 lambda m: setattr(self, 'speaking', m.data), latched)
        self.create_subscription(Transcript, '/speech/transcript', self.transcripts.append, 10)
        for name in self.layout['instances']:
            self.create_subscription(PoseStamped, '/gt/%s_pose' % name,
                                     lambda m, k=name: self.gt_furniture.__setitem__(k, m), 5)
        self.say_client = self.create_client(MockSay, '/mock/say')
        self.control_client = self.create_client(TaskControl, '/task/control')
        self.motion_client = self.create_client(MotionControl, '/motion/control')
        self.remember_client = self.create_client(RememberLocation, '/locations/remember')
        self.place_client = self.create_client(PlaceObject, '/sim/place_object')
        self.reset_furniture_client = self.create_client(Trigger, '/sim/reset_furniture')
        self.reset_objects_client = self.create_client(Trigger, '/objects/reset')
        self.person_client = self.create_client(PlacePerson, '/mock/place_person')
        self.manager_params = self.create_client(SetParameters,
                                                 '/approach_manager/set_parameters')
        self.navigator_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.controller_params = self.create_client(SetParameters,
                                                    '/controller_server/set_parameters')
        self.clear_clients = [
            self.create_client(ClearEntireCostmap,
                               '/global_costmap/clear_entirely_global_costmap'),
            self.create_client(ClearEntireCostmap,
                               '/local_costmap/clear_entirely_local_costmap')]
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.heartbeat = self.create_publisher(String, '/motion/heartbeat', 10)
        self.stop_pub = self.create_publisher(FastStop, '/fast_stop', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    # -- plumbing ---------------------------------------------------------------

    def on_gt_robot(self, msg):
        self.gt_robot = msg
        if self.recording:
            p = msg.pose
            self.traj.append((stamp_s(msg.header.stamp), p.position.x, p.position.y,
                              yaw_of(p.orientation)))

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
        return Offset(self.offset_msg)

    def gt_pose(self):
        p = self.gt_robot.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def map_pose(self):
        tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        t = tf.transform.translation
        return (t.x, t.y, yaw_of(tf.transform.rotation))

    def furniture_world(self):
        """{instance: (footprint, (x, y, yaw))} from live ground truth."""
        out = {}
        for name, msg in self.gt_furniture.items():
            p = msg.pose
            out[name] = (furniture.instance_footprint(self.layout, name),
                         (p.position.x, p.position.y, yaw_of(p.orientation)))
        return out

    def furniture_map(self, boxes_world):
        off = self.offset()
        return {n: (fp, off.to_map(*pose)) for n, (fp, pose) in boxes_world.items()}

    # -- stack control ----------------------------------------------------------

    def initialize(self):
        self.wait(lambda: all(x is not None for x in (
            self.status, self.gt_robot, self.odom, self.clock, self.map_msg,
            self.offset_msg)) and len(self.gt_furniture) == len(self.layout['instances']),
            90, 'live stack with furniture')
        self.wait(lambda: self.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()),
                  30, 'TF map->base_link')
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

    def drive_to(self, pose_map, tol_xy=START_TOL_XY, tol_yaw=START_TOL_YAW, attempts=2):
        """Harness-only motion under its own gate lease, never measured."""
        hx, hy, hyaw = pose_map
        for _ in range(attempts):
            x, y, yaw = self.map_pose()
            if math.hypot(x - hx, y - hy) <= tol_xy and \
                    abs(math.atan2(math.sin(yaw - hyaw), math.cos(yaw - hyaw))) <= tol_yaw:
                return True
            self.ensure_idle()
            if not self.nav.wait_for_server(timeout_sec=15.0):
                raise RuntimeError('navigate_to_pose unavailable')
            token = 'eval-obj-' + uuid.uuid4().hex[:12]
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
                sent = self.nav.send_goal_async(goal)
                self.wait(sent.done, 10, 'harness goal response', each=heartbeat)
                handle = sent.result()
                if handle is None or not handle.accepted:
                    raise RuntimeError('harness goal rejected')
                result = handle.get_result_async()
                self.wait(result.done, 150, 'harness goal result', each=heartbeat)
            finally:
                self.call(self.motion_client, MotionControl.Request(mode='STOPPED', token=''))
            self.wait(self.stopped, 10, 'stopped after a harness goal')
            self.spin_for(0.5)
        x, y, yaw = self.map_pose()
        return math.hypot(x - hx, y - hy) <= tol_xy

    def world_pose_map(self, x, y, yaw_deg):
        return self.offset().to_map(x, y, math.radians(yaw_deg))

    def set_layout(self, poses):
        if not self.call(self.reset_furniture_client, Trigger.Request(), 60).success:
            raise RuntimeError('furniture reset failed')
        for name, (x, y, yaw) in poses.items():
            inst = self.layout['instances'][name]
            dx, dy = x - inst['pose'][0], y - inst['pose'][1]
            dyaw = math.atan2(math.sin(yaw - inst['pose'][2]), math.cos(yaw - inst['pose'][2]))
            if math.hypot(dx, dy) < 0.01 and abs(dyaw) < 0.01:
                continue
            r = self.call(self.place_client, PlaceObject.Request(
                name=name, x=float(x), y=float(y), yaw=float(yaw)), 60)
            if not r.ok:
                raise RuntimeError('placing %s failed: %s' % (name, r.detail))

    def clear_costmaps(self):
        for client in self.clear_clients:
            self.call(client, ClearEntireCostmap.Request(), 15)

    def set_object_mode(self, mode):
        request = SetParameters.Request(parameters=[ParameterMsg(
            name='object_mode', value=ParameterValue(type=ParameterType.PARAMETER_STRING,
                                                     string_value=mode))])
        result = self.call(self.manager_params, request)
        if not result.results or not result.results[0].successful:
            raise RuntimeError('could not set object_mode=%s' % mode)

    def say(self, text):
        self.wait(lambda: not self.speaking, 20, 'robot voice idle')
        deadline = time.monotonic() + 5.0
        while True:
            if self.call(self.say_client, MockSay.Request(text=text, duration=UTTERANCE_S)).ok:
                return
            if time.monotonic() > deadline:
                raise RuntimeError('/mock/say kept refusing (window open)')
            self.spin_for(0.2)

    # -- teaching -----------------------------------------------------------------

    def remember(self, name):
        r = self.call(self.remember_client, RememberLocation.Request(
            name=name, overwrite=True, raw_utterance='harness: %s' % name))
        if r.result == RememberLocation.Response.FAILED:
            raise RuntimeError('could not teach %s: %s' % (name, r.detail))
        return r

    def set_goal_tolerance(self, xy, yaw):
        """Harness-only: Nav2's goal checker tolerance (dynamic parameters)."""
        params = []
        for name, value in (('goal_checker.xy_goal_tolerance', xy),
                            ('goal_checker.yaw_goal_tolerance', yaw)):
            params.append(ParameterMsg(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))))
        result = self.call(self.controller_params, SetParameters.Request(parameters=params))
        if not result.results or not all(r.successful for r in result.results):
            raise RuntimeError('controller_server refused the goal tolerance')

    def teach(self):
        """Rooms and object points on the default layout; returns {name: map pose}.

        Nav2's goal tolerance is narrowed to TEACH_GOAL_TOL_M while teaching, so
        the baseline's object points land where intended rather than anywhere
        within 0.12 m; it is restored before any trial runs.
        """
        self.set_goal_tolerance(TEACH_GOAL_TOL_M, TEACH_GOAL_TOL_RAD)
        try:
            return self._teach()
        finally:
            self.set_goal_tolerance(NAV_GOAL_TOL_M, NAV_GOAL_TOL_RAD)

    def _teach(self):
        self.ensure_idle()
        self.set_layout({})
        self.clear_costmaps()
        self.spin_for(1.0)
        taught = {}
        for name, (x, y, yaw) in ROOMS.items():
            if not self.drive_to(self.world_pose_map(x, y, yaw), 0.25, 0.25, attempts=3):
                raise RuntimeError('could not reach room %s' % name)
            r = self.remember(name)
            taught[name] = list(self.map_pose())
            print('  taught %s: %s (%s)' % (name, [round(v, 2) for v in taught[name]],
                                            r.message), flush=True)
        for name, instance in OBJECT_POINTS.items():
            self.teach_object_point(name, instance)
            taught[name] = list(self.map_pose())
            fp, pose = self.furniture_world()[instance]
            d = furniture.signed_distance(*self.gt_pose()[:2], fp, pose)
            print('  taught %s: %s, %.2f m from the edge' % (
                name, [round(v, 2) for v in taught[name]], d), flush=True)
        self.taught = taught
        return taught

    def teach_object_point(self, name, instance, attempts=3):
        """Park where the oracle would (TEACH_STANDOFF_M from the edge), verified
        on ground truth, and teach the place: the baseline's points must be
        correct, or its failures would say nothing about memory vs perception."""
        for _ in range(attempts):
            boxes = self.furniture_map(self.furniture_world())
            fp, pose = boxes[instance]
            c = self.costmap_msg.info
            grid = Grid(self.costmap_msg.data, c.width, c.height, c.resolution,
                        c.origin.position.x, c.origin.position.y)
            robot = self.map_pose()
            goal = pick_object_goal(furniture.corners(fp, pose), robot[:2], grid)
            if goal is None:
                raise RuntimeError('no free approach pose for %s' % instance)
            self.drive_to(goal[:3], 0.12, 0.20, attempts=2)
            fp_w, pose_w = self.furniture_world()[instance]
            d = furniture.signed_distance(*self.gt_pose()[:2], fp_w, pose_w)
            if TEACH_EDGE_MIN_M <= d <= TEACH_EDGE_MAX_M:
                r = self.remember(name)
                return r
        raise RuntimeError('could not park next to %s for %s (%.2f m from the edge)'
                           % (instance, name, d))

    # -- one trial ----------------------------------------------------------------

    def vision_offset(self):
        try:
            return VISION_LOG.stat().st_size
        except OSError:
            return 0

    def place_bystander(self, present, attempts=3):
        """Gazebo's create service times out now and then under load (t3_full2:
        4 of 128 trials lost to it), so a failed placement is tried again."""
        name, x, y, yaw = BYSTANDER
        if not present:
            x, y = BYSTANDER_PARK
            yaw = 0.0
        detail = ''
        for _attempt in range(attempts):
            r = self.call(self.person_client, PlacePerson.Request(
                name=name, x=float(x), y=float(y), yaw=float(yaw)), 60)
            if r.ok:
                return
            detail = r.detail
            self.spin_for(1.0)
        raise RuntimeError('placing the bystander failed: %s' % detail)

    def free_robot(self):
        """Before a harness drive: the previous scene may box the robot in (the
        oracle parks 0.34 m from a moved armchair, next to the bystander; RPP then
        refuses to turn). Park the bystander and, when no default furniture
        footprint is within FREE_RESET_M of the robot, restore the default layout."""
        self.place_bystander(False)
        x, y, _yaw = self.gt_pose()
        clear = all(furniture.signed_distance(x, y, *box) > FREE_RESET_M
                    for box in ((furniture.instance_footprint(self.layout, n), i['pose'])
                                for n, i in self.layout['instances'].items()))
        if clear:
            self.set_layout({})
        self.clear_costmaps()
        self.spin_for(1.0)

    def run_trial(self, scene, start_id, repeat, variant):
        sid, target, phrase, moved = scene
        block = '%s|%s|r%d' % (sid, start_id, repeat)
        trial_id = '%s_%s_r%d_%s' % (sid, start_id, repeat, variant)
        record = {'task': 'T3', 'trial_id': trial_id, 'scene_id': sid, 'start_id': start_id,
                  'repeat': repeat, 'block': block, 'variant': variant,
                  'object_mode': VARIANTS[variant], 'target': target, 'phrase': phrase,
                  'moved': {k: list(v) for k, v in moved.items()}, 'skipped': False,
                  'started_utc': datetime.now(timezone.utc).isoformat()}
        self.ensure_idle()
        self.free_robot()
        sx, sy, syaw = STARTS[start_id]
        if not self.drive_to(self.world_pose_map(sx, sy, syaw)):
            record.update(skipped=True, skip_reason='start_not_reached')
            return record
        poses = scene_poses(self.layout, scene)
        self.set_layout(poses)
        if not self.args.no_bystander:
            self.place_bystander(True)
        self.clear_costmaps()
        self.call(self.reset_objects_client, Trigger.Request())
        self.set_object_mode(VARIANTS[variant])
        self.wait(self.stopped, 15, 'robot stopped before the trial')
        self.spin_for(1.5)        # scans and costmaps see the new layout
        boxes_world = self.furniture_world()
        for name, (x, y, _yaw) in poses.items():
            gx, gy = boxes_world[name][1][:2]
            if math.hypot(gx - x, gy - y) > 0.05:
                raise RuntimeError('ground truth disagrees with the scene for %s' % name)
        offset = self.offset()
        start_map = self.map_pose()
        robot_gt = self.gt_pose()
        record['bystander'] = None if self.args.no_bystander else list(BYSTANDER[1:])
        record.update(robot_start_gt=list(robot_gt), robot_start_map=list(start_map),
                      offset=offset.as_list(),
                      furniture_gt={n: list(p) for n, (_fp, p) in boxes_world.items()})
        self.episode(record, phrase, boxes_world, start_map)
        return record

    def accepted_events(self):
        return [e for _sim, _wall, e in self.events if e.kind == 'accepted']

    def episode(self, record, phrase, boxes_world, start_map):
        self.traj = []
        events_from = len(self.events)
        vision_from = self.vision_offset()
        self.recording = True
        wall0 = time.monotonic()
        deadline = wall0 + self.args.episode_timeout
        utterances, first_end, timed_out, task_id = [], None, False, None
        try:
            while True:
                accepted_before = len(self.accepted_events())
                n0 = len(self.transcripts)
                self.say(phrase)
                self.wait(lambda: len(self.transcripts) > n0, 15, 'transcript')
                tr = self.transcripts[-1]
                utterances.append({'k': len(utterances) + 1, 'text': phrase,
                                   't_start': stamp_s(tr.t_start), 't_end': stamp_s(tr.t_end)})
                if first_end is None:
                    first_end = stamp_s(tr.t_end)
                try:
                    self.wait(lambda: len(self.accepted_events()) > accepted_before, 10,
                              'phrase accepted by the task manager')
                except TimeoutError:
                    utterances[-1]['ignored'] = True
                    if task_id is None:
                        break
                if len(self.accepted_events()) > accepted_before:
                    event = self.accepted_events()[-1]
                    task_id = event.task_id
                    utterances[-1]['attempt'] = event.attempt_id
                    self.wait(lambda: self.status.task_id == event.task_id
                              and self.status.attempt_id == event.attempt_id,
                              5, 'status of the new attempt')
                remaining = max(1.0, deadline - time.monotonic())
                try:
                    self.wait(lambda: self.status.state in TERMINAL or (
                        self.status.state == 'WAITING_USER' and self.stopped()),
                        remaining, 'phrase outcome')
                except TimeoutError:
                    timed_out = True
                    break
                if self.status.state in TERMINAL or len(utterances) >= self.args.max_utterances:
                    break
                self.spin_for(USER_REACTION_S)
                if self.status.state in TERMINAL:
                    break
            if task_id is not None and self.status.state not in TERMINAL:
                try:
                    self.command('cancel')
                    self.wait(lambda: self.status.state in TERMINAL, 15, 'cancellation')
                except Exception:  # noqa: BLE001
                    self.stop_pub.publish(FastStop(engage=True, reason='trial_cleanup'))
            self.wait(self.stopped, 15, 'robot stopped after the episode')
            self.spin_for(0.3)
        finally:
            self.recording = False

        self.save_vision_slice(record['trial_id'], vision_from)
        end_gt = self.gt_pose()
        final_state = self.status.state if task_id is not None else 'NOT_ACCEPTED'
        final_reason = self.status.reason if task_id is not None else 'phrase_ignored'
        events = [{'sim': sim, 'wall': round(wall - wall0, 3), 'kind': e.kind,
                   'state': e.state, 'reason': e.reason, 'detail': e.detail,
                   'attempt': e.attempt_id}
                  for sim, wall, e in self.events[events_from:]
                  if task_id is not None and e.task_id == task_id]
        arrived_sim = next((e['sim'] for e in reversed(events) if e['kind'] == 'arrived'), None)
        target = record['target']
        fp, pose = boxes_world[target]
        ok, edge = object_success(end_gt[:2], fp, pose)
        points = [(x, y) for t, x, y, _yaw in self.traj
                  if first_end is None or t >= first_end - 0.05]
        closest, closest_to = closest_to_furniture(points or [end_gt[:2]], boxes_world)
        collision = closest < OBJECT_COLLISION_M
        success = ok and not collision
        nearest, _d = chosen_instance(end_gt[:2], boxes_world)
        travelled = path_length(points)
        # L_ref on the ground-truth grid of apartment.sdf, to the success zone
        # behind no wall - the same computation the analysis re-scores with.
        l_ref = reference_length(record['robot_start_gt'][:2], boxes_world[target],
                                 [b for n, b in boxes_world.items() if n != target])
        goal = None
        if self.status.has_goal:
            g = self.status.goal_pose.pose
            goal = self.offset().to_world(g.position.x, g.position.y)[:2]
        goal_instance, goal_edge = chosen_instance(goal, boxes_world)
        traj_path = self.run_dir / 'trajectories' / (record['trial_id'] + '.json')
        decimated, last = [], -1e9
        for t, x, y, yaw in self.traj:
            if t - last >= TRAJ_DECIMATE_S:
                decimated.append([round(t, 3), round(x, 4), round(y, 4), round(yaw, 4)])
                last = t
        traj_path.write_text(json.dumps(decimated))
        search_legs = sum(1 for e in events if e['kind'] == 'navigating'
                          and e['reason'] in ('search_started', 'search_leg'))
        record.update(
            task_id=task_id, final_state=final_state, final_reason=final_reason,
            timed_out=timed_out, n_utterances=len(utterances), utterances=utterances,
            success=success, success_at_1=success and len(utterances) == 1,
            false_arrival=final_state == 'ARRIVED' and not success,
            collision=collision, closest_furniture_m=closest, closest_furniture=closest_to,
            final_edge_distance_m=edge, final_nearest_instance=nearest,
            correct_instance=(nearest == target and edge <= 1.0
                              and line_of_sight(end_gt[0], end_gt[1], fp, pose)),
            goal_instance=goal_instance, goal_edge_distance_m=goal_edge,
            robot_end_gt=list(end_gt), path_length_m=travelled, reference_length_m=l_ref,
            spl=spl_term(success, l_ref, travelled),
            time_to_arrival_s=(arrived_sim - first_end
                               if arrived_sim is not None and first_end is not None else None),
            search_legs=search_legs, wall_s=round(time.monotonic() - wall0, 2),
            active_elapsed_s=self.status.active_elapsed,
            motion_elapsed_s=self.status.motion_elapsed, events=events)

    def save_vision_slice(self, trial_id, start):
        try:
            with VISION_LOG.open('rb') as f:
                f.seek(start)
                data = f.read()
        except OSError:
            return
        (self.run_dir / 'vision' / (trial_id + '.jsonl')).write_bytes(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--variants', default='V0,V1,V2,ORACLE')
    parser.add_argument('--scenes', default='', help='comma list of scene ids (default: all)')
    parser.add_argument('--starts', default='home,north')
    parser.add_argument('--repeats', type=int, default=1)
    parser.add_argument('--first-repeat', type=int, default=0,
                        help='number the repeats from here: a run that continues another '
                             'run\'s repeats keeps its blocks distinct when analysed together')
    parser.add_argument('--seed', type=int, default=20261114)
    parser.add_argument('--max-utterances', type=int, default=3)
    parser.add_argument('--episode-timeout', type=float, default=300.0, help='wall seconds')
    parser.add_argument('--skip-teach', action='store_true',
                        help='reuse places taught earlier on this map')
    parser.add_argument('--teach-only', action='store_true',
                        help='teach the places and stop')
    parser.add_argument('--limit', type=int, default=0)
    parser.add_argument('--run-id', default='')
    parser.add_argument('--out', default='/ws/logs/experiments')
    parser.add_argument('--src', default='/ws/src')
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--no-bystander', action='store_true',
                        help='no person in the kitchen door (objects.BYSTANDER)')
    args = parser.parse_args()

    variants = [v for v in args.variants.split(',') if v]
    unknown = [v for v in variants if v not in VARIANTS]
    if unknown:
        parser.error('unknown variants: %s' % unknown)
    wanted = {s for s in args.scenes.split(',') if s}
    scenes = [s for s in SCENES if not wanted or s[0] in wanted]
    starts = [s for s in args.starts.split(',') if s]
    if not scenes or any(s not in STARTS for s in starts):
        parser.error('no scenes selected or unknown start')

    rclpy.init(args=[])
    node = ObjectTrials(args)
    layout = node.layout
    for scene in scenes:
        problems = layout_problems(layout, scene_poses(layout, scene))
        if problems:
            parser.error('scene %s is not a valid layout: %s' % (scene[0], problems))
    run_id = args.run_id or datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_objects'
    node.run_dir = Path(args.out) / run_id
    for sub in ('trajectories', 'vision'):
        (node.run_dir / sub).mkdir(parents=True, exist_ok=True)
    episodes_path = node.run_dir / 'episodes.jsonl'
    cases = [{'id': '%s|%s' % (scene[0], start), 'scene': scene, 'start': start}
             for scene in scenes for start in starts]
    exit_code = 0
    try:
        node.initialize()
        plan = {'run_id': run_id, 'task': 'T3', 'created_utc': datetime.now(timezone.utc).isoformat(),
                'args': vars(args), 'code_sha256': code_fingerprint(args.src),
                'variants': variants, 'scenes': [list(s[:3]) + [s[3]] for s in scenes],
                'starts': {s: STARTS[s] for s in starts}}
        print('%d scene/start cases x %d variants x %d repeats -> %s'
              % (len(cases), len(variants), args.repeats, node.run_dir), flush=True)
        if args.dry_run:
            (node.run_dir / 'scenarios.json').write_text(
                json.dumps(plan, ensure_ascii=False, indent=2))
            return 0
        # A series runs in sessions on fresh stacks (scripts/t3_series.sh): every
        # teaching is a stack of its own, kept in scenarios.json, and every
        # episode names its stack (objects.add_session).
        taught = None
        if not args.skip_teach:
            print('teaching places on the default layout', flush=True)
            taught = node.teach()
        scenarios_path = node.run_dir / 'scenarios.json'
        doc = {}
        if args.resume and scenarios_path.exists():
            doc = json.loads(scenarios_path.read_text())
        doc, stack_id = add_session(doc, plan, taught)
        plan['taught'] = doc['stacks'][stack_id]['taught']
        scenarios_path.write_text(json.dumps(doc, ensure_ascii=False, indent=2))
        if args.teach_only:
            return 0
        done = set()
        if args.resume and episodes_path.exists():
            done = {json.loads(line)['trial_id'] for line in episodes_path.read_text().splitlines()
                    if line.strip()}
        order = [(case, repeat + args.first_repeat, variant)
                 for case, repeat, variant in trial_order(cases, variants, args.repeats,
                                                          args.seed)]
        count, errors = 0, 0
        for case, repeat, variant in order:
            if args.limit and count >= args.limit:
                break
            scene, start = case['scene'], case['start']
            trial_id = '%s_%s_r%d_%s' % (scene[0], start, repeat, variant)
            if trial_id in done:
                continue
            count += 1
            print('[%d/%d] %s' % (count, len(order), trial_id), flush=True)
            try:
                record = node.run_trial(scene, start, repeat, variant)
                errors = 0
            except Exception as exc:  # noqa: BLE001 - one bad trial must not end the run
                errors += 1
                record = {'task': 'T3', 'trial_id': trial_id, 'scene_id': scene[0],
                          'start_id': start, 'repeat': repeat, 'variant': variant,
                          'skipped': True, 'skip_reason': 'error',
                          'error': '%s: %s' % (type(exc).__name__, exc)}
                print('  error: %s' % record['error'], file=sys.stderr, flush=True)
                try:
                    node.command('cancel')
                except Exception:  # noqa: BLE001
                    node.stop_pub.publish(FastStop(engage=True, reason='trial_error'))
                if errors >= 3:
                    exit_code = 1
                    record['stack'] = int(stack_id)
                    with episodes_path.open('a', encoding='utf-8') as f:
                        f.write(json.dumps(record, ensure_ascii=False) + '\n')
                    print('three consecutive errors - stopping the run', file=sys.stderr)
                    break
            record['stack'] = int(stack_id)
            with episodes_path.open('a', encoding='utf-8') as f:
                f.write(json.dumps(record, ensure_ascii=False) + '\n')
            if not record.get('skipped'):
                print('  %s: %s/%s success=%s edge=%.2f legs=%s utt=%s spl=%s' % (
                    variant, record['final_state'], record['final_reason'], record['success'],
                    record['final_edge_distance_m'], record['search_legs'],
                    record['n_utterances'],
                    None if record.get('spl') is None else round(record['spl'], 2)), flush=True)
    except Exception as exc:  # noqa: BLE001
        print('run failed: %s: %s' % (type(exc).__name__, exc), file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        try:
            node.set_object_mode('rgbd')
            node.ensure_idle()
            node.set_layout({})
            node.place_bystander(False)
        except Exception as exc:  # noqa: BLE001
            print('could not restore the default layout/mode: %s' % exc, file=sys.stderr)
            exit_code = 1
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('run directory: %s' % node.run_dir, flush=True)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
