#!/usr/bin/env python3
"""Own the correlated task and the single Nav2 goal until its terminal result.

Feedback is emitted as typed events. Playback, browser transport and speech
policy belong to robot_feedback and never participate in motion permission.

Two ways to obtain the target, one lifecycle:
  /intent/come_here (ComeHereIntent)  acoustic grounding of the speaker
  /intent/task (TaskRequest)          a named target: a taught location
                                      (courier_memory), or an object class.

Objects (parameter object_mode, switchable at run time for the A3 runs):
  memory     the baseline: an object is only a taught point (GetLocation);
  rgbd       robot_vision's memory built from detector + depth (S*);
  rgb_lidar  the same detections placed with the 2-D scan instead of depth;
  oracle     the simulator's ground truth (upper bound).
In the perception modes an object not yet seen is searched for actively
(robot_approach.object_search): look around, then the object's taught place,
then the other taught places. Every search leg is an ordinary monitored goal;
the memory is queried after each leg and once a second during it.
"""

import copy
import json
import math
import sys
import time
from collections import OrderedDict

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from courier_memory.matcher import resolve
from courier_memory.uk_text import normalize, stem_key
from robot_approach.slip import SlipDetector, scan_points
from robot_approach.goals import Grid, pick_object_goal
from robot_approach.object_search import ObjectSearch, order_places
from robot_approach.task_monitor import TaskMonitor, TERMINAL
from robot_msgs.msg import (ComeHereIntent, FastStop, GroundingStatus,
                            TaskEvent, TaskGoal, TaskRequest, TaskStatus)
from robot_msgs.srv import (GetLocation, ListLocations, MotionControl, QueryObjects,
                            TaskControl)

# Object class -> the Ukrainian name a taught point would carry (memory fallback).
OBJECT_NAMES = {'table': 'стіл', 'chair': 'стілець', 'sofa': 'диван', 'armchair': 'крісло'}

OBJECT_MODES = ('memory', 'rgbd', 'rgb_lidar', 'oracle')
# "the chair in the kitchen": instances this close to the taught place count.
QUALIFIER_RADIUS_M = 2.5
# Of several instances, only those with at least this share of the strongest
# evidence compete on distance (a one-frame ghost must not win by being near).
EVIDENCE_SHARE = 0.5
SEARCH_POLL_S = 1.0
# After a search leg the camera stands still this long before the memory is
# asked: two or three detector frames from a stationary viewpoint.
SEARCH_DWELL_S = 1.2
PLACES_REFRESH_S = 5.0

LATCHED = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
STAGED_HOP_MAX_M = 2.0
STAGED_HOP_CLEARANCE_M = 0.6
STAGED_HOP_MIN_M = 0.6


class ApproachManager(Node):
    def __init__(self):
        super().__init__('approach_manager')
        nav_timeout = self.declare_parameter('nav_timeout_s', 60.0).value
        task_timeout = self.declare_parameter('task_timeout_s', 180.0).value
        user_wait = self.declare_parameter('user_wait_timeout_s', 30.0).value
        self.arrival_xy_tolerance = float(
            self.declare_parameter('arrival_xy_tolerance_m', 0.25).value)
        self.arrival_yaw_tolerance = float(
            self.declare_parameter('arrival_yaw_tolerance_rad', 0.25).value)
        if not all(math.isfinite(value) and value > 0 for value in
                   (self.arrival_xy_tolerance, self.arrival_yaw_tolerance)):
            raise ValueError('arrival tolerances must be finite and positive')
        self.monitor = TaskMonitor(self.now_s, time.monotonic, nav_timeout,
                                   task_timeout, user_wait)
        # Lidar check of wheel odometry while navigating (robot_approach/slip.py).
        self.slip_check = bool(self.declare_parameter('slip_check', True).value)
        self.slip = SlipDetector()
        self.odom_pose = None
        self.lidar_offset = None
        self.goal_handles = {}
        self.cancel_requested = set()
        self.pending_manual = False
        self.control_epoch = 0
        self.motion_mode = 'STOPPED'
        self.control_results = OrderedDict()
        self.client_group = ReentrantCallbackGroup()
        self.motion = self.create_client(MotionControl, '/motion/control',
                                         callback_group=self.client_group)
        self.locations = self.create_client(GetLocation, '/locations/get',
                                            callback_group=self.client_group)
        self.target_label = ''
        self.declare_parameter('object_mode', 'rgbd')
        if self.object_mode() not in OBJECT_MODES:
            raise ValueError('object_mode must be one of %s' % (OBJECT_MODES,))
        self.add_on_set_parameters_callback(self.on_parameters)
        self.objects = self.create_client(QueryObjects, '/objects/query',
                                          callback_group=self.client_group)
        self.location_names = self.create_client(ListLocations, '/locations/list',
                                                 callback_group=self.client_group)
        self.places = {}
        self.places_inflight = False
        self.search = None
        self.search_key = None
        self.poll_inflight = False
        self.costmap = None
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap,
                                 LATCHED)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.status_pub = self.create_publisher(TaskStatus, '/task/status', LATCHED)
        self.events_pub = self.create_publisher(TaskEvent, '/task/events', 30)
        self.active_pub = self.create_publisher(Bool, '/come_here/active', LATCHED)
        self.intent_pub = self.create_publisher(ComeHereIntent, '/task/come_here', 10)
        self.heartbeat_pub = self.create_publisher(String, '/motion/heartbeat', 10)
        self.create_subscription(ComeHereIntent, '/intent/come_here', self.on_intent, 10)
        self.create_subscription(TaskRequest, '/intent/task', self.on_intent, 10)
        self.create_subscription(GroundingStatus, '/come_here/status', self.on_status, 10)
        self.create_subscription(TaskGoal, '/come_here/task_goal', self.on_goal, 10)
        self.create_subscription(FastStop, '/fast_stop', self.on_stop, 10)
        self.create_subscription(Odometry, '/odom', self.on_odometry, 20)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/motion/state', self.on_motion_state, LATCHED)
        self.create_service(TaskControl, '/task/control', self.on_control)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        # Steady-clock cancellation, heartbeats and user-wait deadlines remain
        # active while /clock is paused. Navigation budgets still use sim time.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.tick, clock=self.wall_clock)
        self.create_timer(SEARCH_POLL_S, self.poll_search, clock=self.wall_clock)
        self.create_timer(PLACES_REFRESH_S, self.refresh_places, clock=self.wall_clock)
        self.last_status_wall = 0.0
        self.publish_status()
        self.get_logger().info('correlated task manager ready')

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def synchronize(self):
        self.check_arrival()
        self.monitor.tick()
        self.flush()

    def tick(self):
        self.synchronize()
        if time.monotonic() - self.last_status_wall >= 0.5:
            self.publish_status()

    def publish_status(self):
        m = self.monitor
        status = TaskStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.task_id = m.task_id
        status.attempt_id = m.attempt_id
        status.state = m.state
        status.reason = m.reason
        status.target_label = self.target_label if m.task_id else ''
        status.has_goal = m.goal_pose is not None
        if status.has_goal:
            status.goal_pose = m.goal_pose
        status.distance_remaining = float(m.distance_remaining)
        status.active_elapsed = float(m.active_elapsed)
        status.motion_elapsed = float(m.motion_elapsed)
        status.user_wait_elapsed = float(m.user_wait_elapsed)
        status.wait_remaining = float(max(0.0, m.wait_deadline - time.monotonic())
                                      if m.wait_deadline is not None else 0.0)
        status.available_actions = m.available_actions()
        status.event_id = m.last_event['event_id'] if m.last_event else ''
        self.status_pub.publish(status)
        active = m.state not in TERMINAL and m.state != 'FAULTED'
        self.active_pub.publish(Bool(data=active))
        self.last_status_wall = time.monotonic()

    def flush(self):
        # Effects can synchronously cause additional effects (e.g. unavailable
        # Nav2); drain them without recursively invoking the lifecycle timer.
        while self.monitor.effects:
            for effect in self.monitor.take_effects():
                kind = effect['kind']
                if kind == 'event':
                    msg = TaskEvent()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    for key, value in effect['event'].items():
                        setattr(msg, key, value)
                    self.events_pub.publish(msg)
                    self.get_logger().info('%s %s: %s' % (msg.state, msg.kind, msg.reason))
                    self.publish_status()
                elif kind == 'locate':
                    if isinstance(effect['payload'], TaskRequest):
                        self.locate_named(effect['payload'], effect['task_id'],
                                          effect['attempt_id'])
                        continue
                    msg = copy.deepcopy(effect['payload'])
                    msg.task_id = effect['task_id']
                    msg.attempt_id = effect['attempt_id']
                    self.intent_pub.publish(msg)
                elif kind == 'send_goal':
                    self.send_goal(effect['serial'], effect['pose'])
                elif kind == 'cancel_goal':
                    self.cancel_goal(effect['serial'])
                elif kind == 'gate_stop':
                    self.request_gate_stop()
                elif kind == 'arm_motion':
                    self.arm_motion(effect['serial'], effect['token'])
                elif kind == 'heartbeat':
                    self.heartbeat_pub.publish(String(data=effect['token']))

    def locate_named(self, request, task_id, attempt_id):
        """Named target -> pose from location memory, then the normal lifecycle."""
        if request.kind == 'find_object' and self.object_mode() != 'memory':
            self.locate_object(request, task_id, attempt_id)
            return
        names = [request.target]
        if request.kind == 'find_object':
            # Baseline: an object is only a taught point. «Стілець на кухні»
            # first tries a point taught under that phrase, then «стілець».
            base = OBJECT_NAMES.get(request.target, request.target)
            names = [base]
            if request.qualifier.strip():
                names.insert(0, '%s %s' % (base, request.qualifier.strip()))
        if not self.locations.service_is_ready():
            self.monitor.grounding_failed(task_id, attempt_id, 'location_memory_unavailable')
            return
        self.lookup_location(names, task_id, attempt_id, request.kind)

    def lookup_location(self, names, task_id, attempt_id, kind):
        future = self.locations.call_async(GetLocation.Request(name=names[0]))
        future.add_done_callback(
            lambda f, t=task_id, a=attempt_id, k=kind, n=names:
            self.on_location(f, t, a, k, n))

    def on_location(self, future, task_id, attempt_id, kind, names):
        self.synchronize()
        name = names[0]
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            result, detail = None, str(exc)
        else:
            detail = ''
        if (result is not None and not result.found and len(names) > 1
                and self.monitor.matches(task_id, attempt_id)):
            self.lookup_location(names[1:], task_id, attempt_id, kind)
            return
        if result is None or not result.found:
            reason = 'unknown_location' if kind == 'go_to_location' else 'object_not_found'
            self.monitor.grounding_failed(task_id, attempt_id, reason, detail or name)
        elif result.stale:
            self.monitor.grounding_failed(task_id, attempt_id, 'location_stale', name)
        else:
            pose = result.pose
            pose.header.stamp = self.get_clock().now().to_msg()
            self.monitor.target(task_id, attempt_id, pose, 'location')
        self.flush()

    # -- objects ------------------------------------------------------------------

    def object_mode(self):
        return self.get_parameter('object_mode').value

    def on_parameters(self, params):
        for param in params:
            if param.name == 'object_mode' and param.value not in OBJECT_MODES:
                return SetParametersResult(successful=False,
                                           reason='object_mode: one of %s' % (OBJECT_MODES,))
        return SetParametersResult(successful=True)

    def on_costmap(self, msg):
        info = msg.info
        self.costmap = Grid(msg.data, info.width, info.height, info.resolution,
                            info.origin.position.x, info.origin.position.y)

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return (t.x, t.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                     1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def pose_msg(self, x, y, yaw):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = float(x), float(y)
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def refresh_places(self):
        """Taught places with poses, for search viewpoints and «на кухні»."""
        if self.places_inflight or not self.location_names.service_is_ready() \
                or not self.locations.service_is_ready():
            return
        self.places_inflight = True
        future = self.location_names.call_async(ListLocations.Request())
        future.add_done_callback(self.on_place_names)

    def on_place_names(self, future):
        try:
            names = list(future.result().names)
        except Exception:  # noqa: BLE001
            self.places_inflight = False
            return
        for stale in set(self.places) - set(names):
            self.places.pop(stale, None)
        pending = set(names)
        if not pending:
            self.places_inflight = False
        for name in names:
            f = self.locations.call_async(GetLocation.Request(name=name))
            f.add_done_callback(lambda f, n=name: self.on_place_pose(f, n, pending))

    def on_place_pose(self, future, name, pending):
        pending.discard(name)
        if not pending:
            self.places_inflight = False
        try:
            result = future.result()
        except Exception:  # noqa: BLE001
            return
        if not result.found or result.stale:
            self.places.pop(name, None)
            return
        p = result.pose.pose
        yaw = math.atan2(2.0 * (p.orientation.w * p.orientation.z),
                         1.0 - 2.0 * (p.orientation.z * p.orientation.z))
        self.places[name] = (name, p.position.x, p.position.y, yaw)

    def place_matching(self, phrase):
        """Taught place named anywhere in a phrase («стілець на кухні» -> кухня)."""
        if not phrase or not self.places:
            return None
        entries = [(name, stem_key(name)) for name in self.places]
        words = normalize(phrase).split()
        spans = [' '.join(words[i:j]) for i in range(len(words))
                 for j in range(len(words), i, -1)]
        for span in spans:
            name, _score = resolve(span, entries)
            if name is not None:
                return self.places[name]
        return None

    def choose_object(self, objects, region, robot_xy):
        """The instance to approach, or None to keep searching."""
        candidates = list(objects)
        if region is not None:
            candidates = [o for o in candidates
                          if math.hypot(o.centroid.x - region[1], o.centroid.y - region[2])
                          <= QUALIFIER_RADIUS_M]
        if not candidates:
            return None
        best = max(o.score for o in candidates)
        strong = [o for o in candidates if o.score >= EVIDENCE_SHARE * best]
        return min(strong, key=lambda o: math.hypot(o.centroid.x - robot_xy[0],
                                                    o.centroid.y - robot_xy[1]))

    def locate_object(self, request, task_id, attempt_id):
        if not self.objects.service_is_ready():
            self.monitor.grounding_failed(task_id, attempt_id, 'object_perception_unavailable')
            return
        if self.search_key != (task_id, attempt_id):
            self.search_key = (task_id, attempt_id)
            self.search = None
        if self.search is not None and self.search.legs > 0:
            # Between search legs: let the detector look from a standing camera.
            timer = []

            def fire():
                timer[0].cancel()
                self.destroy_timer(timer[0])
                self.query_objects(request, task_id, attempt_id)

            timer.append(self.create_timer(SEARCH_DWELL_S, fire, clock=self.wall_clock))
            return
        self.query_objects(request, task_id, attempt_id)

    def query_objects(self, request, task_id, attempt_id):
        if not self.monitor.matches(task_id, attempt_id) or self.monitor.state != 'LOCATING':
            return
        future = self.objects.call_async(QueryObjects.Request(category=request.target,
                                                              mode=self.object_mode()))
        future.add_done_callback(
            lambda f, r=request, t=task_id, a=attempt_id: self.on_objects(f, r, t, a))

    def on_objects(self, future, request, task_id, attempt_id):
        self.synchronize()
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            result, detail = None, str(exc)
        else:
            detail = result.detail if result is not None else ''
        if result is None or not result.ok:
            self.monitor.grounding_failed(task_id, attempt_id,
                                          'object_perception_unavailable', detail)
            self.flush()
            return
        robot = self.robot_pose()
        if robot is None:
            self.monitor.grounding_failed(task_id, attempt_id, 'position_unavailable')
            self.flush()
            return
        region = self.place_matching(request.qualifier)
        chosen = self.choose_object(result.objects, region, robot[:2])
        if chosen is not None:
            polygon = [(p.x, p.y) for p in chosen.footprint] or \
                [(chosen.centroid.x, chosen.centroid.y)]
            goal = pick_object_goal(polygon, robot[:2], self.costmap)
            info = json.dumps({'object': chosen.id, 'source': chosen.source,
                               'score': round(chosen.score, 2),
                               'centroid': [round(chosen.centroid.x, 2),
                                            round(chosen.centroid.y, 2)]})
            if goal is None:
                self.monitor.grounding_failed(task_id, attempt_id, 'object_goal_blocked', info)
            else:
                self.get_logger().info('object %s -> goal %.2f %.2f' % (info, goal[0], goal[1]))
                self.monitor.target(task_id, attempt_id, self.pose_msg(*goal[:3]), 'object')
            self.flush()
            return
        if self.search is None:
            preferred = OBJECT_NAMES.get(request.target)
            places = order_places(list(self.places.values()), robot[:2],
                                  preferred if preferred in self.places else None)
            if region is not None:
                places = [region] + [p for p in places if p[0] != region[0]]
            self.search = ObjectSearch(places)
        leg = self.search.next_leg(robot)
        if leg is None:
            self.monitor.grounding_failed(task_id, attempt_id, 'object_not_found',
                                          json.dumps({'visited': self.search.visited},
                                                     ensure_ascii=False))
        else:
            kind, (x, y, yaw), name = leg
            self.get_logger().info('search leg %d: %s %s' % (self.search.legs, kind, name or ''))
            self.monitor.target(task_id, attempt_id, self.pose_msg(x, y, yaw), 'search')
        self.flush()

    def poll_search(self):
        """During a search leg: stop as soon as the memory knows the object."""
        m = self.monitor
        if (self.poll_inflight or m.nav_mode != 'search'
                or m.state not in {'NAVIGATING', 'RECOVERING'}
                or not isinstance(m.payload, TaskRequest)
                or not self.objects.service_is_ready()):
            return
        request = m.payload
        self.poll_inflight = True
        future = self.objects.call_async(QueryObjects.Request(category=request.target,
                                                              mode=self.object_mode()))
        key = (m.task_id, m.attempt_id, m.nav_serial)
        future.add_done_callback(lambda f, r=request, k=key: self.on_poll(f, r, k))

    def on_poll(self, future, request, key):
        self.poll_inflight = False
        m = self.monitor
        if (m.task_id, m.attempt_id, m.nav_serial) != key:
            return
        try:
            result = future.result()
        except Exception:  # noqa: BLE001
            return
        robot = self.robot_pose()
        if result is None or not result.ok or robot is None:
            return
        region = self.place_matching(request.qualifier)
        if self.choose_object(result.objects, region, robot[:2]) is not None:
            self.synchronize()
            if m.relocate('object_seen'):
                self.flush()

    def on_intent(self, msg):
        self.synchronize()
        if self.pending_manual:
            return
        if isinstance(msg, TaskRequest):
            self.target_label = msg.target if msg.kind == 'go_to_location' else \
                OBJECT_NAMES.get(msg.target, msg.target)
            if msg.kind == 'find_object' and msg.qualifier.strip():
                self.target_label += ' (%s)' % msg.qualifier.strip()
        else:
            self.target_label = 'мовець'
        if self.motion_mode == 'MANUAL' and not self.monitor.busy:
            self.monitor.prepare_manual_exit()
        else:
            self.monitor.begin_intent(msg)
        self.flush()

    def on_goal(self, msg):
        self.synchronize()
        self.monitor.target(msg.task_id, msg.attempt_id, msg.pose)
        self.flush()

    def on_status(self, msg):
        self.synchronize()
        m = self.monitor
        if not m.matches(msg.task_id, msg.attempt_id) or m.state != 'LOCATING':
            return
        if msg.status == GroundingStatus.OK:
            return
        if (msg.status == GroundingStatus.NO_CLUSTER and m.staged_hops < 2
                and m.nav_phase is None and not m.awaiting_phrase):
            pose = self.staged_pose(msg)
            if pose is not None and m.target(msg.task_id, msg.attempt_id, pose, 'staged'):
                self.flush()
                return
        reasons = {GroundingStatus.LOW_DOA_QUALITY: 'low_doa_quality',
                   GroundingStatus.AMBIGUOUS: 'ambiguous',
                   GroundingStatus.NO_CLUSTER: 'no_cluster',
                   GroundingStatus.GOAL_BLOCKED: 'goal_blocked',
                   GroundingStatus.RAY_BLOCKED: 'ray_blocked'}
        m.grounding_failed(msg.task_id, msg.attempt_id,
                           reasons.get(msg.status, 'grounding_failed'), msg.detail)
        self.flush()

    def staged_pose(self, status):
        # Unknown ray extent is not permission for a speculative forward hop.
        if not math.isfinite(status.ray_free_m) or status.ray_free_m <= 0.0:
            return None
        hop = min(STAGED_HOP_MAX_M, status.ray_free_m - STAGED_HOP_CLEARANCE_M)
        if hop < STAGED_HOP_MIN_M or not math.isfinite(status.theta_map_rad):
            return None
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        theta = status.theta_map_rad
        goal.pose.position.x = transform.transform.translation.x + hop * math.cos(theta)
        goal.pose.position.y = transform.transform.translation.y + hop * math.sin(theta)
        goal.pose.orientation.z = math.sin(theta / 2.0)
        goal.pose.orientation.w = math.cos(theta / 2.0)
        return goal

    def send_goal(self, serial, pose):
        if not self.nav.server_is_ready():
            self.monitor.goal_response(serial, False, 'nav2_unavailable')
            return
        goal = NavigateToPose.Goal()
        goal.pose = pose
        try:
            future = self.nav.send_goal_async(
                goal, feedback_callback=lambda feedback, s=serial: self.on_feedback(s, feedback))
            future.add_done_callback(lambda response, s=serial: self.on_goal_response(s, response))
        except Exception as exc:
            # Unknown acceptance is kept as an in-flight request: no replacement
            # goal is allowed merely because the local transport failed.
            self.monitor.stop('goal_send_error', 'FAILED', str(exc))

    def on_goal_response(self, serial, future):
        self.synchronize()
        try:
            handle = future.result()
        except Exception as exc:
            self.monitor.stop('goal_response_error', 'FAILED', str(exc))
            self.flush()
            return
        accepted = handle is not None and handle.accepted
        if accepted:
            self.goal_handles[serial] = handle
            handle.get_result_async().add_done_callback(
                lambda result, s=serial: self.on_result(s, result))
        self.monitor.goal_response(serial, accepted)
        self.flush()

    def cancel_goal(self, serial):
        handle = self.goal_handles.get(serial)
        if handle is None or serial in self.cancel_requested:
            return
        self.cancel_requested.add(serial)
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(lambda result, s=serial: self.cancel_reply(s, result))
        except Exception as exc:
            self.get_logger().error('cancel request failed: %s' % exc)

    def cancel_reply(self, serial, future):
        # A cancellation ACK is not a terminal action result. Keep ownership
        # until get_result_async confirms termination.
        try:
            response = future.result()
            if not response.goals_canceling:
                self.get_logger().warn('goal %d cancellation not acknowledged' % serial)
        except Exception as exc:
            self.get_logger().error('goal %d cancel response: %s' % (serial, exc))

    def on_result(self, serial, future):
        self.synchronize()
        try:
            response = future.result()
        except Exception as exc:
            self.monitor.stop('goal_result_error', 'FAILED', str(exc))
            self.flush()
            return
        self.goal_handles.pop(serial, None)
        self.cancel_requested.discard(serial)
        detail = 'status=%s error_code=%s error_msg=%s' % (
            response.status, getattr(response.result, 'error_code', ''),
            getattr(response.result, 'error_msg', ''))
        self.monitor.result(serial, response.status == 4, detail)
        self.flush()

    def on_feedback(self, serial, msg):
        self.synchronize()
        feedback = msg.feedback
        self.monitor.feedback(serial, float(feedback.distance_remaining),
                              int(feedback.number_of_recoveries))
        self.flush()

    def arm_motion(self, serial, token):
        if not self.motion.service_is_ready():
            self.monitor.arm_response(serial, False)
            return
        request = MotionControl.Request()
        request.mode, request.token = 'AUTO', token
        try:
            future = self.motion.call_async(request)
            future.add_done_callback(lambda result, s=serial: self.on_arm_result(s, result))
        except Exception as exc:
            self.monitor.arm_response(serial, False)
            self.get_logger().error('motion arm failed: %s' % exc)

    def on_arm_result(self, serial, future):
        self.synchronize()
        try:
            accepted = bool(future.result().accepted)
        except Exception:
            accepted = False
        self.monitor.arm_response(serial, accepted)
        self.flush()

    def request_gate_stop(self):
        # No service availability can extend a lease: monitor heartbeats cease
        # immediately and the independent gate expires it on its steady clock.
        if self.motion.service_is_ready():
            request = MotionControl.Request()
            request.mode, request.token = 'STOPPED', ''
            self.motion.call_async(request)

    def check_arrival(self):
        m = self.monitor
        if (m.state != 'STOPPING' or m.stop_destination != 'ARRIVED'
                or m.goal_pose is None or not m.stopped()):
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                m.goal_pose.header.frame_id, 'base_link', rclpy.time.Time())
        except tf2_ros.TransformException:
            return  # Cancellation watchdog remains closed on missing TF.
        # A stale transform cannot certify a newly completed navigation goal.
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
        if abs(self.now_s() - stamp) > 0.5:
            return
        current = tf.transform.translation
        target = m.goal_pose.pose
        distance = math.hypot(current.x - target.position.x,
                              current.y - target.position.y)
        q, g = tf.transform.rotation, target.orientation
        actual_yaw = math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                                1.0 - 2.0 * (q.y*q.y + q.z*q.z))
        target_yaw = math.atan2(2.0 * (g.w*g.z + g.x*g.y),
                                1.0 - 2.0 * (g.y*g.y + g.z*g.z))
        delta = target_yaw - actual_yaw
        turn = abs(math.atan2(math.sin(delta), math.cos(delta)))
        # Nav2's inner goal tolerance leaves room for the final stationary TF
        # estimate; this independent check uses the declared project bounds.
        m.verify_arrival(distance <= self.arrival_xy_tolerance
                         and turn <= self.arrival_yaw_tolerance,
                         'distance=%.3f yaw_error=%.3f' % (distance, turn))

    def on_motion_state(self, msg):
        self.motion_mode = msg.data
        self.monitor.gate_state(msg.data)
        self.flush()

    def report_position(self):
        reason, detail = 'position_unavailable', ''
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
            position = transform.transform.translation
            if (abs(self.now_s() - stamp) <= 0.5
                    and math.isfinite(position.x) and math.isfinite(position.y)):
                reason = 'position_known'
                detail = json.dumps({'frame': 'map', 'x': position.x, 'y': position.y})
        except tf2_ros.TransformException:
            pass
        # A read-only position answer must not replace a task's outcome/reason.
        self.monitor.emit('where', reason, detail, update_reason=False)

    def on_stop(self, msg):
        if not msg.engage:
            return
        self.control_epoch += 1
        self.synchronize()
        self.monitor.stop('stopped_by_user', 'CANCELED')
        self.flush()

    def on_odometry(self, msg):
        twist = msg.twist.twist
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.monitor.on_odometry(math.hypot(twist.linear.x, twist.linear.y),
                                 twist.angular.z, pose.position.x, pose.position.y, yaw)
        self.odom_pose = (pose.position.x, pose.position.y, yaw)

    def on_scan(self, msg):
        """Wheels against lidar while a goal is driven; slip stops the task."""
        m = self.monitor
        if (not self.slip_check or self.odom_pose is None
                or m.state not in ('NAVIGATING', 'RECOVERING')):
            if self.slip.history:
                self.slip.reset()
            return
        if self.lidar_offset is None:
            try:
                tf = self.tf_buffer.lookup_transform('base_footprint', msg.header.frame_id,
                                                     rclpy.time.Time())
            except tf2_ros.TransformException:
                return
            q = tf.transform.rotation
            self.lidar_offset = (tf.transform.translation.x, tf.transform.translation.y,
                                 math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                            1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_max,
                             offset=self.lidar_offset)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.slip.add(stamp, self.odom_pose, points):
            return
        last = self.slip.last
        detail = ('odometry %.2f m / %.2f rad in %.1f s; scans fit: odometry %.3f m, '
                  'standing still %.3f m' % (last['travel_m'], last['turn_rad'],
                                             self.slip.window_s, last['odom_fit_m'],
                                             last['still_fit_m']))
        self.slip.reset()
        if m.slipping(detail):
            self.get_logger().warn('wheels slipping: ' + detail)
            self.flush()

    async def on_control(self, request, response):
        self.synchronize()
        m = self.monitor
        signature = (request.task_id, request.command)
        cached = self.control_results.get(request.request_id)
        if cached is not None:
            response.accepted = cached[0] == signature
            response.detail = cached[1] if response.accepted else 'request_id_reused'
            return response
        if request.task_id and request.task_id != m.task_id:
            response.accepted, response.detail = False, 'stale_task'
            return response
        command = request.command.strip().lower()
        if command in {'cancel', 'retry', 'manual'} and not request.request_id:
            response.accepted, response.detail = False, 'request_id_required'
            return response
        if command == 'where':
            self.report_position()
            response.accepted, response.detail = True, 'where_requested'
        elif command == 'status':
            m.emit('status', m.reason)
            response.accepted, response.detail = True, m.state
        elif command == 'repeat':
            m.emit('repeat', m.reason)
            response.accepted, response.detail = True, 'repeat_requested'
        elif command == 'cancel':
            self.control_epoch += 1
            if m.state not in TERMINAL or m.busy:
                m.stop('canceled_by_user', 'CANCELED')
            response.accepted, response.detail = True, 'cancel_requested'
        elif command == 'retry':
            response.accepted, response.detail = m.request_retry()
        elif command == 'manual':
            if m.busy or m.state not in TERMINAL:
                if m.state not in {'STOPPING', 'FAULTED'}:
                    m.stop('manual_requested', 'CANCELED')
                response.accepted, response.detail = False, 'retry_after_confirmed_stop'
            elif self.pending_manual or not self.motion.service_is_ready():
                response.accepted, response.detail = False, 'motion_unavailable'
            else:
                self.pending_manual = True
                epoch = self.control_epoch
                gate_request = MotionControl.Request()
                gate_request.mode, gate_request.token = 'MANUAL', request.request_id
                try:
                    answer = await self.motion.call_async(gate_request)
                    # FastStop may arrive while the service is outstanding.
                    if epoch != self.control_epoch or m.state not in TERMINAL or m.busy:
                        self.request_gate_stop()
                        response.accepted, response.detail = False, 'manual_interrupted'
                    else:
                        response.accepted, response.detail = answer.accepted, answer.detail
                except Exception as exc:
                    self.request_gate_stop()
                    response.accepted, response.detail = False, 'motion_error: %s' % exc
                finally:
                    self.pending_manual = False
        else:
            response.accepted, response.detail = False, 'unsupported_command'
        self.flush()
        self.publish_status()
        if response.accepted and request.request_id and command in {'cancel', 'retry', 'manual'}:
            self.control_results[request.request_id] = (signature, response.detail)
            while len(self.control_results) > 128:
                self.control_results.popitem(last=False)
        return response


def main():
    rclpy.init()
    node = ApproachManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.monitor.stop('shutdown', 'CANCELED')
        node.flush()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
