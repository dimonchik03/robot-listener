#!/usr/bin/env python3
"""Own the correlated task and the single Nav2 goal until its terminal result.

Feedback is emitted as typed events. Playback, browser transport and speech
policy belong to robot_feedback and never participate in motion permission.

Two ways to obtain the target, one lifecycle:
  /intent/come_here (ComeHereIntent)  acoustic grounding of the speaker
  /intent/task (TaskRequest)          a named target: a taught location
                                      (courier_memory), or an object class.
Objects are resolved through location memory for now - the baseline's
"objects only as taught points" - until the RGB-D grounder is connected.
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
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

from robot_approach.task_monitor import TaskMonitor, TERMINAL
from robot_msgs.msg import (ComeHereIntent, FastStop, GroundingStatus,
                            TaskEvent, TaskGoal, TaskRequest, TaskStatus)
from robot_msgs.srv import GetLocation, MotionControl, TaskControl

# Object class -> the Ukrainian name a taught point would carry (memory fallback).
OBJECT_NAMES = {'table': 'стіл', 'chair': 'стілець', 'sofa': 'диван', 'armchair': 'крісло'}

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
        self.create_subscription(String, '/motion/state', self.on_motion_state, LATCHED)
        self.create_service(TaskControl, '/task/control', self.on_control)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        # Steady-clock cancellation, heartbeats and user-wait deadlines remain
        # active while /clock is paused. Navigation budgets still use sim time.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.tick, clock=self.wall_clock)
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
        name = request.target
        if request.kind == 'find_object':
            name = OBJECT_NAMES.get(request.target, request.target)
        if not self.locations.service_is_ready():
            self.monitor.grounding_failed(task_id, attempt_id, 'location_memory_unavailable')
            return
        future = self.locations.call_async(GetLocation.Request(name=name))
        future.add_done_callback(
            lambda f, t=task_id, a=attempt_id, k=request.kind, n=name:
            self.on_location(f, t, a, k, n))

    def on_location(self, future, task_id, attempt_id, kind, name):
        self.synchronize()
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            result, detail = None, str(exc)
        else:
            detail = ''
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

    def on_intent(self, msg):
        self.synchronize()
        if self.pending_manual:
            return
        if isinstance(msg, TaskRequest):
            self.target_label = msg.target if msg.kind == 'go_to_location' else \
                OBJECT_NAMES.get(msg.target, msg.target)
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
