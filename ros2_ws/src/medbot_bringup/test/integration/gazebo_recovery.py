#!/usr/bin/env python3
"""Verify bounded recovery against the existing Gazebo/Nav2 stack.

Run after a fresh simulation start, with no other operator issuing commands:
  docker compose exec -T sim /entrypoint.sh python3 \
    /ws/src/medbot_bringup/test/integration/gazebo_recovery.py --ideal-doa

No second simulator or NavigateToPose client is created. A mock utterance runs
through real acoustic grounding and the manager-owned Nav2 action. Four real
Gazebo walls then close every escape route. The temporary case removes them
on the first recovery event; the permanent case waits for a truthful failure.
SLAM measurement accumulation is paused only during each injected obstacle,
so a temporary obstacle cannot become a permanent static-map artifact. Nav2's
scan obstacle layers and Gazebo physics remain active. This is an integration
check, not a scientific comparison of navigation effectiveness.
The optional ideal-DoA control assumes freshly started default noise settings;
it restores the documented default profile and seed during cleanup.
"""

import argparse
import json
import math
import re
import subprocess
import sys
import time
import uuid
from pathlib import Path

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rcl_interfaces.srv import GetParameters
from robot_msgs.msg import FastStop, TaskEvent, TaskGoal, TaskStatus
from robot_msgs.srv import MockSay, PlacePerson, SetDoaNoise, TaskControl
from courier_sim.doa_model import (DEFAULT_BIAS_DEG, DEFAULT_DROPOUT_P,
                                   DEFAULT_OUTLIER_P, DEFAULT_SIGMA_DEG)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import Pause
from std_msgs.msg import Bool


HALF_WIDTH = 0.48
THICKNESS = 0.06
WORLD = 'apartment'
TERMINAL = {'ARRIVED', 'FAILED', 'CANCELED', 'FAULTED', 'WAITING_USER'}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def gz_request(service, request_type, response_type, request=''):
    result = subprocess.run(
        ['gz', 'service', '-s', f'/world/{WORLD}/{service}',
         '--reqtype', request_type, '--reptype', response_type,
         '--timeout', '3000', '--req', request],
        capture_output=True, text=True, timeout=5)
    if result.returncode:
        raise RuntimeError(f'Gazebo {service}: {result.stderr.strip()}')
    return result.stdout


def gz_change(service, request_type, request):
    output = gz_request(service, request_type, 'gz.msgs.Boolean', request)
    if not re.search(r'data:\s*true\b', output):
        raise RuntimeError(f'Gazebo {service} not acknowledged: {output.strip()}')


def barrier_sdf(name, x, y):
    walls = []
    for i, (dx, dy, sx, sy) in enumerate([
        (HALF_WIDTH, 0, THICKNESS, 2 * HALF_WIDTH + THICKNESS),
        (-HALF_WIDTH, 0, THICKNESS, 2 * HALF_WIDTH + THICKNESS),
        (0, HALF_WIDTH, 2 * HALF_WIDTH + THICKNESS, THICKNESS),
        (0, -HALF_WIDTH, 2 * HALF_WIDTH + THICKNESS, THICKNESS),
    ]):
        geometry = f'<geometry><box><size>{sx} {sy} 0.8</size></box></geometry>'
        walls.append(f'<link name="wall_{i}"><pose>{dx} {dy} 0.4 0 0 0</pose>'
                     f'<collision name="collision">{geometry}</collision>'
                     f'<visual name="visual">{geometry}</visual></link>')
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<pose>{x} {y} 0 0 0 0</pose>{"".join(walls)}</model></sdf>')


class RecoveryFixture(Node):
    def __init__(self, timeout, ideal_doa):
        super().__init__('gazebo_recovery_fixture', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.timeout = timeout
        self.ideal_doa = ideal_doa
        self.noise_modified = False
        self.status = self.gt = self.person = self.scan = self.odom = None
        self.clock = None
        self.scan_count = 0
        self.cmd = Twist()
        self.events, self.grounding_goals = [], []
        self.nav_ids = set()
        self.barrier = None
        self.slam_paused_by_us = False
        self.original_person = None
        self.person_modified = False
        self.task_owned = None
        self.results = []
        self.expected_person = None
        self.speaking = False
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TaskStatus, '/task/status',
                                 lambda m: setattr(self, 'status', m), latched)
        self.create_subscription(TaskEvent, '/task/events', self.on_event, 100)
        self.create_subscription(TaskGoal, '/come_here/task_goal', self.grounding_goals.append, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_nav_status, latched)
        self.create_subscription(PoseStamped, '/gt/robot_pose',
                                 lambda m: setattr(self, 'gt', m), 10)
        self.create_subscription(PoseStamped, '/gt/person_pose',
                                 lambda m: setattr(self, 'person', m), 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', m), 10)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Bool, '/tts/speaking',
                                 lambda m: setattr(self, 'speaking', m.data), latched)
        self.stop = self.create_publisher(FastStop, '/fast_stop', 10)
        self.place = self.create_client(PlacePerson, '/mock/place_person')
        self.say = self.create_client(MockSay, '/mock/say')
        self.noise = self.create_client(SetDoaNoise, '/mock/set_doa_noise')
        self.control = self.create_client(TaskControl, '/task/control')
        self.pause = self.create_client(Pause, '/slam_toolbox/pause_new_measurements')
        self.slam_parameters = self.create_client(GetParameters, '/slam_toolbox/get_parameters')
        self.navigator_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def on_clock(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_event(self, msg):
        self.events.append(msg)
        print(f'event {msg.task_id[:8]} {msg.kind}: {msg.state}/{msg.reason}', flush=True)

    def on_scan(self, msg):
        self.scan, self.scan_count = msg, self.scan_count + 1

    def on_nav_status(self, msg):
        self.nav_ids.update(bytes(s.goal_info.goal_id.uuid).hex() for s in msg.status_list)

    def wait(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError(f'timeout: {label}; status={self.status}')

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def call(self, client, request, timeout=10):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'unavailable service: {client.srv_name}')
        future = client.call_async(request)
        self.wait(future.done, timeout, client.srv_name)
        return future.result()

    def command(self, command):
        result = self.call(self.control, TaskControl.Request(
            task_id=self.task_owned or '', request_id=uuid.uuid4().hex, command=command))
        if not result.accepted:
            raise RuntimeError(f'{command} refused: {result.detail}')

    def initialize(self):
        self.wait(lambda: all(m is not None for m in
                              (self.status, self.gt, self.scan, self.odom, self.clock)),
                  30, 'live stack')
        if self.status.state not in {'IDLE', 'ARRIVED', 'CANCELED', 'FAILED'}:
            raise RuntimeError('existing task active; fixture will not interrupt it')
        before = self.clock
        self.wait(lambda: self.clock > before + 0.25, 10, 'advancing Gazebo clock')
        ready_by = time.monotonic() + 45
        while self.call(self.navigator_state, GetState.Request(), 30).current_state.id != 3:
            if time.monotonic() >= ready_by:
                raise RuntimeError('Nav2 navigator did not become active')
            self.spin_for(0.5)
        scene = gz_request('scene/info', 'gz.msgs.Empty', 'gz.msgs.Scene')
        if re.search(r'\bname:\s*"person"', scene):
            self.wait(lambda: self.person is not None, 10, 'original person pose')
            p = self.person.pose
            self.original_person = (p.position.x, p.position.y, yaw(p.orientation))
        self.spin_for(0.5)  # Receive the latched action-goal history before baseline.
        if self.ideal_doa:
            self.noise_modified = True
            response = self.call(self.noise, SetDoaNoise.Request(
                sigma_deg=0.0, bias_deg=0.0, p_outlier=0.0, p_dropout=0.0,
                seed=20260830, profile='gazebo_recovery_control'))
            if not response.ok:
                raise RuntimeError('ideal DoA fixture profile refused')

    def preconditions(self):
        p = self.gt.pose
        x, y, heading = p.position.x, p.position.y, yaw(p.orientation)
        # The fresh spawn and the first case's destination are in this clear
        # southern lane. Never teleport the robot or assume arbitrary free space.
        if not (-0.8 <= x <= 0.9 and -2.0 <= y <= -1.45 and abs(heading) <= 0.2):
            raise RuntimeError('fixture requires fresh spawn / clear southern lane; '
                               f'got world pose {(x, y, heading)}')
        ranges = [d for d in self.scan.ranges
                  if math.isfinite(d) and self.scan.range_min <= d <= self.scan.range_max]
        if not ranges or min(ranges) < 0.55:
            raise RuntimeError('less than 0.55 m measured clearance around barrier fixture')
        if not self.stopped():
            raise RuntimeError('robot must be stopped before the fixture')
        return x, y, heading

    def stopped(self):
        if self.odom is None:
            return False
        v = self.odom.twist.twist
        return (abs(self.cmd.linear.x) < 1e-4 and abs(self.cmd.angular.z) < 1e-4
                and math.hypot(v.linear.x, v.linear.y) < 0.04 and abs(v.angular.z) < 0.05)

    def place_person(self, pose):
        x, y, heading = pose
        response = self.call(self.place, PlacePerson.Request(
            name='person', x=x, y=y, yaw=heading), 30)
        if not response.ok:
            raise RuntimeError(f'person placement failed: {response.detail}')

    def pause_mapping(self):
        if self.mapping_paused():
            raise RuntimeError('SLAM was already paused before fixture')
        # Ownership is recorded before a toggle with a possibly lost reply.
        # Cleanup reads the state instead of blindly toggling it a second time.
        self.slam_paused_by_us = True
        response = self.call(self.pause, Pause.Request())
        if not response.status or not self.mapping_paused():
            raise RuntimeError('SLAM pause not confirmed')

    def mapping_paused(self):
        response = self.call(self.slam_parameters,
                             GetParameters.Request(names=['paused_new_measurements']))
        if len(response.values) != 1 or response.values[0].type != 1:
            raise RuntimeError('SLAM pause-state parameter unavailable')
        return response.values[0].bool_value

    def remove_barrier(self):
        if self.barrier:
            gz_change('remove', 'gz.msgs.Entity',
                      f'name: {json.dumps(self.barrier)}, type: MODEL')
            self.barrier = None

    def restore_mapping(self):
        if self.slam_paused_by_us:
            # Give fresh unblocked scans to downstream obstacle layers first.
            count = self.scan_count
            try:
                self.wait(lambda: self.scan_count >= count + 4, 10, 'unblocked scans')
            finally:
                if self.mapping_paused():
                    response = self.call(self.pause, Pause.Request())
                    if not response.status or self.mapping_paused():
                        raise RuntimeError('SLAM resume not confirmed')
                self.slam_paused_by_us = False

    def spawn_barrier(self):
        p = self.gt.pose
        current = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        dx = self.status.goal_pose.pose.position.x - current.transform.translation.x
        dy = self.status.goal_pose.pose.position.y - current.transform.translation.y
        rotation = yaw(p.orientation) - yaw(current.transform.rotation)
        wx = math.cos(rotation) * dx - math.sin(rotation) * dy
        wy = math.sin(rotation) * dx + math.cos(rotation) * dy
        if max(abs(wx), abs(wy)) <= HALF_WIDTH + 0.3:
            raise RuntimeError('target not safely outside the injected barrier')
        person_distance = math.hypot(p.position.x + wx - self.expected_person[0],
                                    p.position.y + wy - self.expected_person[1])
        if not 0.45 <= person_distance <= 0.95:
            raise RuntimeError(f'acoustic target not near fixture person: {person_distance:.3f} m')
        self.barrier = 'recovery_fixture_' + uuid.uuid4().hex
        sdf = barrier_sdf(self.barrier, p.position.x, p.position.y)
        # Keep the name for finally-cleanup even if the create outcome is unknown.
        gz_change('create', 'gz.msgs.EntityFactory',
                  f'sdf: {json.dumps(sdf)}, name: {json.dumps(self.barrier)}, allow_renaming: false')

    def case(self, mode):
        x, y, heading = self.preconditions()
        baseline = set(self.nav_ids)
        old_task = self.status.task_id
        started = time.monotonic()
        self.person_modified = True
        self.expected_person = (x + 1.6 * math.cos(heading), y + 1.6 * math.sin(heading),
                                math.atan2(math.sin(heading + math.pi), math.cos(heading + math.pi)))
        self.place_person(self.expected_person)
        self.spin_for(1)
        try:
            self.wait(lambda: not self.speaking, 20, 'voice channel idle before utterance')
            self.pause_mapping()
            response = self.call(self.say, MockSay.Request(text='Роботе, до мене!', duration=1.2))
            if not response.ok:
                raise RuntimeError('mock utterance refused')
            self.wait(lambda: self.status.task_id != old_task, 15, 'new correlated task')
            self.task_owned = self.status.task_id
            self.wait(lambda: self.status.state in {'NAVIGATING', 'RECOVERING'} | TERMINAL,
                      20, 'real navigation start')
            if self.status.state != 'NAVIGATING' or not self.status.has_goal:
                raise AssertionError(f'grounding/navigation failed before injection: {self.status}')
            if not any(g.task_id == self.task_owned and g.attempt_id == self.status.attempt_id
                       for g in self.grounding_goals):
                raise AssertionError('missing correlated acoustic TaskGoal')
            self.spawn_barrier()
            injected_sim = self.clock
            recoveries = lambda: [e for e in self.events if e.task_id == self.task_owned
                                  and e.kind == 'recovering' and e.reason == 'nav2_recovery']
            self.wait(lambda: bool(recoveries()) or self.status.state in TERMINAL,
                      max(0.1, self.timeout - (time.monotonic() - started)),
                      'first real Nav2 recovery')
            if len(recoveries()) != 1:
                raise AssertionError('expected exactly one real recovery before termination')
            recovery_sim = self.clock
            if mode == 'temporary':
                self.remove_barrier()
            self.wait(lambda: self.status.state in TERMINAL,
                      max(0.1, self.timeout - (time.monotonic() - started)),
                      'terminal task state')
            expected = 'ARRIVED' if mode == 'temporary' else 'WAITING_USER'
            if self.status.state != expected:
                raise AssertionError(f'{mode}: expected {expected}, got {self.status}')
            if mode == 'permanent' and self.status.reason != 'navigation_failed':
                raise AssertionError('permanent obstacle must fail through Nav2, not task deadline')
            self.wait(self.stopped, 5, 'verified stop')
            self.spin_for(0.3)
            if len(recoveries()) != 1 or len(self.nav_ids - baseline) != 1:
                raise AssertionError('recovery created extra events or replacement Nav2 goals')
            record = {'case': mode, 'passed': True, 'task_id': self.task_owned,
                      'nav_goal_ids': sorted(self.nav_ids - baseline), 'recoveries': 1,
                      'state': self.status.state, 'reason': self.status.reason,
                      'injection_to_recovery_sim_s': recovery_sim - injected_sim,
                      'wall_s': round(time.monotonic() - started, 3),
                      'events': [{'kind': e.kind, 'state': e.state, 'reason': e.reason,
                                  'detail': e.detail} for e in self.events
                                 if e.task_id == self.task_owned]}
            self.results.append(record)
            print(json.dumps(record, ensure_ascii=False), flush=True)
        finally:
            # Stop first, remove only our model, then restore mapping. Nested
            # finally clauses still run if one cleanup operation fails.
            try:
                if self.task_owned and self.status.state not in {'ARRIVED', 'CANCELED', 'FAILED'}:
                    try:
                        self.command('cancel')
                    except Exception:
                        self.stop.publish(FastStop(engage=True, reason='gazebo_fixture_cleanup'))
                    self.wait(lambda: self.status.state == 'CANCELED' and self.stopped(),
                              10, 'cleanup cancellation')
            finally:
                try:
                    self.remove_barrier()
                finally:
                    self.restore_mapping()

    def cleanup(self):
        try:
            self.remove_barrier()
        finally:
            try:
                self.restore_mapping()
            finally:
                try:
                    if self.person_modified:
                        if self.original_person:
                            self.place_person(self.original_person)
                        else:
                            gz_change('remove', 'gz.msgs.Entity', 'name: "person", type: MODEL')
                finally:
                    if self.noise_modified:
                        response = self.call(self.noise, SetDoaNoise.Request(
                            sigma_deg=DEFAULT_SIGMA_DEG, bias_deg=DEFAULT_BIAS_DEG,
                            p_outlier=DEFAULT_OUTLIER_P, p_dropout=DEFAULT_DROPOUT_P,
                            seed=20260830, profile='default'))
                        if not response.ok:
                            raise RuntimeError('default DoA profile restore refused')
                        self.noise_modified = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('temporary', 'permanent', 'both'), default='both')
    parser.add_argument('--timeout', type=float, default=180,
                        help='maximum wall seconds per case, excluding cleanup')
    parser.add_argument('--output', default='/ws/logs/integration/gazebo_recovery.json')
    parser.add_argument('--ideal-doa', action='store_true',
                        help='fresh stack only: zero bearing noise, then restore default profile')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = RecoveryFixture(args.timeout, args.ideal_doa)
    error = None
    try:
        node.initialize()
        for mode in ('temporary', 'permanent') if args.case == 'both' else (args.case,):
            node.case(mode)
    except Exception as exc:
        error = f'{type(exc).__name__}: {exc}'
        print(error, file=sys.stderr, flush=True)
    finally:
        try:
            node.cleanup()
        except Exception as exc:
            error = (error + '; ' if error else '') + f'cleanup: {exc}'
        output = {'passed': error is None, 'cases': node.results, 'error': error,
                  'events': [{'task_id': e.task_id, 'kind': e.kind, 'state': e.state,
                              'reason': e.reason, 'detail': e.detail} for e in node.events],
                  'ideal_doa_control': args.ideal_doa,
                  'scope': 'Real Gazebo obstacles, real Nav2, real manager; mock speech input.'}
        path = Path(args.output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(output, ensure_ascii=False, indent=2) + '\n')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if error is None else 1


if __name__ == '__main__':
    sys.exit(main())
