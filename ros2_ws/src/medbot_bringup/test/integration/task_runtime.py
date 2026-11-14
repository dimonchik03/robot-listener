#!/usr/bin/env python3
"""Exercise real ROS adapters against a deterministic Nav2 test double.

Run in an isolated ROS_DOMAIN_ID, never alongside the Gazebo stack. The double
validates lifecycle/transport, not navigation accuracy or physical performance.
"""
import json
import math
import os
import signal
import subprocess
import threading
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav2_msgs.action import NavigateToPose, ComputePathToPose, FollowPath
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Twist
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from robot_msgs.msg import ComeHereIntent, TaskGoal, TaskStatus, TaskEvent, FastStop
from robot_msgs.srv import TaskControl


class Fixture(Node):
    def __init__(self):
        super().__init__('monitor_runtime_fixture')
        self.mode = 'success'
        self.x = 0.0
        self.now = 1.0
        self.publish_tf = True
        self.status = None
        self.events = []
        self.output = Twist()
        self.cancel_count = 0
        self.goal_count = 0
        self.group = ReentrantCallbackGroup()
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.tf = TransformBroadcaster(self)
        self.cmd = self.create_publisher(Twist, '/cmd_vel_auto', 1)
        self.intent = self.create_publisher(ComeHereIntent, '/intent/come_here', 10)
        self.target = self.create_publisher(TaskGoal, '/come_here/task_goal', 10)
        self.stop_pub = self.create_publisher(FastStop, '/fast_stop', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TaskStatus, '/task/status', self.on_status, qos)
        self.create_subscription(TaskEvent, '/task/events', self.events.append, 100)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'output', m), 10)
        self.create_subscription(ComeHereIntent, '/task/come_here', self.locate, 10)
        self.control = self.create_client(TaskControl, '/task/control', callback_group=self.group)
        self.server = ActionServer(self, NavigateToPose, 'navigate_to_pose',
                                   execute_callback=self.execute, callback_group=self.group,
                                   goal_callback=self.accept, cancel_callback=self.cancel)
        self.nav_probe = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(.05, self.tick)

    def on_status(self, msg):
        self.status = msg

    def tick(self):
        self.now += .05
        msg = Clock()
        msg.clock.sec = int(self.now)
        msg.clock.nanosec = int((self.now % 1) * 1e9)
        self.clock_pub.publish(msg)
        odom = Odometry()
        odom.header.stamp = msg.clock
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.orientation.w = 1.0
        self.odom.publish(odom)
        tf = TransformStamped()
        tf.header.stamp = msg.clock
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.rotation.w = 1.0
        if self.publish_tf:
            self.tf.sendTransform(tf)

    def locate(self, req):
        goal = TaskGoal(task_id=req.task_id, attempt_id=req.attempt_id)
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.x + .1
        goal.pose.pose.orientation.w = 1.0
        self.target.publish(goal)

    def accept(self, _):
        if self.mode == 'late':
            time.sleep(.7)
        return GoalResponse.REJECT if self.mode == 'reject' else GoalResponse.ACCEPT

    def cancel(self, _):
        self.cancel_count += 1
        return CancelResponse.ACCEPT

    def execute(self, handle):
        self.goal_count += 1
        mode = self.mode
        start = time.monotonic()
        while time.monotonic() - start < (20 if mode in ('hang', 'late') else 1.0):
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result()
            fb = NavigateToPose.Feedback()
            fb.current_pose = handle.request.pose
            fb.distance_remaining = .1
            fb.number_of_recoveries = 1 if mode == 'blocked' else 0
            handle.publish_feedback(fb)
            tw = Twist()
            tw.linear.x = .1
            self.cmd.publish(tw)
            time.sleep(.05)
        self.cmd.publish(Twist())
        result = NavigateToPose.Result()
        if mode in ('blocked', 'no_route'):
            result.error_code = (FollowPath.Result.FAILED_TO_MAKE_PROGRESS if mode == 'blocked'
                                 else ComputePathToPose.Result.NO_VALID_PATH)
            result.error_msg = 'fixture blocked path' if mode == 'blocked' else 'fixture no valid path'
            handle.abort()
        else:
            self.x = handle.request.pose.pose.position.x
            time.sleep(.2)
            handle.succeed()
        return result

    def new_task(self, mode):
        self.mode = mode
        previous = self.status.task_id if self.status else ''
        intent = ComeHereIntent(transcript='до мене')
        self.intent.publish(intent)
        wait(lambda: self.status and self.status.task_id != previous, 5, 'new task')
        return self.status.task_id

    def command(self, command):
        req = TaskControl.Request(task_id=self.status.task_id,
                                  request_id=uuid.uuid4().hex, command=command)
        future = self.control.call_async(req)
        wait(future.done, 4, command)
        return future.result()


def wait(pred, timeout, label):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        time.sleep(.03)
    raise AssertionError('timeout: ' + label)


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '87':
        raise RuntimeError('Run this fixture with ROS_DOMAIN_ID=87 to isolate it from Gazebo')
    processes = []
    logs = []
    rclpy.init()
    fixture = Fixture()
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(fixture)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    results = []
    Path('/ws/logs/integration').mkdir(parents=True, exist_ok=True)
    try:
        for package, executable in [('medbot_bringup', 'motion_gate.py'),
                                     ('robot_approach', 'approach_manager.py')]:
            log = open('/ws/logs/integration/' + executable + '.log', 'w')
            logs.append(log)
            args = ['ros2', 'run', package, executable, '--ros-args', '-p', 'use_sim_time:=true']
            if package == 'robot_approach':
                # Shorten only this isolated fixture; production defaults remain 60/180/30.
                args += ['-p', 'nav_timeout_s:=3.0', '-p', 'task_timeout_s:=30.0']
            processes.append(subprocess.Popen(args,
                                              stdout=log, stderr=subprocess.STDOUT,
                                              start_new_session=True))
        wait(lambda: fixture.status is not None and fixture.control.service_is_ready(), 15, 'startup')
        time.sleep(.8)
        idle_reason = fixture.status.reason
        assert fixture.command('where').accepted
        wait(lambda: any(e.kind == 'where' for e in fixture.events), 2, 'position answer')
        answer = [e for e in fixture.events if e.kind == 'where'][-1]
        assert answer.reason == 'position_known'
        assert json.loads(answer.detail) == {'frame': 'map', 'x': fixture.x, 'y': 0.0}
        assert fixture.status.state == 'IDLE' and fixture.status.reason == idle_reason
        assert fixture.goal_count == 0
        fixture.publish_tf = False
        time.sleep(.8)
        assert fixture.command('where').accepted
        wait(lambda: any(e.kind == 'where' and e.reason == 'position_unavailable'
                         for e in fixture.events), 2, 'stale position refused')
        answer = [e for e in fixture.events if e.kind == 'where'][-1]
        assert answer.detail == ''
        assert fixture.status.state == 'IDLE' and fixture.status.reason == idle_reason
        assert fixture.goal_count == 0
        fixture.publish_tf = True
        results.append('where_reports_fresh_coordinates_only_without_changing_task')
        task = fixture.new_task('success')
        wait(lambda: fixture.status.state == 'ARRIVED', 8, 'success')
        wait(lambda: any(e.task_id == task and e.kind == 'arrived' for e in fixture.events),
             2, 'arrival event')
        assert abs(fixture.output.linear.x) < 1e-9
        results.append('success_confirmed_stopped')
        before = len([e for e in fixture.events if e.task_id == task and e.kind == 'arrived'])
        fixture.stop_pub.publish(FastStop(engage=True, reason='post_success'))
        time.sleep(.7)
        assert len([e for e in fixture.events if e.task_id == task and e.kind in ('arrived', 'stopped')]) == before
        results.append('terminal_stop_idempotent')

        task = fixture.new_task('blocked')
        wait(lambda: fixture.status.state == 'WAITING_USER', 8, 'blocked waiting')
        wait(lambda: any(e.task_id == task and e.kind == 'waiting' for e in fixture.events),
             2, 'blocked waiting event')
        recoveries = [e for e in fixture.events if e.task_id == task and e.kind == 'recovering']
        assert len(recoveries) == 1
        assert recoveries[0].reason == 'nav2_recovery'
        assert fixture.status.reason == 'navigation_failed'
        assert any(e.task_id == task and 'error_code=105' in e.detail for e in fixture.events)
        assert abs(fixture.output.linear.x) < 1e-9
        results.append('single_recovery_then_failure_waits_stopped')
        stale = TaskGoal(task_id=task, attempt_id=fixture.status.attempt_id)
        stale.pose.header.frame_id = 'map'
        stale.pose.pose.orientation.w = 1.0
        count = fixture.goal_count
        assert fixture.command('retry').accepted
        fixture.target.publish(stale)
        time.sleep(.5)
        assert fixture.goal_count == count
        assert fixture.status.state == 'LOCATING'
        results.append('retry_requires_fresh_acoustic_target')
        assert fixture.command('cancel').accepted
        wait(lambda: fixture.status.state == 'CANCELED', 5, 'cancel retry')

        task = fixture.new_task('no_route')
        wait(lambda: fixture.status.state == 'WAITING_USER', 8, 'no route waiting')
        wait(lambda: any(e.task_id == task and e.kind == 'waiting' for e in fixture.events),
             2, 'no route waiting event')
        assert fixture.status.reason == 'navigation_failed'
        assert any(e.task_id == task and 'error_code=208' in e.detail for e in fixture.events)
        assert not any(e.task_id == task and e.kind == 'recovering' for e in fixture.events)
        assert abs(fixture.output.linear.x) < 1e-9
        results.append('no_route_preserves_error_and_waits_stopped')
        assert fixture.command('cancel').accepted
        wait(lambda: fixture.status.state == 'CANCELED', 5, 'cancel no route')

        count = fixture.cancel_count
        task = fixture.new_task('hang')
        wait(lambda: fixture.status.state == 'NAVIGATING', 5, 'timeout navigation started')
        wait(lambda: fixture.status.state == 'WAITING_USER', 8, 'navigation timeout canceled')
        assert fixture.status.reason == 'navigation_timeout'
        assert fixture.cancel_count == count + 1
        assert abs(fixture.output.linear.x) < 1e-9
        assert not any(e.task_id == task and e.kind == 'arrived' for e in fixture.events)
        results.append('sim_deadline_cancels_goal_and_waits_stopped')
        assert fixture.command('cancel').accepted
        wait(lambda: fixture.status.state == 'CANCELED', 5, 'cancel timed out task')

        fixture.new_task('hang')
        wait(lambda: fixture.status.state == 'NAVIGATING', 5, 'running')
        fixture.stop_pub.publish(FastStop(engage=True, reason='test_stop'))
        wait(lambda: fixture.status.state == 'CANCELED', 6, 'stop cancellation')
        assert fixture.cancel_count >= 1
        assert abs(fixture.output.linear.x) < 1e-9
        results.append('stop_cancels_goal_and_blocks_velocity')

        fixture.new_task('late')
        fixture.stop_pub.publish(FastStop(engage=True, reason='before_acceptance'))
        wait(lambda: fixture.status.state == 'CANCELED', 7, 'late goal cancellation')
        assert abs(fixture.output.linear.x) < 1e-9
        results.append('late_goal_acceptance_canceled')

        fixture.server.destroy()
        wait(lambda: not fixture.nav_probe.server_is_ready(), 5, 'Nav2 server disappearance')
        count = fixture.goal_count
        task = fixture.new_task('unavailable')
        wait(lambda: fixture.status.state == 'WAITING_USER', 8, 'unavailable Nav2 waiting')
        assert fixture.status.reason == 'nav2_unavailable'
        assert fixture.goal_count == count
        assert abs(fixture.output.linear.x) < 1e-9
        results.append('unavailable_nav2_has_truthful_reason_no_goal')
        assert fixture.command('cancel').accepted
        wait(lambda: fixture.status.state == 'CANCELED', 5, 'cancel unavailable task')
        print(json.dumps({'passed': results}, ensure_ascii=False, indent=2))
    except Exception:
        print('Last status:', fixture.status)
        print('Events:', [(e.kind, e.state, e.reason) for e in fixture.events])
        raise
    finally:
        # ros2 run is a launcher, so terminating its PID alone leaves the actual
        # ROS executable orphaned. Each launcher and its children share an
        # isolated process group, which we shut down together even on failure.
        for process in processes:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
            finally:
                # The launcher may exit before a child; reap any remaining
                # group members instead of relying only on launcher.wait().
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=5)
        for log in logs:
            log.close()
        executor.shutdown(timeout_sec=2)
        fixture.destroy_node()
        rclpy.shutdown()
        thread.join(timeout=2)


if __name__ == '__main__':
    main()
