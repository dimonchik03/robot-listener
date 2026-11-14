#!/usr/bin/env python3
"""System smoke test against the running simulated stack.

    make up && make smoke

One process, one ROS node, eleven checks in dependency order. Each prints a
PASS/FAIL line with the measured value; the markdown table at the end is what
docs/test-cases.md cites, and the exit code is non-zero when anything failed so
the same script can gate a merge later.

Thresholds are the ones the thesis documents claim (docs/thesis-topic-final.md,
docs/e2e-acceptance-test.md). Where a number here is looser than the thesis
target the check's note says so.

Deliberately plain rclpy + spin_once, no launch_testing: it must run against an
already-running `make up` from a fresh `docker compose exec`, and it must be
readable by someone who has never seen launch_testing.
"""

import math
import struct
import sys
import time
import uuid

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy,
                       qos_profile_sensor_data)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan

from robot_msgs.msg import DoaFrame, Transcript, TaskStatus, FastStop
from std_msgs.msg import String
from robot_msgs.srv import (ForgetLocation, GetLocation, ListLocations, MockSay,
                            PlacePerson, QueryObjects, RememberLocation, TaskControl)

# Substrings, not exact names: the ros2 daemon may or may not be involved and
# namespacing must not matter here.
REQUIRED_NODES = (
    'ros_gz_bridge', 'robot_state_publisher', 'x3_scan_noise', 'gt_pose', 'scan_static',
    'person_spawner', 'slam_toolbox', 'location_memory', 'mock_doa',
    'controller_server', 'planner_server', 'bt_navigator',
    'approach_manager', 'motion_gate', 'robot_feedback',
    'depth_noise', 'furniture_bridge', 'object_perception',
)

DRIVE_SPEED = 0.15          # m/s, well under desired_linear_vel 0.25 in nav2.yaml
DRIVE_SIM_S = 3.0           # sim seconds, so a slow real-time factor is not a fail
MIN_DRIVE_M = 0.30          # 0.45 nominal, minus ramp-up
MAX_STOP_DRIFT_M = 0.03     # after zero cmd_vel, over 1 sim second
PERSON_RANGE_M = 1.0        # inside the claimed 3 m grounding zone
# Where the person model waits when no check needs it (as `make person-clear`).
# The smoke test must not leave it in the world: a static person 1.6 m ahead of
# the S11 start stood in the kitchen door through the whole T3 series 2026-11-15.
PERSON_PARK = (50.0, 50.0)
LEG_WINDOW_DEG = 15.0
LEG_MIN_BEAMS = 6           # ~16 expected: two 0.06 m legs at 0.9 m, 0.9 deg/beam
DOA_MIN_FRAMES = 8          # 15 Hz * 1.2 s = 18, minus 10 % dropout
DOA_MAX_ERR_DEG = 20.0      # 5 deg mount bias + 10 deg sigma + 5 % outliers
NAV_STEP_M = 1.0
NAV_XY_TOL_M = 0.35         # xy_goal_tolerance 0.12 + margin; thesis: 0.25 at hardware
NAV_TIMEOUT_S = 150.0

PLACE = 'Роботе, привіт!'


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def circ_mean(angles, weights):
    s = sum(w * math.sin(a) for a, w in zip(angles, weights))
    c = sum(w * math.cos(a) for a, w in zip(angles, weights))
    return math.atan2(s, c)


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class Smoke(Node):
    def __init__(self):
        super().__init__('sim_smoke', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.clock = None
        self.scan = None
        self.scan_count = 0
        self.map = None
        self.gt = None
        self.doa = []
        self.truth = []
        self.transcript = None

        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), latched)
        self.create_subscription(PoseStamped, '/gt/robot_pose', lambda m: setattr(self, 'gt', m), 1)
        self.create_subscription(DoaFrame, '/audio/doa_raw', self.doa.append, 100)
        self.create_subscription(DoaFrame, '/mock/doa_truth', self.truth.append, 100)
        self.create_subscription(Transcript, '/speech/transcript',
                                 lambda m: setattr(self, 'transcript', m), 10)
        self.rgb_count = 0
        self.depth = None
        self.depth_count = 0
        self.table = None
        self.create_subscription(Image, '/camera/image', self._on_rgb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth', self._on_depth, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/gt/table_1_pose',
                                 lambda m: setattr(self, 'table', m), 1)
        self.objects = self.create_client(QueryObjects, '/objects/query')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_manual', 1)
        self.heartbeat = self.create_publisher(String, '/motion/heartbeat', 10)
        self.stop_pub = self.create_publisher(FastStop, '/fast_stop', 10)
        self.control = self.create_client(TaskControl, '/task/control')
        self.task = None
        self.create_subscription(TaskStatus, '/task/status',
                                 lambda m: setattr(self, 'task', m), latched)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.place = self.create_client(PlacePerson, '/mock/place_person')
        self.say = self.create_client(MockSay, '/mock/say')
        self.remember = self.create_client(RememberLocation, '/locations/remember')
        self.get_loc = self.create_client(GetLocation, '/locations/get')
        self.list_loc = self.create_client(ListLocations, '/locations/list')
        self.forget = self.create_client(ForgetLocation, '/locations/forget')

        self.results = []

    def _on_clock(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_rgb(self, msg):
        self.rgb_count += 1

    def _on_depth(self, msg):
        self.depth = msg
        self.depth_count += 1

    def _on_scan(self, msg):
        self.scan = msg
        self.scan_count += 1

    # -- plumbing ------------------------------------------------------------

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if pred():
                return True
        return pred()

    def spin_sim(self, sim_seconds, max_wall=30.0, each=None):
        """Spin until the sim clock advanced by sim_seconds."""
        t0 = self.clock
        end = time.monotonic() + max_wall
        while time.monotonic() < end and (self.clock is None or self.clock - t0 < sim_seconds):
            if each:
                each()
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, req, timeout=30.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('service unavailable: %s' % client.srv_name)
        fut = client.call_async(req)
        if not self.wait_until(fut.done, timeout):
            raise RuntimeError('service timeout: %s' % client.srv_name)
        return fut.result()

    def gt_xy_yaw(self):
        if self.gt is None:
            raise RuntimeError('no ground truth on /gt/robot_pose')
        p = self.gt.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def map_xy_yaw(self):
        tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        t = tf.transform.translation
        return (t.x, t.y, yaw_of(tf.transform.rotation))

    def record(self, cid, name, ok, value, note=''):
        self.results.append((cid, name, ok, value, note))
        print('%-4s %s  %-38s %s%s' % (cid, 'PASS' if ok else 'FAIL', name, value,
                                       ('  (%s)' % note) if note else ''), flush=True)

    def run(self, cid, name, fn, note=''):
        try:
            ok, value = fn()
        except Exception as e:  # noqa: BLE001 - a failing check must not stop the rest
            ok, value = False, '%s: %s' % (type(e).__name__, e)
        self.record(cid, name, ok, value, note)
        return ok

    # -- checks --------------------------------------------------------------

    def check_graph(self):
        def missing():
            names = ' '.join(self.get_node_names())
            return [n for n in REQUIRED_NODES if n not in names]
        self.wait_until(lambda: not missing(), 40.0)
        m = missing()
        return not m, ('all %d nodes' % len(REQUIRED_NODES)) if not m else 'missing ' + ', '.join(m)

    def check_clock(self):
        self.wait_until(lambda: self.clock is not None, 20.0)
        t0, w0 = self.clock, time.monotonic()
        self.spin_for(2.0)
        rtf = (self.clock - t0) / (time.monotonic() - w0)
        return self.clock > t0, 'sim clock advancing, real-time factor %.2f' % rtf

    def check_scan(self):
        self.wait_until(lambda: self.scan is not None, 20.0)
        n0, t0 = self.scan_count, self.clock
        self.spin_sim(3.0)
        hz = (self.scan_count - n0) / max(1e-6, self.clock - t0)
        s = self.scan
        inf = sum(1 for r in s.ranges if math.isinf(r))
        inband = sum(1 for r in s.ranges if s.range_min <= r <= s.range_max)
        frac = inband / max(1, len(s.ranges))
        ok = hz >= 5.0 and inf == 0 and frac > 0.5 and len(s.ranges) == 400
        return ok, '%.1f Hz sim, %d beams, %d inf, %.0f%% in-band' % (hz, len(s.ranges), inf, 100 * frac)

    def check_camera(self):
        self.wait_until(lambda: self.depth is not None and self.table is not None, 30.0)
        n_rgb, n_depth, t0 = self.rgb_count, self.depth_count, self.clock
        self.spin_sim(2.0)
        dt = max(1e-6, self.clock - t0)
        hz_rgb, hz_depth = (self.rgb_count - n_rgb) / dt, (self.depth_count - n_depth) / dt
        d = self.depth
        if d.encoding == '16UC1':
            values = struct.unpack('<%dH' % (len(d.data) // 2), bytes(d.data))
            valid = sum(1 for v in values if v > 0) / max(1, len(values))
        else:
            values = struct.unpack('<%df' % (len(d.data) // 4), bytes(d.data))
            valid = sum(1 for v in values if math.isfinite(v)) / max(1, len(values))
        ok = hz_rgb >= 2.5 and hz_depth >= 2.5 and valid > 0.5     # camera runs at 3 Hz
        return ok, ('rgb %.1f Hz, depth %.1f Hz %s (sim), %.0f%% valid depth, '
                    'table_1 at (%.2f, %.2f)' % (hz_rgb, hz_depth, d.encoding, 100 * valid,
                                                 self.table.pose.position.x,
                                                 self.table.pose.position.y))

    def check_objects(self):
        if not self.objects.wait_for_service(timeout_sec=20.0):
            return False, '/objects/query unavailable'
        found = {}
        for category in ('table', 'chair', 'sofa', 'armchair'):
            future = self.objects.call_async(QueryObjects.Request(category=category,
                                                                  mode='oracle'))
            self.wait_until(future.done, 10.0)
            r = future.result()
            if r is None or not r.ok:
                return False, 'oracle query failed for %s: %s' % (
                    category, r.detail if r else 'no reply')
            found[category] = len(r.objects)
        ok = found == {'table': 1, 'chair': 2, 'sofa': 1, 'armchair': 1}
        return ok, 'oracle sees ' + ', '.join('%s %d' % kv for kv in found.items())

    def check_map(self):
        self.wait_until(lambda: self.map is not None, 30.0)
        m = self.map
        occ = sum(1 for c in m.data if c >= 65)
        free = sum(1 for c in m.data if c == 0)
        ok = occ > 0 and free > 0
        return ok, '%dx%d @ %.2f m, %d occupied, %d free cells' % (
            m.info.width, m.info.height, m.info.resolution, occ, free)

    def check_tf(self):
        def have():
            try:
                self.map_xy_yaw()
                return True
            except tf2_ros.TransformException:
                return False
        self.wait_until(have, 20.0)
        x, y, yaw = self.map_xy_yaw()
        return True, 'map->base_link = (%.2f, %.2f, %.0f deg)' % (x, y, math.degrees(yaw))

    def check_drive(self):
        token = str(uuid.uuid4())
        arm = self.call(self.control, TaskControl.Request(command='manual', request_id=token))
        if not arm.accepted:
            return False, arm.detail
        self.wait_until(lambda: self.gt is not None, 10.0)
        p0 = self.gt_xy_yaw()
        tw = Twist()
        tw.linear.x = DRIVE_SPEED
        self.spin_sim(DRIVE_SIM_S, each=lambda: (
            self.heartbeat.publish(String(data=token)), self.cmd_pub.publish(tw)))
        stop = Twist()
        for _ in range(5):
            self.cmd_pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.02)
        self.stop_pub.publish(FastStop(engage=True, reason="smoke_manual_done"))
        p1 = self.gt_xy_yaw()
        self.spin_sim(1.0, each=lambda: self.cmd_pub.publish(stop))
        p2 = self.gt_xy_yaw()
        self.spin_sim(1.0, each=lambda: self.cmd_pub.publish(stop))
        p3 = self.gt_xy_yaw()
        moved, drift = dist(p0, p1), dist(p2, p3)
        ok = moved >= MIN_DRIVE_M and drift <= MAX_STOP_DRIFT_M
        return ok, 'moved %.2f m in %.0f sim s at %.2f m/s, drift after stop %.3f m' % (
            moved, DRIVE_SIM_S, DRIVE_SPEED, drift)

    def check_person(self):
        x, y, yaw = self.gt_xy_yaw()
        req = PlacePerson.Request()
        req.name = 'person'
        req.x = x + PERSON_RANGE_M * math.cos(yaw)
        req.y = y + PERSON_RANGE_M * math.sin(yaw)
        req.yaw = wrap(yaw + math.pi)
        resp = self.call(self.place, req, timeout=60.0)
        c = resp.confirmed.position
        err = dist((req.x, req.y), (c.x, c.y))
        ok = resp.ok and err <= 0.05
        return ok, 'person at %.2f m ahead, confirmed within %.3f m%s' % (
            PERSON_RANGE_M, err, '' if resp.ok else ' [%s]' % resp.detail)

    def check_legs(self):
        n0 = self.scan_count
        self.wait_until(lambda: self.scan_count >= n0 + 3, 20.0)
        s = self.scan
        hits = []
        for i, r in enumerate(s.ranges):
            a = wrap(s.angle_min + i * s.angle_increment)
            if abs(a) <= math.radians(LEG_WINDOW_DEG) and 0.6 <= r <= 1.15:
                hits.append(r)
        ok = len(hits) >= LEG_MIN_BEAMS
        return ok, '%d leg beams within +/-%.0f deg, nearest %.2f m' % (
            len(hits), LEG_WINDOW_DEG, min(hits) if hits else float('nan'))

    def check_doa(self):
        self.doa.clear()
        self.truth.clear()
        self.transcript = None
        req = MockSay.Request()
        req.text = PLACE
        req.duration = 1.2
        resp = self.call(self.say, req)
        if not resp.ok:
            return False, '/mock/say refused (window already open?)'
        self.wait_until(lambda: self.transcript is not None, 30.0)
        frames = [f for f in self.doa if f.speech_energy > 0.0]
        truth = [f for f in self.truth if f.speech_energy > 0.0]
        if not frames or not truth:
            return False, 'no speech frames: %d measured, %d truth' % (len(frames), len(truth))
        est = circ_mean([f.azimuth_rad for f in frames], [f.speech_energy for f in frames])
        ref = circ_mean([f.azimuth_rad for f in truth], [f.speech_energy for f in truth])
        err = math.degrees(abs(wrap(est - ref)))
        tr = self.transcript
        if tr is None:
            return False, 'no /speech/transcript within 30 s'
        length = (tr.t_end.sec + tr.t_end.nanosec * 1e-9) - (tr.t_start.sec + tr.t_start.nanosec * 1e-9)
        ok = (len(frames) >= DOA_MIN_FRAMES and err <= DOA_MAX_ERR_DEG
              and tr.text == PLACE and abs(length - 1.2) < 0.2 and abs(math.degrees(ref)) < 5.0)
        return ok, '%d DoA frames, bearing error %.1f deg (truth %.1f deg), transcript %r, %.2f s' % (
            len(frames), err, math.degrees(ref), tr.text, length)

    def check_memory(self):
        name = 'кухня'
        f = ForgetLocation.Request()
        f.name = name
        self.call(self.forget, f)

        r = RememberLocation.Request()
        r.name = name
        r.overwrite = False
        r.raw_utterance = "Запам'ятай: це кухня"
        first = self.call(self.remember, r)
        again = self.call(self.remember, r)

        def get(spoken):
            g = GetLocation.Request()
            g.name = spoken
            return self.call(self.get_loc, g)
        inflected = get('кухні')
        corrupted = get('кухна')
        untaught = get('гараж')
        listed = self.call(self.list_loc, ListLocations.Request())
        self.call(self.forget, f)

        ok = (first.result == RememberLocation.Response.OK
              and again.result == RememberLocation.Response.EXISTS
              and inflected.found and inflected.matched_name == name
              and corrupted.found and corrupted.matched_name == name
              and not untaught.found
              and name in listed.names)
        return ok, 'teach=%d re-teach=%d кухні->%s(%.0f) кухна->%s(%.0f) гараж->%s list=%s' % (
            first.result, again.result,
            inflected.matched_name or '-', inflected.match_score,
            corrupted.matched_name or '-', corrupted.match_score,
            'found' if untaught.found else 'refused', list(listed.names))

    def check_nav(self):
        # End-to-end task, including acoustic grounding, sole goal owner and stop verification.
        x, y, yaw = self.gt_xy_yaw()
        person = PlacePerson.Request()
        person.name = 'person'
        person.x, person.y = x + 1.6 * math.cos(yaw), y + 1.6 * math.sin(yaw)
        person.yaw = wrap(yaw + math.pi)
        self.call(self.place, person, timeout=60.0)
        self.spin_sim(2.0)
        old_id = self.task.task_id if self.task else ''
        req = MockSay.Request(text='Роботе, до мене!', duration=1.2)
        self.call(self.say, req)
        if not self.wait_until(lambda: self.task and self.task.task_id != old_id, 30):
            return False, 'task not created'
        task_id = self.task.task_id
        ended = self.wait_until(lambda: self.task.task_id == task_id and self.task.state in
                               ('ARRIVED', 'FAILED', 'CANCELED', 'FAULTED', 'WAITING_USER'),
                               NAV_TIMEOUT_S)
        if not ended:
            self.stop_pub.publish(FastStop(engage=True, reason='smoke_timeout'))
            self.park_person()
            return False, 'task deadline exceeded'
        parked = self.park_person()
        return (self.task.state == 'ARRIVED' and parked,
                'task=%s reason=%s elapsed=%.1f sim s%s' % (
                    self.task.state, self.task.reason, self.task.active_elapsed,
                    '' if parked else ' [person not parked]'))

    def park_person(self):
        park = PlacePerson.Request()
        park.name = 'person'
        park.x, park.y = PERSON_PARK
        park.yaw = 0.0
        resp = self.call(self.place, park, timeout=60.0)
        return bool(resp and resp.ok)

    # -- report --------------------------------------------------------------

    def report(self):
        failed = [r for r in self.results if not r[2]]
        print()
        print('| ID | Перевірка | Результат | Виміряно |')
        print('|---|---|---|---|')
        for cid, name, ok, value, note in self.results:
            print('| %s | %s | %s | %s |' % (cid, name, '✅ PASS' if ok else '❌ FAIL', value))
        print()
        print('%d/%d passed' % (len(self.results) - len(failed), len(self.results)))
        return 0 if not failed else 1


def main():
    rclpy.init()
    node = Smoke()
    try:
        print('sim smoke: discovering the graph...', flush=True)
        node.run('S01', 'ROS graph: all stack nodes present', node.check_graph)
        node.run('S02', 'sim clock on /clock', node.check_clock)
        node.run('S03', 'X3 scan model on /scan', node.check_scan, 'no inf, dropouts out-of-band')
        node.run('S04', 'SLAM map on /map', node.check_map)
        node.run('S05', 'TF map->base_link', node.check_tf)
        node.run('S06', 'manual gate drive and stop', node.check_drive)
        node.run('S07', 'place person (ground truth)', node.check_person)
        node.run('S08', 'leg returns in the lidar scan', node.check_legs, 'grounding input')
        node.run('S09', 'mock utterance: DoA + transcript', node.check_doa)
        node.run('S10', 'location memory (uk morphology)', node.check_memory)
        node.run('S11', 'Nav2 NavigateToPose', node.check_nav)
        node.run('S12', 'RGB-D camera and Fuel furniture', node.check_camera)
        node.run('S13', 'object memory query (oracle)', node.check_objects)
        return node.report()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
