#!/usr/bin/env python3
"""RGB-D object perception: YOLOX -> map-frame objects, for "знайди стіл".

Every processed frame runs the detector ONCE and turns each box into a position
in two ways (robot_vision.projection): from the depth image (rgbd) and from the
2-D scan along the box bearing (rgb_lidar). Each way feeds its own object
memory, so the A3 arms differ only in that step and see identical detections.
The third answer, oracle, is the simulator's ground truth (furniture.yaml +
/gt/<instance>_pose) and is used only for the upper-bound runs.

Interfaces
  /objects/query  (robot_msgs/QueryObjects)  category + mode -> instances
  /objects/reset  (std_srvs/Trigger)         forget everything (between trials)
  /objects/markers                           Foxglove view of both memories
  /objects/image                             detections drawn on the frame
  /ws/logs/vision/detections.jsonl           per-frame log with the ground
                                             truth next to each estimate, for
                                             the offline accuracy table (A3)

Ground truth is read for the log and the oracle only; it never feeds rgbd or
rgb_lidar.
"""

import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Point, Point32, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from robot_msgs.msg import ObjectInstance, TaskStatus
from robot_msgs.srv import QueryObjects
from robot_vision.classes import CATEGORIES, DETECTOR_LABELS, category_weights
from robot_vision.object_map import ObjectMap
from robot_vision.projection import (StaticGrid, convex_hull, rgb_lidar_estimate,
                                     rgbd_estimate, transform)
from robot_vision.yolox import Detector

MODES = ('rgbd', 'rgb_lidar', 'oracle')
ESTIMATING = ('rgbd', 'rgb_lidar')
IDLE_STATES = {'IDLE', 'ARRIVED', 'CANCELED', 'FAILED', ''}
SCAN_SYNC_S = 0.15
VIEW_MIN_M = 0.5
VIEW_MAX_M = 4.5
OCCLUSION_MARGIN_M = 0.30
MAP_REFRESH_S = 2.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def decode_depth(msg):
    """sensor_msgs/Image depth -> float32 metres, NaN where there is no measurement.

    16UC1 millimetres (RealSense driver, depth_noise_node) or 32FC1 metres.
    """
    if msg.encoding == '16UC1':
        mm = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)
        z = mm[:, :msg.width].astype(np.float32) / 1000.0
        z[z == 0.0] = np.nan
        return z
    return np.frombuffer(msg.data, np.float32).reshape(
        msg.height, msg.step // 4)[:, :msg.width]


def tf_matrix(tf):
    t, r = tf.transform.translation, tf.transform.rotation
    return transform((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))


class ObjectPerception(Node):
    def __init__(self):
        super().__init__('object_perception')
        p = self.declare_parameter
        self.object_mode = p('object_mode', 'rgbd').value
        model = p('model', 'yolox_s').value
        model_dir = p('model_dir', '/ws/models/detector').value
        input_size = int(p('input_size', 640).value)
        threads = int(p('threads', 2).value)
        self.detect_hz = float(p('detect_hz', 2.5).value)
        self.idle_hz = float(p('idle_hz', 0.2).value)
        score = float(p('score_threshold', 0.15).value)
        self.log_dir = Path(p('log_dir', '/ws/logs/vision').value)
        if self.object_mode not in MODES:
            raise ValueError('object_mode must be one of %s' % (MODES,))

        path = os.path.join(model_dir, '%s.onnx' % model)
        self.detector = None
        if os.path.isfile(path):
            self.detector = Detector(path, input_size, threads=threads,
                                     score_threshold=score, classes=DETECTOR_LABELS)
            self.get_logger().info('detector %s (%d px, %d threads)' % (model, input_size, threads))
        else:
            self.get_logger().error('detector weights missing (%s): run `make vision-assets`; '
                                    'only the oracle mode will answer' % path)

        self.lock = threading.Lock()
        self.maps = {mode: ObjectMap(mode) for mode in ESTIMATING}
        self.rgb = {}
        self.depth = {}
        self.info = None
        self.scans = []
        self.grid = None
        self.grid_msg = None
        self.grid_built = 0.0
        self.task_state = ''
        self.gt = {}
        self.offset = None
        self.frames = 0
        self.last_detect = 0.0
        self.layout = None
        try:
            from medbot_sim import furniture
            self.layout = furniture.load()
        except Exception as exc:  # noqa: BLE001 - simulator package is optional
            self.get_logger().info('no furniture ground truth (%s); oracle disabled' % exc)

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        sensors = MutuallyExclusiveCallbackGroup()
        work = MutuallyExclusiveCallbackGroup()
        services = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/camera/image', self.on_rgb,
                                 qos_profile_sensor_data, callback_group=sensors)
        self.create_subscription(Image, '/camera/depth', self.on_depth,
                                 qos_profile_sensor_data, callback_group=sensors)
        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 lambda m: setattr(self, 'info', m),
                                 qos_profile_sensor_data, callback_group=sensors)
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data, callback_group=sensors)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'grid_msg', m),
                                 latched, callback_group=sensors)
        self.create_subscription(TaskStatus, '/task/status',
                                 lambda m: setattr(self, 'task_state', m.state),
                                 latched, callback_group=sensors)
        self.create_subscription(TransformStamped, '/gt/map_offset',
                                 lambda m: setattr(self, 'offset', m), 5,
                                 callback_group=sensors)
        for name in (self.layout or {}).get('instances', {}):
            self.create_subscription(PoseStamped, '/gt/%s_pose' % name,
                                     lambda m, k=name: self.gt.__setitem__(k, m), 5,
                                     callback_group=sensors)
        self.markers = self.create_publisher(MarkerArray, '/objects/markers', 5)
        self.image_pub = self.create_publisher(Image, '/objects/image', 2)
        self.create_service(QueryObjects, '/objects/query', self.on_query,
                            callback_group=services)
        self.create_service(Trigger, '/objects/reset', self.on_reset, callback_group=services)
        self.create_timer(0.1, self.tick, callback_group=work)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.log = open(self.log_dir / 'detections.jsonl', 'a', encoding='utf-8')
        self.get_logger().info('object perception ready, default mode %s' % self.object_mode)

    # -- inputs -------------------------------------------------------------------

    def on_rgb(self, msg):
        self.rgb[stamp_s(msg.header.stamp)] = msg
        while len(self.rgb) > 4:
            self.rgb.pop(min(self.rgb))

    def on_depth(self, msg):
        self.depth[stamp_s(msg.header.stamp)] = msg
        while len(self.depth) > 4:
            self.depth.pop(min(self.depth))

    def on_scan(self, msg):
        self.scans.append(msg)
        del self.scans[:-12]

    def latest_pair(self):
        common = set(self.rgb) & set(self.depth)
        if not common:
            return None
        t = max(common)
        return t, self.rgb[t], self.depth[t]

    # -- main loop ----------------------------------------------------------------

    def tick(self):
        if self.detector is None or self.info is None:
            return
        hz = self.idle_hz if self.task_state in IDLE_STATES else self.detect_hz
        if hz <= 0.0 or time.monotonic() - self.last_detect < 1.0 / hz:
            return
        pair = self.latest_pair()
        if pair is None:
            return
        stamp, rgb_msg, depth_msg = pair
        try:
            cam_tf = self.tf_buffer.lookup_transform(
                'map', depth_msg.header.frame_id or 'camera_optical_frame',
                depth_msg.header.stamp, timeout=Duration(seconds=0.1))
        except tf2_ros.TransformException:
            return
        self.last_detect = time.monotonic()
        for d in (self.rgb, self.depth):
            d.pop(stamp, None)
        self.process(stamp, rgb_msg, depth_msg, tf_matrix(cam_tf))

    def static_grid(self):
        msg = self.grid_msg
        if msg is None:
            return None
        if self.grid is None or time.monotonic() - self.grid_built > MAP_REFRESH_S:
            self.grid = StaticGrid.from_msg(msg)
            self.grid_built = time.monotonic()
        return self.grid

    def scan_points(self, stamp):
        """Scan nearest the frame, as map-frame points, or None."""
        if not self.scans:
            return None, None
        scan = min(self.scans, key=lambda s: abs(stamp_s(s.header.stamp) - stamp))
        if abs(stamp_s(scan.header.stamp) - stamp) > SCAN_SYNC_S:
            return None, None
        try:
            tf = self.tf_buffer.lookup_transform('map', scan.header.frame_id,
                                                 scan.header.stamp,
                                                 timeout=Duration(seconds=0.05))
        except tf2_ros.TransformException:
            return None, None
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        local = np.stack((r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]),
                          np.zeros(ok.sum()), np.ones(ok.sum())), 1)
        T = tf_matrix(tf)
        return (local @ T.T)[:, :2], T[:2, 3]

    def process(self, stamp, rgb_msg, depth_msg, T_map_cam):
        img = np.frombuffer(rgb_msg.data, np.uint8).reshape(
            rgb_msg.height, rgb_msg.step)[:, :rgb_msg.width * 3].reshape(
            rgb_msg.height, rgb_msg.width, 3)
        bgr = img[:, :, ::-1] if rgb_msg.encoding == 'rgb8' else img
        depth = decode_depth(depth_msg)
        K = np.asarray(self.info.k, dtype=float).reshape(3, 3)
        t0 = time.monotonic()
        boxes = self.detector.detect(np.ascontiguousarray(bgr))
        latency = time.monotonic() - t0
        grid = self.static_grid()
        scan_xy, lidar_xy = self.scan_points(stamp)
        per_mode = {mode: [] for mode in ESTIMATING}
        records = []
        for label, score, box in boxes:
            rec = {'label': label, 'score': round(score, 3),
                   'box': [round(v, 1) for v in box]}
            est_d, why_d = rgbd_estimate(depth, box, K, T_map_cam, grid)
            est_l, why_l = (rgb_lidar_estimate(scan_xy, box, K, T_map_cam, grid)
                            if scan_xy is not None else (None, 'no_scan'))
            truth = self.truth_for_box(label, box, K, T_map_cam) if self.layout else None
            if truth is not None:
                cats = {c for c, _w in category_weights(label, None)}
                rec['truth'] = {'instance': truth[0], 'category': truth[3],
                                'label_fits': truth[3] in cats}
            for mode, est, why in (('rgbd', est_d, why_d), ('rgb_lidar', est_l, why_l)):
                if est is not None:
                    per_mode[mode].append((label, score, est))
                rec[mode] = self.describe(est, why)
                self.score_estimate(rec[mode], truth)
            records.append(rec)
        with self.lock:
            for mode in ESTIMATING:
                visible = self.visibility(mode, depth, K, T_map_cam, scan_xy)
                self.maps[mode].update(per_mode[mode], stamp, visible)
        self.frames += 1
        cam = T_map_cam[:3, 3]
        self.write_log({'t': round(stamp, 3), 'frame': self.frames,
                        'latency_s': round(latency, 3), 'task_state': self.task_state,
                        'camera': [round(float(v), 3) for v in cam],
                        'camera_yaw': round(math.atan2(T_map_cam[1, 2], T_map_cam[0, 2]), 3),
                        'detections': records})
        self.publish_markers()
        if self.image_pub.get_subscription_count():
            self.publish_image(bgr, boxes, rgb_msg.header)

    @staticmethod
    def describe(est, why):
        if est is None:
            return {'ok': False, 'reason': why}
        out = {'ok': True, 'centre': [round(v, 3) for v in est['centre']], 'n': est['n'],
               'hull': [[round(float(x), 3), round(float(y), 3)] for x, y in est['hull']]}
        if est.get('extent') is not None:
            out['extent'] = [round(v, 3) for v in est['extent']]
            out['height'] = round(est['height'], 3)
        return out

    def visibility(self, mode, depth, K, T_map_cam, scan_xy):
        """visible(track) for negative evidence, from this frame's own sensor."""
        T_cam_map = np.linalg.inv(T_map_cam)
        h, w = depth.shape
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        cam_xy = T_map_cam[:2, 3]

        def visible(track):
            x, y = track.centre
            if not (math.isfinite(x) and math.isfinite(y)):
                return False
            zmid = track.height / 2.0 if math.isfinite(track.height) else 0.4
            pc = T_cam_map @ np.array((x, y, zmid, 1.0))
            z = pc[2]
            if not VIEW_MIN_M <= z <= VIEW_MAX_M:
                return False
            u, v = fx * pc[0] / z + cx, fy * pc[1] / z + cy
            if not (0.1 * w <= u <= 0.9 * w and 0.1 * h <= v <= 0.9 * h):
                return False
            if mode == 'rgbd':
                patch = depth[max(0, int(v) - 3):int(v) + 4, max(0, int(u) - 3):int(u) + 4]
                patch = patch[np.isfinite(patch)]
                # Something nearer in front of it: occluded, no verdict. A
                # moved-away object leaves the wall or floor behind visible.
                return patch.size > 0 and float(np.median(patch)) >= z - OCCLUSION_MARGIN_M
            if scan_xy is None or len(scan_xy) == 0:
                return False
            rel = scan_xy - cam_xy
            rng = math.hypot(x - cam_xy[0], y - cam_xy[1])
            az = math.atan2(y - cam_xy[1], x - cam_xy[0])
            diff = np.abs(np.arctan2(np.sin(np.arctan2(rel[:, 1], rel[:, 0]) - az),
                                     np.cos(np.arctan2(rel[:, 1], rel[:, 0]) - az)))
            near = np.hypot(rel[:, 0], rel[:, 1])[diff < math.radians(2.0)]
            return near.size > 0 and float(near.min()) >= rng - OCCLUSION_MARGIN_M
        return visible

    # -- ground truth (log and oracle only) --------------------------------------

    def gt_to_map(self, x, y, yaw=0.0):
        t = self.offset.transform
        a = yaw_of(t.rotation)
        c, s = math.cos(a), math.sin(a)
        return (c * x - s * y + t.translation.x, s * x + c * y + t.translation.y, yaw + a)

    def gt_instances(self, category=None):
        """[(name, category, corners_map, centre_map)] of the furniture now."""
        if self.layout is None or self.offset is None:
            return []
        from medbot_sim import furniture
        out = []
        for name, msg in list(self.gt.items()):
            cat = furniture.instance_category(self.layout, name)
            if category is not None and cat != category:
                continue
            p = msg.pose
            pose = self.gt_to_map(p.position.x, p.position.y, yaw_of(p.orientation))
            fp = furniture.instance_footprint(self.layout, name)
            out.append((name, cat, furniture.corners(fp, pose), furniture.centre(fp, pose), fp,
                        pose))
        return out

    def truth_for_box(self, label, box, K, T_map_cam):
        """Ground-truth instance a detection box shows, independent of any estimate.

        The instance whose footprint centre, at half its height, projects inside
        the box; the nearest one if several do. Returns (name, fp, pose_map, cat)
        or None. Used for the log only.
        """
        from medbot_sim import furniture
        T_cam_map = np.linalg.inv(T_map_cam)
        x1, y1, x2, y2 = box
        mx, my = 0.1 * (x2 - x1), 0.1 * (y2 - y1)
        best = None
        for name, cat, _corners, centre, fp, pose in self.gt_instances():
            h = self.layout['types'][self.layout['instances'][name]['type']]['height']
            pc = T_cam_map @ np.array((centre[0], centre[1], h / 2.0, 1.0))
            if pc[2] <= 0.1:
                continue
            u = K[0, 0] * pc[0] / pc[2] + K[0, 2]
            v = K[1, 1] * pc[1] / pc[2] + K[1, 2]
            if x1 - mx <= u <= x2 + mx and y1 - my <= v <= y2 + my:
                if best is None or pc[2] < best[0]:
                    best = (pc[2], name, fp, pose, cat, centre)
        return None if best is None else best[1:]

    def score_estimate(self, out, truth):
        """Add the error of one estimate against the box's true instance."""
        if truth is None or not out.get('ok'):
            return
        from medbot_sim import furniture
        _name, fp, pose, _cat, centre = truth
        cx, cy = out['centre']
        out['edge_m'] = round(furniture.signed_distance(cx, cy, fp, pose), 3)
        out['centre_error_m'] = round(math.hypot(cx - centre[0], cy - centre[1]), 3)

    # -- services -------------------------------------------------------------------

    def on_query(self, request, response):
        mode = request.mode or self.object_mode
        category = request.category
        if category not in CATEGORIES:
            response.ok, response.detail = False, 'unknown_category'
            return response
        if mode == 'oracle':
            for name, cat, corners, centre, _fp, _pose in self.gt_instances(category):
                inst = ObjectInstance(id=name, category=cat, source='oracle', score=1.0)
                inst.centroid = Point(x=float(centre[0]), y=float(centre[1]))
                inst.footprint = [Point32(x=float(x), y=float(y)) for x, y in corners]
                response.objects.append(inst)
            response.ok = self.offset is not None
            response.detail = 'oracle' if response.ok else 'no_ground_truth'
            return response
        if mode not in self.maps:
            response.ok, response.detail = False, 'unknown_mode'
            return response
        with self.lock:
            found = self.maps[mode].query(category)
            for evidence, track in found:
                inst = ObjectInstance(id=track.id, category=category, source=mode,
                                      score=float(evidence),
                                      observations=int(track.observations),
                                      last_seen=float(track.last_seen))
                c = track.centre
                inst.centroid = Point(x=float(c[0]), y=float(c[1]))
                inst.footprint = [Point32(x=float(x), y=float(y)) for x, y in track.hull]
                h = track.height
                inst.height = float(h) if math.isfinite(h) else 0.0
                response.objects.append(inst)
        response.ok, response.detail = True, '%d found' % len(response.objects)
        return response

    def on_reset(self, request, response):
        with self.lock:
            for m in self.maps.values():
                m.reset()
        self.write_log({'reset': True, 't': self.get_clock().now().nanoseconds / 1e9})
        response.success, response.message = True, 'object memory cleared'
        self.publish_markers()
        return response

    # -- output ---------------------------------------------------------------------

    def write_log(self, record):
        self.log.write(json.dumps(record, ensure_ascii=False) + '\n')
        self.log.flush()

    def publish_markers(self):
        out = MarkerArray()
        out.markers.append(Marker(action=Marker.DELETEALL))
        colours = {'rgbd': (0.1, 0.7, 0.2), 'rgb_lidar': (0.9, 0.5, 0.1)}
        k = 0
        with self.lock:
            for mode, omap in self.maps.items():
                for track in omap.tracks:
                    hull = track.hull
                    if len(hull) == 0:
                        continue
                    ev = track.evidence()
                    best = max(ev.items(), key=lambda kv: kv[1]) if ev else ('?', 0.0)
                    line = Marker(type=Marker.LINE_STRIP, ns=mode, id=k)
                    line.header.frame_id = 'map'
                    line.scale.x = 0.03
                    line.color.r, line.color.g, line.color.b = colours[mode]
                    line.color.a = 1.0
                    line.points = [Point(x=float(x), y=float(y), z=0.02)
                                   for x, y in list(hull) + [hull[0]]]
                    out.markers.append(line)
                    text = Marker(type=Marker.TEXT_VIEW_FACING, ns=mode + '_label', id=k)
                    text.header.frame_id = 'map'
                    c = track.centre
                    text.pose.position = Point(x=float(c[0]), y=float(c[1]),
                                               z=1.1 if mode == 'rgbd' else 1.3)
                    text.scale.z = 0.15
                    text.color.r, text.color.g, text.color.b = colours[mode]
                    text.color.a = 1.0
                    text.text = '%s %s %.1f (%d)' % (mode, best[0], best[1], track.observations)
                    out.markers.append(text)
                    k += 1
        self.markers.publish(out)

    def publish_image(self, bgr, boxes, header):
        import cv2
        vis = bgr.copy()
        for label, score, (x1, y1, x2, y2) in boxes:
            cv2.rectangle(vis, (int(x1), int(y1)), (int(x2), int(y2)), (0, 0, 255), 2)
            cv2.putText(vis, '%s %.2f' % (label, score), (int(x1), max(12, int(y1) - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        msg = Image(header=header, height=vis.shape[0], width=vis.shape[1],
                    encoding='bgr8', is_bigendian=0, step=vis.shape[1] * 3,
                    data=vis.tobytes())
        self.image_pub.publish(msg)


def main():
    rclpy.init()
    node = ObjectPerception()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
