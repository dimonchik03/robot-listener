#!/usr/bin/env python3
"""Collapse a 15-degree-class bearing onto a lidar cluster.

The bearing alone puts the speaker anywhere along a metre-wide arc at 4 m. This
node intersects a wedge around that bearing with leg-sized lidar clusters that
are absent from the static map, which reduces the error to the lidar's own
~10 cm whenever a cluster is found - and reports an explicit reason when one is
not, so the recovery ladder can act on it rather than failing silently.

Scans are taken RETROSPECTIVELY from a ring buffer around the utterance
midpoint. The robot was already standing still while the person spoke, so those
scans already exist: nothing waits, and the 3-5 scan association that follows is
free. That retrospective association is the method the thesis claims, so it is
factored out (robot_approach.grounding) and instrumented rather than buried in
a callback.

Parameter `grounding_mode` selects the estimator per request, so an evaluation
run can switch rungs of the comparison ladder without a restart
(docs/baseline-comparison-plan.md, A2):
  full     the thesis method (default)
  naive    nearest lidar return on the ray in one scan (baseline B0)
  bearing  assumed range along the bearing, no lidar (A2.0)
  oracle   ground-truth person from Gazebo; evaluation upper bound only - the
           one mode that feeds simulator truth into the control loop, by design
"""

import math
import sys
from collections import deque

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

from robot_approach.goals import Grid, raycast_free_distance
from robot_approach.grounding import (GROUNDING_MODES, ground_bearing, ground_full,
                                      ground_naive, ground_oracle)
from robot_msgs.msg import GroundingCandidate, GroundingStatus, DoaUtterance, TaskGoal

SCAN_RING_S = 10.0
SCAN_WINDOW_HALF_S = 0.35
N_SCANS_MIN = 3
N_SCANS_MAX = 5
GT_STALE_S = 1.0

LATCHED = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

STATUS_CODES = {
    'ok': GroundingStatus.OK,
    'no_cluster': GroundingStatus.NO_CLUSTER,
    'ambiguous': GroundingStatus.AMBIGUOUS,
    'ray_blocked': GroundingStatus.RAY_BLOCKED,
    'goal_blocked': GroundingStatus.GOAL_BLOCKED,
}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class AcousticGrounder(Node):
    def __init__(self):
        super().__init__('acoustic_grounder')
        self.scans = deque()
        self.map = None
        self.costmap = None
        self.gt_person = None
        self.gt_offset = None
        self.declare_parameter('grounding_mode', 'full')

        self.person_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/come_here/person_estimate', LATCHED)
        self.goal_pub = self.create_publisher(PoseStamped, '/come_here/goal', LATCHED)
        self.task_goal_pub = self.create_publisher(TaskGoal, '/come_here/task_goal', 5)
        self.status_pub = self.create_publisher(GroundingStatus, '/come_here/status', 5)
        self.marker_pub = self.create_publisher(MarkerArray, '/come_here/debug_markers', LATCHED)

        self.create_subscription(LaserScan, '/scan', self.on_scan, 20)
        self.create_subscription(DoaUtterance, '/speech/doa_utterance', self.on_utterance, 5)
        # slam_toolbox latches /map; a volatile subscription silently gets nothing.
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 self.on_costmap, LATCHED)
        # Ground truth is consumed ONLY by grounding_mode=oracle.
        self.create_subscription(PoseStamped, '/gt/person_pose',
                                 lambda m: setattr(self, 'gt_person', m), 1)
        self.create_subscription(TransformStamped, '/gt/map_offset',
                                 lambda m: setattr(self, 'gt_offset', m), 1)

        self.tf_buffer = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.get_logger().info('acoustic grounder ready')

    # -- inputs ---------------------------------------------------------------

    def on_scan(self, msg):
        t = stamp_s(msg.header.stamp)
        if self.scans and t < self.scans[-1][0]:
            self.scans.clear()
        self.scans.append((t, msg))
        now = self.get_clock().now().nanoseconds / 1e9
        while self.scans and self.scans[0][0] < now - SCAN_RING_S:
            self.scans.popleft()

    def on_map(self, msg):
        self.map = Grid(msg.data, msg.info.width, msg.info.height, msg.info.resolution,
                        msg.info.origin.position.x, msg.info.origin.position.y)

    def on_costmap(self, msg):
        self.costmap = Grid(msg.data, msg.info.width, msg.info.height, msg.info.resolution,
                            msg.info.origin.position.x, msg.info.origin.position.y)

    # -- helpers --------------------------------------------------------------

    def select_scans(self, t_mid):
        """3-5 scans nearest the utterance midpoint, taken from the buffer."""
        window = [(abs(t - t_mid), t, m) for t, m in self.scans
                  if abs(t - t_mid) <= SCAN_WINDOW_HALF_S]
        window.sort(key=lambda item: (item[0], item[1]))
        picked = [m for _d, _t, m in window[:N_SCANS_MAX]]
        substituted = False
        if len(picked) < N_SCANS_MIN:
            # Legal only because the stationary gate held; it exists so the node
            # can never stall waiting for a scan that already went past.
            picked = [m for _t, m in list(self.scans)[-N_SCANS_MAX:]]
            substituted = True
        return picked, substituted

    def gt_person_in_map(self):
        """Ground-truth person in the SLAM map frame, or None when stale.

        /gt/map_offset maps gt_world points into `map` (see gt_pose_node):
        p_map = R(yaw) * p_gt + t.
        """
        if self.gt_person is None or self.gt_offset is None:
            return None
        now = self.get_clock().now().nanoseconds / 1e9
        if (abs(now - stamp_s(self.gt_person.header.stamp)) > GT_STALE_S
                or abs(now - stamp_s(self.gt_offset.header.stamp)) > GT_STALE_S):
            return None
        tr = self.gt_offset.transform
        a = yaw_of(tr.rotation)
        px, py = self.gt_person.pose.position.x, self.gt_person.pose.position.y
        return (math.cos(a) * px - math.sin(a) * py + tr.translation.x,
                math.sin(a) * px + math.cos(a) * py + tr.translation.y)

    def publish_status(self, status, detail, theta_map=0.0, scored=(), chosen=-1,
                       origin=None):
        st = GroundingStatus()
        st.task_id, st.attempt_id = self.current_request
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = 'map'
        st.status = status
        st.detail = detail
        st.theta_map_rad = float(theta_map)
        st.chosen_index = int(chosen)
        if origin is not None:
            st.ray_free_m = float(
                raycast_free_distance(self.map, origin[0], origin[1], theta_map))
        for c in scored:
            gc = GroundingCandidate()
            gc.centroid.x, gc.centroid.y = float(c['centroid'][0]), float(c['centroid'][1])
            gc.bearing_rad = float(c['bearing'])
            gc.range_m = float(c['range'])
            gc.width_m = float(c['width'])
            gc.delta_rad = float(c.get('delta', 0.0))
            gc.n_points = min(255, int(c.get('n_points', 0)))
            gc.k_scans = min(255, int(c.get('k_scans', 0)))
            gc.paired = bool(c.get('paired', False))
            gc.map_overlap = bool(c.get('map_overlap', False))
            gc.legness = float(c.get('legness', 0.0))
            gc.score = float(c.get('score', 0.0))
            st.candidates.append(gc)
        if scored:
            st.s_max = float(scored[0]['score'])
            st.s_second = float(scored[1]['score']) if len(scored) > 1 else 0.0
        self.status_pub.publish(st)
        return st

    # -- main -----------------------------------------------------------------

    def on_utterance(self, msg):
        if not msg.task_id:
            return
        self.current_request = (msg.task_id, msg.attempt_id)
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        t_mid = stamp.nanoseconds / 1e9

        # The ray starts at the MIC, not at base_link. The mic sits 0.14 m
        # behind the lidar, so re-rooting a mic-measured bearing at the lidar
        # origin injects a systematic atan(0.14/r): 4.0 deg at 2 m, a quarter of
        # the whole error budget, for free and in the wrong direction.
        try:
            tf_mic = self.tf_buffer.lookup_transform('map', 'mic_array_frame', stamp)
            tf_base = self.tf_buffer.lookup_transform('map', 'base_link', stamp)
            tf_lidar = self.tf_buffer.lookup_transform('map', 'lidar_link', stamp)
        except tf2_ros.TransformException:
            try:
                tf_mic = self.tf_buffer.lookup_transform('map', 'mic_array_frame', rclpy.time.Time())
                tf_base = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
                tf_lidar = self.tf_buffer.lookup_transform('map', 'lidar_link', rclpy.time.Time())
            except tf2_ros.TransformException as exc:
                self.publish_status(GroundingStatus.LOW_DOA_QUALITY,
                                    'tf_unavailable: %s' % exc)
                return

        origin = (tf_mic.transform.translation.x, tf_mic.transform.translation.y)
        theta_map = yaw_of(tf_base.transform.rotation) + msg.azimuth_base_rad
        robot_xy = (tf_base.transform.translation.x, tf_base.transform.translation.y)
        lidar_pose = (tf_lidar.transform.translation.x, tf_lidar.transform.translation.y,
                      yaw_of(tf_lidar.transform.rotation))

        mode = str(self.get_parameter('grounding_mode').value)
        substituted = False
        if mode == 'full':
            scans, substituted = self.select_scans(t_mid)
            if not scans:
                self.publish_status(GroundingStatus.NO_CLUSTER, 'no_scans', theta_map,
                                    origin=origin)
                return
            res = ground_full(scans, lidar_pose, origin, theta_map, msg.sigma_rad,
                              self.map, self.costmap, robot_xy)
        elif mode == 'naive':
            if not self.scans:
                self.publish_status(GroundingStatus.NO_CLUSTER, 'no_scans', theta_map,
                                    origin=origin)
                return
            res = ground_naive(self.scans[-1][1], lidar_pose, origin, theta_map)
        elif mode == 'bearing':
            res = ground_bearing(origin, theta_map)
        elif mode == 'oracle':
            person = self.gt_person_in_map()
            if person is None:
                self.publish_status(GroundingStatus.LOW_DOA_QUALITY,
                                    'oracle_ground_truth_unavailable', theta_map,
                                    origin=origin)
                return
            res = ground_oracle(person, origin, robot_xy, self.costmap)
        else:
            self.publish_status(GroundingStatus.LOW_DOA_QUALITY,
                                'unknown_mode: grounding_mode=%r, expected one of %s'
                                % (mode, GROUNDING_MODES), theta_map, origin=origin)
            return
        self.publish_result(res, origin, theta_map, substituted)

    def publish_result(self, res, origin, theta_map, substituted):
        mode, scored, chosen = res['mode'], res['scored'], res['chosen']
        ox, oy = origin
        label = res['reason'] if mode == 'full' else '%s: %s' % (mode, res['reason'])

        if res['status'] != 'ok':
            status = STATUS_CODES[res['status']]
            if res['status'] == 'goal_blocked':
                self.publish_status(status, 'ring_blocked' if mode == 'full' else label,
                                    theta_map, scored, chosen, origin=origin)
                self.publish_markers(ox, oy, theta_map, scored, chosen, None)
                return
            self.publish_status(status, label, theta_map, scored, origin=origin)
            self.publish_markers(ox, oy, theta_map, scored, -1, None)
            self.get_logger().warn('grounding failed: %s (%d candidates)'
                                   % (label, len(scored)))
            return

        person = res['person']
        gx, gy, gyaw, standoff, _da = res['goal']
        now = self.get_clock().now().to_msg()

        est = PoseWithCovarianceStamped()
        est.header.stamp = now
        est.header.frame_id = 'map'
        est.pose.pose.position.x, est.pose.pose.position.y = person
        est.pose.pose.orientation.w = 1.0
        # A cluster fix is worth ~0.1 m; the ellipse visibly collapsing from the
        # bearing-only prior is the clearest single frame of the whole thesis.
        est.pose.covariance[0] = 0.01
        est.pose.covariance[7] = 0.01
        est.pose.covariance[35] = 0.35 ** 2
        self.person_pub.publish(est)

        out = PoseStamped()
        out.header.stamp = now
        out.header.frame_id = 'map'
        out.pose.position.x, out.pose.position.y = gx, gy
        out.pose.orientation.z = math.sin(gyaw / 2.0)
        out.pose.orientation.w = math.cos(gyaw / 2.0)
        self.goal_pub.publish(out)
        task_goal = TaskGoal()
        task_goal.task_id, task_goal.attempt_id = self.current_request
        task_goal.pose = out
        self.task_goal_pub.publish(task_goal)

        detail = 'ok(%s) standoff=%.2f%s' % (label, standoff,
                                             ' substituted_scans' if substituted else '')
        self.publish_status(GroundingStatus.OK, detail, theta_map, scored, chosen,
                            origin=origin)
        self.publish_markers(ox, oy, theta_map, scored, chosen, (gx, gy, gyaw))
        if mode == 'full':
            best = scored[chosen]
            self.get_logger().info(
                'grounded: person (%.2f, %.2f) r=%.2f delta=%.1f deg k=%d/%d score=%.3f -> goal (%.2f, %.2f)'
                % (person[0], person[1], best['range'], math.degrees(best['delta']),
                   best.get('k_scans', 0), res['n_scans'], best['score'], gx, gy))
        else:
            self.get_logger().info('grounded [%s]: person (%.2f, %.2f) -> goal (%.2f, %.2f)'
                                   % (label, person[0], person[1], gx, gy))

    # -- visualization --------------------------------------------------------

    def publish_markers(self, ox, oy, theta_map, scored, chosen, goal):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        def base(ns, mid, mtype):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        ray = base('ray', 0, Marker.ARROW)
        ray.scale.x, ray.scale.y, ray.scale.z = 0.03, 0.06, 0.0
        ray.color.r = ray.color.g = ray.color.b = ray.color.a = 1.0
        length = raycast_free_distance(self.map, ox, oy, theta_map)
        p0, p1 = self._pt(ox, oy), self._pt(ox + length * math.cos(theta_map),
                                            oy + length * math.sin(theta_map))
        ray.points = [p0, p1]
        arr.markers.append(ray)

        for i, c in enumerate(scored):
            m = base('clusters', i + 1, Marker.CYLINDER)
            m.pose.position.x, m.pose.position.y = c['centroid']
            m.pose.position.z = 0.25
            m.scale.x = m.scale.y = max(0.08, c['width'])
            m.scale.z = 0.5
            hot = min(1.0, c['score'] / 0.6)
            m.color.r, m.color.g, m.color.b = 1.0 - hot, 0.4 + 0.6 * hot, 0.4
            m.color.a = 0.85 if i == chosen else 0.45
            arr.markers.append(m)

            label = base('cluster_labels', 100 + i, Marker.TEXT_VIEW_FACING)
            label.pose.position.x, label.pose.position.y = c['centroid']
            label.pose.position.z = 0.75
            label.scale.z = 0.10
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = 'S=%.2f k=%d w=%.2f' % (c['score'], c.get('k_scans', 0), c['width'])
            arr.markers.append(label)

        if goal is not None:
            gx, gy, gyaw = goal
            g = base('goal', 200, Marker.ARROW)
            g.scale.x, g.scale.y, g.scale.z = 0.35, 0.07, 0.07
            g.color.g = g.color.a = 1.0
            g.pose.position.x, g.pose.position.y = gx, gy
            g.pose.orientation.z = math.sin(gyaw / 2.0)
            g.pose.orientation.w = math.cos(gyaw / 2.0)
            arr.markers.append(g)

        self.marker_pub.publish(arr)

    @staticmethod
    def _pt(x, y):
        from geometry_msgs.msg import Point
        p = Point()
        p.x, p.y = float(x), float(y)
        return p


def main():
    rclpy.init()
    node = AcousticGrounder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
