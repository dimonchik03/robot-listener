#!/usr/bin/env python3
"""Publish /scan_static: /scan without the simulated people, for SLAM only.

See medbot_sim/people_mask.py for why. Ground-truth poses of the robot and of
both person models locate the people in the lidar frame; a person model parked
off the arena or not spawned simply masks nothing. Without ground truth (as on
hardware) the node degrades to a pass-through.
"""

import math
import sys

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from medbot_sim import furniture
from medbot_sim.people_mask import mask_footprints, mask_people

LIDAR_FALLBACK_X = 0.08     # medbot.urdf.xacro lidar_joint, used only if TF is late
GT_STALE_S = 1.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class ScanStatic(Node):
    def __init__(self):
        super().__init__('scan_static')
        self.robot = None
        self.people = {}
        self.lidar_offset = (LIDAR_FALLBACK_X, 0.0, 0.0)
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=5,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(LaserScan, '/scan_static', qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/gt/robot_pose',
                                 lambda m: setattr(self, 'robot', m), 5)
        for name in ('person', 'person_2'):
            self.create_subscription(PoseStamped, '/gt/%s_pose' % name,
                                     lambda m, k=name: self.people.__setitem__(k, m), 5)
        # Furniture ground truth: footprints from furniture.yaml, poses live, so
        # a table moved between trials is masked where it now stands.
        self.furniture = {}
        try:
            layout = furniture.load()
        except (OSError, ValueError) as exc:
            self.get_logger().warn('no furniture layout, masking people only: %s' % exc)
            layout = {'instances': {}}
        # The A4 barrier is masked like furniture; the glass pane never shows
        # in a scan anyway (no visual), masking it changes nothing.
        self.footprints = {name: furniture.entity_footprint(layout, name)
                           for name in furniture.entity_names(layout)}
        for name in self.footprints:
            self.create_subscription(PoseStamped, '/gt/%s_pose' % name,
                                     lambda m, k=name: self.furniture.__setitem__(k, m), 5)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(2.0, self.cache_lidar_offset)
        self.masked_total = 0

    def cache_lidar_offset(self):
        try:
            tf = self.tf_buffer.lookup_transform('base_footprint', 'lidar_link',
                                                 rclpy.time.Time())
        except tf2_ros.TransformException:
            return
        t = tf.transform.translation
        self.lidar_offset = (t.x, t.y, yaw_of(tf.transform.rotation))

    def on_scan(self, msg):
        now = stamp_s(msg.header.stamp)
        if self.robot is None or abs(now - stamp_s(self.robot.header.stamp)) > GT_STALE_S:
            self.pub.publish(msg)
            return
        p = self.robot.pose
        ryaw = yaw_of(p.orientation)
        ox, oy, oyaw = self.lidar_offset
        lidar = (p.position.x + ox * math.cos(ryaw) - oy * math.sin(ryaw),
                 p.position.y + ox * math.sin(ryaw) + oy * math.cos(ryaw),
                 ryaw + oyaw)
        people = [(m.pose.position.x, m.pose.position.y) for m in self.people.values()
                  if abs(now - stamp_s(m.header.stamp)) <= GT_STALE_S]
        ranges, masked = mask_people(msg.ranges, msg.angle_min, msg.angle_increment,
                                     msg.range_max, lidar, people)
        # Furniture poses are static between moves, so no staleness check: a
        # pose_static stream at 5 Hz stops only when the model is removed, and
        # the last known pose is then still the best mask.
        boxes = [(self.footprints[k], (m.pose.position.x, m.pose.position.y,
                                       yaw_of(m.pose.orientation)))
                 for k, m in self.furniture.items()]
        ranges, masked_f = mask_footprints(ranges, msg.angle_min, msg.angle_increment,
                                           msg.range_max, lidar, boxes)
        if masked or masked_f:
            msg.ranges = ranges
            self.masked_total += masked + masked_f
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanStatic()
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
