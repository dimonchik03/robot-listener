#!/usr/bin/env python3
"""Extract ground-truth poses from Gazebo for the mock layer and the harness.

The Gazebo world frame is NOT the SLAM map frame: the robot spawns at
(-0.5, -1.8) and slam_toolbox initialises `map` at the robot's start pose, so
the two differ by a rigid transform plus accumulating SLAM error. These poses
are therefore stamped 'gt_world', a frame deliberately absent from the TF tree -
a lookup against it fails loudly instead of returning a silently wrong 2 m
offset in a metric.

/gt/map_offset carries the gt_world->map transform for the harness to apply
when scoring. Its drift over a run IS the map-frame localization error, so it
doubles as a thesis number that would otherwise need separate instrumentation.

Input is one PoseArray per model rather than the world-level pose/info topic:
measured on this image, the Pose_V -> TFMessage bridge delivers empty frame ids
for the world topic, so a name-based filter silently matches nothing. With a
per-model topic the model identity is the topic name and element 0 is its pose.
"""

import math
import sys

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseArray, PoseStamped, TransformStamped
from rclpy.node import Node

from medbot_sim import furniture

# (input PoseArray topic, output PoseStamped topic)
MODELS = (
    ('/gt/robot_pose_v', '/gt/robot_pose'),        # the robot
    ('/gt/person_pose_v', '/gt/person_pose'),      # the speaker mock_doa follows
    ('/gt/person_2_pose_v', '/gt/person_2_pose'),  # two-speaker distractor
)


def furniture_models():
    """Furniture instances and fault props from furniture.yaml, bridged by sim.launch.py."""
    try:
        names = furniture.entity_names(furniture.load())
    except (OSError, ValueError):
        return ()
    return tuple(('/gt/%s_pose_v' % n, '/gt/%s_pose' % n) for n in names)
ROBOT_TOPIC = '/gt/robot_pose_v' 
GT_FRAME = 'gt_world'
PUBLISH_HZ = 15.0           # decimate the high-rate pose/info stream
OFFSET_HZ = 5.0
MAP_FRAME = 'map'
BASE_FRAME = 'base_footprint'


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GtPose(Node):
    def __init__(self):
        super().__init__('gt_pose')
        self.latest = {}
        self.pubs = {}
        for in_topic, out_topic in MODELS + furniture_models():
            self.pubs[in_topic] = self.create_publisher(PoseStamped, out_topic, 1)
            self.create_subscription(
                PoseArray, in_topic,
                lambda m, k=in_topic: self.on_pose_array(k, m), 10)

        self.offset_pub = self.create_publisher(TransformStamped, '/gt/map_offset', 1)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_timer(1.0 / PUBLISH_HZ, self.publish_poses)
        self.create_timer(1.0 / OFFSET_HZ, self.publish_offset)

    def on_pose_array(self, topic, msg):
        # publish_model_pose puts the model pose first; link poses are disabled,
        # so element 0 is unambiguous.
        if msg.poses:
            self.latest[topic] = msg.poses[0]

    def publish_poses(self):
        now = self.get_clock().now().to_msg()
        for topic, pose_in in self.latest.items():
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = GT_FRAME
            pose.pose = pose_in
            self.pubs[topic].publish(pose)

    def publish_offset(self):
        """gt_world -> map, composed from the SLAM estimate and the true pose."""
        gt = self.latest.get(ROBOT_TOPIC)
        if gt is None:
            return
        try:
            est = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, rclpy.time.Time())
        except tf2_ros.TransformException:
            return

        gt_yaw = yaw_of(gt.orientation)
        est_yaw = yaw_of(est.transform.rotation)
        d_yaw = math.atan2(math.sin(est_yaw - gt_yaw), math.cos(est_yaw - gt_yaw))

        gx, gy = gt.position.x, gt.position.y
        ex, ey = est.transform.translation.x, est.transform.translation.y
        c, s = math.cos(d_yaw), math.sin(d_yaw)

        out = TransformStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = GT_FRAME
        out.child_frame_id = MAP_FRAME
        out.transform.translation.x = ex - (c * gx - s * gy)
        out.transform.translation.y = ey - (s * gx + c * gy)
        out.transform.rotation.z = math.sin(d_yaw / 2.0)
        out.transform.rotation.w = math.cos(d_yaw / 2.0)
        self.offset_pub.publish(out)


def main():
    rclpy.init()
    node = GtPose()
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
