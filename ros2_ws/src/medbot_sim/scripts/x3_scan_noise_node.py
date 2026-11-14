#!/usr/bin/env python3
"""Degrade the ideal Gazebo scan into an X3-like one.

Subscribes /scan_raw (bridged straight from gz) and republishes /scan. Keeping
the degraded scan on /scan is deliberate: SLAM, Nav2 and acoustic_grounder all
stay pointed at /scan, and on hardware the real X3 driver publishes /scan
directly with no model node in the path - so the topic graph is identical on
both platforms.

Run with --ideal for the control arm of the sim-fidelity A/B: same node, same
publisher, same QoS, only the model is bypassed, so a difference between the
two arms cannot be an artifact of a different data path.
"""

import argparse
import random
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import LaserScan

from medbot_sim.scan_noise import degrade

# Base seed; the per-scan stream is seeded from this XORed with the scan
# timestamp, so replaying a trial at the same sim instant reproduces the same
# noise even if callback scheduling differed.
SEED = 20260830


class X3ScanNoise(Node):
    def __init__(self, ideal, seed):
        super().__init__('x3_scan_noise')
        self.ideal = ideal
        self.seed = seed
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST, depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(LaserScan, '/scan', qos)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos)
        self.get_logger().info('scan model: %s' % ('ideal (passthrough)' if ideal else 'x3'))

    def on_scan(self, msg):
        if self.ideal:
            self.pub.publish(msg)
            return
        stamp_ns = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        rng = random.Random(self.seed ^ stamp_ns)
        # Do NOT re-stamp: the sensor timestamp is what TF alignment uses.
        msg.ranges = degrade(list(msg.ranges), msg.range_min, msg.range_max, rng,
                             msg.angle_increment)
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ideal', action='store_true',
                        help='bypass the model: control arm of the fidelity A/B')
    parser.add_argument('--seed', type=int, default=SEED)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = X3ScanNoise(args.ideal, args.seed)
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
