#!/usr/bin/env python3
"""Republish the ideal Gazebo depth image with stereo-camera noise.

/camera/depth_raw (bridge, exact 32FC1 metres) -> /camera/depth (what a
D435-class camera delivers: noisy 16UC1 millimetres, 0 = no measurement). See
medbot_sim/depth_noise.py for the model. Downstream nodes subscribe to
/camera/depth only, so the topic graph matches hardware, where the camera
driver publishes depth directly. `--ideal` skips the noise but keeps the
format (control arm, as x3_scan_noise_node does for the lidar).
"""

import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

from medbot_sim.depth_noise import degrade, to_millimetres


class DepthNoise(Node):
    def __init__(self, ideal):
        super().__init__('depth_noise')
        self.ideal = ideal
        self.rng = np.random.default_rng(int(self.declare_parameter('seed', 20261114).value))
        self.pub = self.create_publisher(Image, '/camera/depth', qos_profile_sensor_data)
        # Reliable, like the bridge publishes it: a best-effort reader of a
        # large message loses the whole frame when one fragment is late.
        self.create_subscription(Image, '/camera/depth_raw', self.on_depth,
                                 QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
        self.warned = False

    def on_depth(self, msg):
        if msg.encoding != '32FC1':
            if not self.warned:
                self.get_logger().error('unexpected depth encoding %r, passing through'
                                        % msg.encoding)
                self.warned = True
            self.pub.publish(msg)
            return
        row = msg.step // 4
        depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, row)
        depth = depth[:, :msg.width]
        if not self.ideal:
            depth = degrade(depth, self.rng)
        mm = to_millimetres(depth)
        out = Image()
        out.header = msg.header
        out.height, out.width = mm.shape
        out.encoding = '16UC1'
        out.is_bigendian = 0
        out.step = out.width * 2
        out.data = mm.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init(args=sys.argv)
    ideal = '--ideal' in sys.argv
    node = DepthNoise(ideal)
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
