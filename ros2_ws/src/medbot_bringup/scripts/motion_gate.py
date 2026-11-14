#!/usr/bin/env python3
"""Only publisher of /cmd_vel; manual and navigation commands are separate inputs."""
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from robot_msgs.msg import FastStop
from robot_msgs.srv import MotionControl
from medbot_bringup.motion_gate import MotionGate


class GateNode(Node):
    def __init__(self):
        super().__init__('motion_gate')
        self.gate = MotionGate()
        self.output = self.create_publisher(Twist, '/cmd_vel', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.state = self.create_publisher(String, '/motion/state', qos)
        self.create_subscription(Twist, '/cmd_vel_auto',
                                 lambda m: self.command('AUTO', m), 1)
        self.create_subscription(Twist, '/cmd_vel_manual',
                                 lambda m: self.command('MANUAL', m), 1)
        self.create_subscription(String, '/motion/heartbeat',
                                 lambda m: self.gate.heartbeat(m.data, time.monotonic()), 10)
        self.create_subscription(FastStop, '/fast_stop', self.stop, 10)
        self.create_service(MotionControl, '/motion/control', self.control)
        self.create_timer(0.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.last_state = None
        self.tick()

    def command(self, mode, msg):
        self.gate.command(mode, msg.linear.x, msg.angular.z, time.monotonic())

    def stop(self, msg):
        if msg.engage:
            self.gate.stop()
            self.tick()

    def control(self, req, res):
        res.accepted = self.gate.arm(req.mode, req.token, time.monotonic())
        res.detail = self.gate.mode if res.accepted else 'invalid_mode_or_token'
        self.tick()
        return res

    def tick(self):
        x, yaw = self.gate.output(time.monotonic())
        msg = Twist()
        msg.linear.x, msg.angular.z = float(x), float(yaw)
        self.output.publish(msg)
        if self.last_state != self.gate.mode:
            self.state.publish(String(data=self.gate.mode))
            self.last_state = self.gate.mode


def main():
    rclpy.init()
    node = GateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.gate.stop()
        node.tick()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
