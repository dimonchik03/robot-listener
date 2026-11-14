#!/usr/bin/env python3
"""One robust bearing per utterance, and only while the robot is standing still.

This node is where the thesis claim is enforced in code. Direction-of-arrival
frames are accepted ONLY when the platform is stationary, because a moving
tracked base both smears the bearing and drowns the speaker in its own noise.
The gate is structural: nothing downstream has to remember to ignore frames
captured while driving, because they never become an estimate.

Gate (the shipping form, not the raw design's): cmd_vel commanded zero for
300 ms, gyro below threshold, and a loosened odometry speed bound. The raw
design gated on EKF twist alone at 0.02 m/s; the adversarial review showed that
scan-matching odometry noise while stationary can exceed that, so the gate would
flicker or never latch and silently discard every frame.

Parameter `bearing_mode` selects the estimator per request (read on every
intent, so an evaluation run can switch it without a restart):
  utterance     the thesis method (default)
  single_frame  the naive baseline of the comparison ladder
Both live in robot_approach.bearing so the offline replay runs the same code.
"""

import math
import sys
from collections import deque

import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

from robot_approach.angles import wrap_pi
from robot_approach.bearing import BEARING_MODES, estimate
from robot_msgs.msg import ComeHereIntent, DoaFrame, DoaUtterance, GroundingStatus

DOA_BUFFER_S = 10.0
PRE_ROLL_S = 0.050        # window is [t_start - 50 ms, t_end]

STATIONARY_HOLD_S = 0.30
CMD_ZERO_LIN = 1e-3
CMD_ZERO_ANG = 1e-3
CMD_STALE_S = 0.50        # velocity_smoother stops publishing when idle
# Not stated in the design docs; chosen here. 0.2 rad/s is a DIFFERENT gate (it
# takes scan-matching odometry out of the EKF during pivots) and would admit
# 11 deg/s, i.e. 13 deg of platform rotation over a 1.2 s utterance - the whole
# DoA error budget. 0.05 rad/s caps rotation at 3.4 deg over an utterance, under
# half the 8 deg sigma floor, while still sitting far above a MEMS gyro's
# stationary noise so the gate latches reliably.
GYRO_STATIONARY_RPS = 0.05
ODOM_LIN_STATIONARY = 0.08


class StationaryGate:
    """Tracks whether the platform has been still, as a testable unit."""

    def __init__(self, clock):
        self.clock = clock
        self.last_nonzero_cmd = None
        self.last_cmd_msg = None
        self.gyro = 0.0
        self.odom_v = 0.0

    def now(self):
        return self.clock.now().nanoseconds / 1e9

    def on_cmd(self, msg):
        self.last_cmd_msg = self.now()
        if abs(msg.linear.x) > CMD_ZERO_LIN or abs(msg.angular.z) > CMD_ZERO_ANG:
            self.last_nonzero_cmd = self.now()

    def on_imu(self, msg):
        self.gyro = msg.angular_velocity.z

    def on_odom(self, msg):
        self.odom_v = abs(msg.twist.twist.linear.x)

    def holds(self):
        now = self.now()
        if self.last_cmd_msg is not None and now - self.last_cmd_msg > CMD_STALE_S:
            quiet_for = CMD_STALE_S  # a silent command topic counts as zero
        elif self.last_nonzero_cmd is None:
            quiet_for = STATIONARY_HOLD_S
        else:
            quiet_for = now - self.last_nonzero_cmd
        return (quiet_for >= STATIONARY_HOLD_S
                and abs(self.gyro) < GYRO_STATIONARY_RPS
                and self.odom_v < ODOM_LIN_STATIONARY)


class DoaUtteranceEstimator(Node):
    def __init__(self):
        super().__init__('doa_utterance_estimator')
        self.frames = deque()
        self.gate = StationaryGate(self.get_clock())
        self.gate_ok_at = {}
        self.declare_parameter('bearing_mode', 'utterance')

        self.pub = self.create_publisher(DoaUtterance, '/speech/doa_utterance', 5)
        self.status_pub = self.create_publisher(GroundingStatus, '/come_here/status', 5)

        self.create_subscription(DoaFrame, '/audio/doa_raw', self.on_doa, 50)
        self.create_subscription(ComeHereIntent, '/task/come_here', self.on_intent, 5)
        self.create_subscription(Twist, '/cmd_vel', self.gate.on_cmd, 10)
        self.create_subscription(Imu, '/imu', self.gate.on_imu, 10)
        self.create_subscription(Odometry, '/odom', self.gate.on_odom, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.get_logger().info('doa estimator ready')

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_doa(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if self.frames and t < self.frames[-1][0]:
            self.frames.clear()
        self.frames.append((t, msg, self.gate.holds()))
        cutoff = self.now_s() - DOA_BUFFER_S
        while self.frames and self.frames[0][0] < cutoff:
            self.frames.popleft()

    def reject(self, reason, detail):
        st = GroundingStatus()
        st.task_id, st.attempt_id = self.current_request
        st.header.stamp = self.get_clock().now().to_msg()
        st.status = GroundingStatus.LOW_DOA_QUALITY
        st.detail = '%s: %s' % (reason, detail)
        st.chosen_index = -1
        self.status_pub.publish(st)
        self.get_logger().warn('utterance rejected - %s (%s)' % (reason, detail))

    def on_intent(self, msg):
        if not msg.task_id:
            return
        self.current_request = (msg.task_id, msg.attempt_id)
        t0 = msg.t_start.sec + msg.t_start.nanosec / 1e9 - PRE_ROLL_S
        t1 = msg.t_end.sec + msg.t_end.nanosec / 1e9
        window = [(f, ok) for (t, f, ok) in self.frames if t0 <= t <= t1]
        if not window:
            self.reject('no_frames', 'nothing in [%.2f, %.2f]' % (t0, t1))
            return

        mode = str(self.get_parameter('bearing_mode').value)
        if mode not in BEARING_MODES:
            self.reject('unknown_mode', 'bearing_mode=%r' % mode)
            return
        est = estimate(mode, window)
        if not est['ok']:
            self.reject(est['reason'], est['detail'])
            return

        # Rotate mic -> base through TF even though the offset is currently zero:
        # on hardware this transform carries the measured mount-yaw calibration.
        yaw_offset = 0.0
        try:
            tf = self.tf_buffer.lookup_transform('base_link', 'mic_array_frame',
                                                 rclpy.time.Time())
            q = tf.transform.rotation
            yaw_offset = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                    1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        except tf2_ros.TransformException:
            pass

        out = DoaUtterance()
        out.task_id, out.attempt_id = self.current_request
        # Stamped at the utterance MIDPOINT: the robot is stationary by
        # construction, and the midpoint is the minimum-error instant for the
        # grounder's TF lookup.
        mid = (t0 + PRE_ROLL_S + t1) / 2.0
        out.header.stamp = rclpy.time.Time(seconds=mid).to_msg()
        out.header.frame_id = 'mic_array_frame'
        out.azimuth_base_rad = float(wrap_pi(est['azimuth'] + yaw_offset))
        out.sigma_rad = float(est['sigma'])
        out.n_frames = est['n_frames']
        out.quality = float(est['quality'])
        self.pub.publish(out)
        self.get_logger().info(
            'bearing %.1f deg  sigma %.1f deg  n=%d  R=%.3f  mode=%s'
            % (math.degrees(out.azimuth_base_rad), math.degrees(out.sigma_rad),
               out.n_frames, out.quality, mode))


def main():
    rclpy.init()
    node = DoaUtteranceEstimator()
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
