#!/usr/bin/env python3
"""Gazebo stand-in for the entire audio front end.

Replaces {xvf3800_driver, speech_gate, asr_node} - and nothing else. Everything
downstream (intent_router, doa_utterance_estimator, acoustic_grounder,
approach_manager, Nav2) runs the identical code path it will run on hardware.

Two design points that keep sim results honest:

  * The bearing is computed from the MIC origin, not base_link. The mic sits
    0.06 m behind base_link and 0.14 m behind the lidar, so a bearing rooted at
    the wrong origin carries a systematic parallax of atan(0.14/r) - 4.0 deg at
    2 m, a quarter of the whole 15-deg error budget. The grounder builds its ray
    from mic_array_frame, so the mock must measure from there too, or sim shows
    a bias hardware does not have.

  * The transcript is published MOCK_ASR_LATENCY_S after the utterance ends,
    not when it starts. Publishing at window open would let the whole chain
    beat the "<= 2 s from end of utterance to Nav2 goal" metric by a free
    second and certify a latency the Pi cannot reach.

The RNG is indexed rather than being a running stream: Gazebo stepping is
deterministic but ROS callback scheduling is not, so a trial can gain or lose
a tick. Outside an utterance the index is the sim-time tick (seed ^ tick).
Inside an utterance it is (seed, utterance number since the last
/mock/set_doa_noise, frame number within the utterance): the first phrase of a
trial gets the same noise realization for the same seed no matter when it is
spoken, which is what pairs a baseline run with an improved run of the same
scenario (docs/baseline-comparison-plan.md). Angle and event draws use separate
streams, so sweeping the dropout rate leaves the bearing sequence untouched and
the comparison stays paired.
"""

import math
import random
import sys

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool

from courier_sim.doa_model import (DEFAULT_BIAS_DEG, DEFAULT_DROPOUT_P,
                                   DEFAULT_OUTLIER_P, DEFAULT_SIGMA_DEG,
                                   bearing_from_poses, corrupt, wrap_pi)
from courier_sim.user_voice import utterance_audio
from robot_msgs.msg import DoaFrame, SpeechSegment, Transcript
from robot_msgs.srv import MockSay, SetDoaNoise

# Audio mode: the VAD closes the segment shortly after the voice ends; the rest
# of the transcript latency is the real cloud round trip in asr_node.
VAD_HANGOVER_S = 0.3

DOA_RATE_HZ = 15.0          # XVF3800 DoA poll rate
MOCK_UTTERANCE_S = 1.2      # default /mock/say window
MOCK_ASR_LATENCY_S = 0.8    # faster-whisper base int8 on a loaded Pi 5, RTF 0.6-1.0
SPEECH_ENERGY_PEAK = 0.9
ENERGY_RAMP_S = 0.15        # linear onset/offset inside the window
SEED = 20260830
GT_STALE_S = 0.5
MIC_FALLBACK_DX = -0.06     # medbot.urdf.xacro mic_array_joint, used only if TF is late
MIC_FALLBACK_YAW = 0.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def utterance_stream_index(seed, utterance, frame):
    """Deterministic RNG seed for frame `frame` of phrase `utterance`.

    Plain integer arithmetic, not hash(): it must not depend on PYTHONHASHSEED.
    """
    return ((seed * 1000003 + utterance * 10007 + frame) * 2 + 1) & 0xFFFFFFFF


class MockDoa(Node):
    def __init__(self):
        super().__init__('mock_doa')
        self.sigma_rad = math.radians(DEFAULT_SIGMA_DEG)
        self.bias_rad = math.radians(DEFAULT_BIAS_DEG)
        self.outlier_p = DEFAULT_OUTLIER_P
        self.dropout_p = DEFAULT_DROPOUT_P
        self.seed = SEED
        self.profile = 'default'

        self.robot = None
        self.person = None
        self.speaking = False
        self.window = None          # (t_start, t_end) in seconds of sim time
        self.pending_text = None
        self.utterance_index = 0    # phrases since the last noise-profile change
        self.frame_index = 0        # frames emitted inside the current phrase
        self.pending_audio = None   # (samples, rate) in audio mode
        self.mic_dx = MIC_FALLBACK_DX
        self.mic_yaw = MIC_FALLBACK_YAW
        # speech_mode: 'text' hands the router the string (no recognition);
        # 'audio' produces a waveform that has to go through asr_node/WhisperX.
        self.declare_parameter('speech_mode', 'text')
        self.declare_parameter('tts_model', '/ws/models/tts/uk_UA-ukrainian_tts-medium.onnx')
        self.declare_parameter('user_speaker', 1)   # the robot itself speaks as 0
        self.declare_parameter('user_voice_cache', '/ws/models/tts/user_cache')

        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

        self.doa_pub = self.create_publisher(DoaFrame, '/audio/doa_raw', 30)
        # Noise-free bearing at the same stamp: makes the DoA angular-error
        # figure a subtraction inside one bag instead of a separate rig.
        self.truth_pub = self.create_publisher(DoaFrame, '/mock/doa_truth', 30)
        self.transcript_pub = self.create_publisher(Transcript, '/speech/transcript', 10)
        self.segment_pub = self.create_publisher(SpeechSegment, '/speech/segment', 5)

        self.create_subscription(PoseStamped, '/gt/robot_pose',
                                 lambda m: setattr(self, 'robot', m), 1)
        self.create_subscription(PoseStamped, '/gt/person_pose',
                                 lambda m: setattr(self, 'person', m), 1)
        self.create_subscription(Bool, '/tts/speaking',
                                 lambda m: setattr(self, 'speaking', m.data), latched)

        self.create_service(MockSay, 'mock/say', self.on_say)
        self.create_service(SetDoaNoise, 'mock/set_doa_noise', self.on_set_noise)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(1.0 / DOA_RATE_HZ, self.tick)
        self.create_timer(2.0, self.cache_mic_offset)

    # -- setup ---------------------------------------------------------------

    def cache_mic_offset(self):
        """Read the mic mount from TF rather than duplicating the URDF here."""
        try:
            tf = self.tf_buffer.lookup_transform('base_link', 'mic_array_frame',
                                                 rclpy.time.Time())
        except tf2_ros.TransformException:
            return
        self.mic_dx = tf.transform.translation.x
        self.mic_yaw = yaw_of(tf.transform.rotation)

    # -- services ------------------------------------------------------------

    def on_say(self, req, resp):
        if self.window is not None:
            resp.ok = False
            return resp
        duration = req.duration if req.duration > 0.0 else MOCK_UTTERANCE_S
        self.pending_audio = None
        if self.get_parameter('speech_mode').value == 'audio':
            try:
                samples, rate, source = utterance_audio(
                    req.text, self.get_parameter('tts_model').value,
                    int(self.get_parameter('user_speaker').value),
                    self.get_parameter('user_voice_cache').value)
            except Exception as exc:  # noqa: BLE001 - a broken voice must not kill the mock
                self.get_logger().error('user voice unavailable: %s' % exc)
                resp.ok = False
                return resp
            self.pending_audio = (samples, rate)
            # The DoA window spans exactly the voiced audio.
            duration = len(samples) / float(rate)
            self.get_logger().info('audio utterance (%s) %.2f s' % (source, duration))
        t0 = self.now_s()
        self.window = (t0, t0 + duration)
        self.pending_text = req.text
        self.utterance_index += 1
        self.frame_index = 0
        resp.ok = True
        self.get_logger().info('utterance window %.2f s: %r' % (duration, req.text))
        return resp

    def on_set_noise(self, req, resp):
        self.sigma_rad = math.radians(req.sigma_deg)
        self.bias_rad = math.radians(req.bias_deg)
        self.outlier_p = req.p_outlier
        self.dropout_p = req.p_dropout
        self.seed = req.seed
        self.profile = req.profile
        # A new profile starts a new paired sequence: phrase 1 of the next trial
        # draws the same noise for the same seed.
        self.utterance_index = 0
        resp.ok = True
        self.get_logger().info(
            'noise model: sigma=%.1f deg bias=%.1f deg outlier=%.2f dropout=%.2f seed=%d (%s)'
            % (req.sigma_deg, req.bias_deg, req.p_outlier, req.p_dropout,
               req.seed, req.profile))
        return resp

    # -- main loop -----------------------------------------------------------

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def fresh(self, msg, now):
        return msg is not None and abs(now - msg.header.stamp.sec) < GT_STALE_S + 1.0

    def energy_at(self, now):
        """Ramped envelope inside the window, zero outside."""
        if self.window is None:
            return 0.0
        t0, t1 = self.window
        if now < t0 or now > t1:
            return 0.0
        edge = min(now - t0, t1 - now)
        if edge >= ENERGY_RAMP_S:
            return SPEECH_ENERGY_PEAK
        return SPEECH_ENERGY_PEAK * (edge / ENERGY_RAMP_S)

    def close_window_if_due(self, now):
        if self.window is None:
            return
        t0, t1 = self.window
        if self.pending_audio is not None:
            if now < t1 + VAD_HANGOVER_S:
                return
            samples, rate = self.pending_audio
            seg = SpeechSegment()
            seg.header.stamp = rclpy.time.Time(seconds=t0).to_msg()
            seg.duration = float(t1 - t0)
            seg.samples = samples
            seg.sample_rate = int(rate)
            self.segment_pub.publish(seg)
            self.window = None
            self.pending_text = None
            self.pending_audio = None
            return
        if now < t1 + MOCK_ASR_LATENCY_S:
            return
        msg = Transcript()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.text = self.pending_text or ''
        msg.avg_logprob = 0.0
        msg.t_start = rclpy.time.Time(seconds=t0).to_msg()
        msg.t_end = rclpy.time.Time(seconds=t1).to_msg()
        self.transcript_pub.publish(msg)
        self.window = None
        self.pending_text = None

    def tick(self):
        now = self.now_s()
        self.close_window_if_due(now)
        if self.robot is None or self.person is None:
            return

        rp, pp = self.robot.pose, self.person.pose
        ryaw = yaw_of(rp.orientation)
        # Measure from the mic, not from base_link - see the module docstring.
        mx = rp.position.x + self.mic_dx * math.cos(ryaw)
        my = rp.position.y + self.mic_dx * math.sin(ryaw)
        az_true = wrap_pi(
            bearing_from_poses(mx, my, ryaw, pp.position.x, pp.position.y) - self.mic_yaw)

        stamp = self.get_clock().now().to_msg()
        energy = self.energy_at(now)
        if energy > 0.0:
            index = utterance_stream_index(self.seed, self.utterance_index, self.frame_index)
            self.frame_index += 1
            rng_angle = random.Random(index)
            rng_event = random.Random(index + 1)
        else:
            tick = int(round(now * DOA_RATE_HZ))
            rng_angle = random.Random(self.seed ^ tick)
            rng_event = random.Random((self.seed + 1) ^ tick)

        truth = DoaFrame()
        truth.header.stamp = stamp
        truth.header.frame_id = 'mic_array_frame'
        truth.azimuth_rad = float(az_true)
        truth.speech_energy = float(energy)
        truth.device_vad = energy > 0.0
        truth.self_speech = self.speaking
        self.truth_pub.publish(truth)

        if rng_event.random() < self.dropout_p:
            return
        if rng_event.random() < self.outlier_p:
            az = wrap_pi(rng_angle.uniform(-math.pi, math.pi))
        else:
            az = corrupt(az_true, rng_angle, self.sigma_rad, self.bias_rad, 0.0, 0.0)

        frame = DoaFrame()
        frame.header.stamp = stamp
        frame.header.frame_id = 'mic_array_frame'
        frame.azimuth_rad = float(az)
        frame.speech_energy = float(energy)
        frame.device_vad = energy > 0.0
        frame.self_speech = self.speaking
        self.doa_pub.publish(frame)


def main():
    rclpy.init()
    node = MockDoa()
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
