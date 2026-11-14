#!/usr/bin/env python3
"""Speech segments -> transcripts through WhisperX (Replicate).

Input: /speech/segment (robot_msgs/SpeechSegment), one VAD-bounded utterance.
Output: /speech/transcript (robot_msgs/Transcript) with the SAME t_start/t_end
as the audio, so the DoA window and the lidar scans of that utterance stay
correlated however long the cloud takes (practice report, section 1.3).

The network call runs on a worker thread; the ROS executor keeps serving
everything else, including the stop path, which never waits for STT.
Latency and errors are logged per segment to logs/speech/asr.jsonl.
"""

import json
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import rclpy
from rclpy.node import Node

from robot_msgs.msg import SpeechSegment, Transcript
from robot_speech.stt import DEFAULT_MODEL, ReplicateWhisperX, wav_bytes


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class AsrNode(Node):
    def __init__(self):
        super().__init__('asr')
        self.declare_parameter('model', DEFAULT_MODEL)
        self.declare_parameter('language', 'uk')
        self.declare_parameter('cache_dir', '/ws/models/stt_cache')
        self.declare_parameter('log_dir', '/ws/logs/speech')
        self.stt = ReplicateWhisperX(
            model=self.get_parameter('model').value,
            language=self.get_parameter('language').value,
            cache_dir=self.get_parameter('cache_dir').value)
        self.log_dir = Path(self.get_parameter('log_dir').value)
        self.log_lock = threading.Lock()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pub = self.create_publisher(Transcript, '/speech/transcript', 10)
        self.create_subscription(SpeechSegment, '/speech/segment', self.on_segment, 10)
        if not self.stt.available():
            self.get_logger().warn('REPLICATE_API_TOKEN not set: audio segments will be '
                                   'logged and dropped (text input still works)')
        self.get_logger().info('asr ready (%s)' % self.stt.model)

    def on_segment(self, msg):
        t_start = msg.header.stamp
        duration = float(msg.duration) if msg.duration > 0 else len(msg.samples) / float(msg.sample_rate)
        end = stamp_s(t_start) + duration
        t_end = rclpy.time.Time(nanoseconds=int(end * 1e9)).to_msg()
        audio = wav_bytes(msg.samples, msg.sample_rate)
        self.pool.submit(self.transcribe, audio, t_start, t_end, duration)

    def transcribe(self, audio, t_start, t_end, duration):
        received = time.monotonic()
        text, meta = self.stt.transcribe(audio)
        record = {'t_start': stamp_s(t_start), 'duration_s': duration, 'text': text,
                  'wall_latency_s': round(time.monotonic() - received, 3), **meta}
        self.log(record)
        if meta['error'] or not text.strip():
            self.get_logger().warn('no transcript: %s' % (meta['error'] or 'empty'))
            return
        out = Transcript()
        out.header.stamp = self.get_clock().now().to_msg()
        out.text = text
        out.avg_logprob = 0.0
        out.t_start, out.t_end = t_start, t_end
        self.pub.publish(out)
        self.get_logger().info('transcript %r (%.2f s%s)' % (
            text, meta['latency_s'], ', cached' if meta['cached'] else ''))

    def log(self, record):
        try:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            with self.log_lock, (self.log_dir / 'asr.jsonl').open('a', encoding='utf-8') as f:
                f.write(json.dumps(record, ensure_ascii=False) + '\n')
        except OSError as exc:
            self.get_logger().warn('asr log failed: %s' % exc)


def main():
    rclpy.init()
    node = AsrNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
