#!/usr/bin/env python3
"""Turn recognized text into exactly one validated intent.

Two inputs, one code path: /voice_text (typed, simulation) and
/speech/transcript (from ASR on hardware, from mock_doa in sim) both call the
same handler. That is what makes a result obtained by typing transferable - the
only thing that changes on the robot is where the string came from.

Tier 0 is the word «стоп»: checked on the raw string BEFORE normalization and
before any other rule, published straight to /fast_stop. On hardware the real
tier 0 is the always-on keyword spotter inside speech_gate, not this node; this
is its text-mode equivalent and it measures only this node's own contribution.
"""

import sys
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

from robot_msgs.msg import ComeHereIntent, FastStop, Transcript, TaskStatus
from robot_msgs.srv import TaskControl
from robot_speech.grammar import parse

LATCHED = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class IntentRouter(Node):
    def __init__(self):
        super().__init__('intent_router')
        self.episode_active = False
        self.task_id = ''
        self.speaking = False
        self.control = self.create_client(TaskControl, '/task/control')

        self.come_here_pub = self.create_publisher(ComeHereIntent, '/intent/come_here', 5)
        self.intent_pub = self.create_publisher(String, '/intent/parsed', 10)
        # Volatile on purpose: a latched stop replayed to a node that starts
        # mid-mission would be a hazard, not a safety feature.
        self.stop_pub = self.create_publisher(FastStop, '/fast_stop', 1)

        self.create_subscription(String, '/voice_text', self.on_voice_text, 10)
        self.create_subscription(Transcript, '/speech/transcript', self.on_transcript, 10)
        self.create_subscription(TaskStatus, '/task/status',
                                 lambda m: setattr(self, 'task_id', m.task_id), LATCHED)
        self.create_subscription(Bool, '/tts/speaking',
                                 lambda m: setattr(self, 'speaking', m.data), LATCHED)
        self.create_subscription(Bool, '/come_here/active',
                                 lambda m: setattr(self, 'episode_active', m.data), LATCHED)
        self.get_logger().info('intent router ready (tier 1 grammar only)')

    def on_voice_text(self, msg):
        now = self.get_clock().now().to_msg()
        self.route(msg.data, now, now)

    def on_transcript(self, msg):
        # Typed controls remain available; acoustic self-speech cannot start a task.
        parsed = parse(msg.text, episode_active=self.episode_active)
        if self.speaking and (parsed is None or parsed['intent'] != 'stop'):
            return
        self.route(msg.text, msg.t_start, msg.t_end)

    # NB: not called `handle` - rclpy.Node.handle is the rcl node handle and is
    # entered as a context manager inside Node.__init__, so shadowing it makes
    # construction fail with a confusing TypeError.
    def route(self, text, t_start, t_end):
        result = parse(text, episode_active=self.episode_active)
        if result is None:
            self.get_logger().info('no intent for %r' % text)
            return

        self.intent_pub.publish(String(data='%s (%s)' % (result['intent'], result['rule_id'])))

        if result['intent'] == 'stop':
            stop = FastStop()
            # header.stamp is the keyword OFFSET: measuring from onset is
            # physically impossible, the word itself lasts 300-400 ms.
            stop.header.stamp = t_end
            stop.engage = True
            stop.reason = 'kws_stop'
            self.stop_pub.publish(stop)
            self.get_logger().warn('FAST STOP')
            return

        if result['intent'] in ('cancel', 'retry', 'status', 'repeat', 'where'):
            if self.control.service_is_ready():
                req = TaskControl.Request()
                req.task_id = self.task_id
                req.request_id = str(uuid.uuid4())
                req.command = result['intent']
                self.control.call_async(req)
            else:
                self.get_logger().warn('task control unavailable')
            return

        if result['intent'] == 'come_here':
            intent = ComeHereIntent()
            intent.header.stamp = self.get_clock().now().to_msg()
            intent.t_start = t_start
            intent.t_end = t_end
            intent.transcript = text
            intent.is_refinement = result['is_refinement']
            self.come_here_pub.publish(intent)
            self.get_logger().info('come_here (refinement=%s)' % result['is_refinement'])
            return

        self.get_logger().info('intent %s slot=%r courier=%s'
                               % (result['intent'], result['slot_raw'], result['courier']))


def main():
    rclpy.init()
    node = IntentRouter()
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
