#!/usr/bin/env python3
"""Courier scenario by voice: teach a place, leave it, get sent back to it.

    make up && make scenario-smoke

1. «Запам'ятай: це <place>» at the robot's current pose (location memory).
2. A person 2 m ahead says «Роботе, до мене!» - the robot drives away to them.
   When it asks to speak again (one phrase does not single the person out,
   which is usual on a fresh map), the phrase is repeated, three at most.
3. «Відвези ліки на <place>» - a named-target task through the same manager,
   monitor and motion gate as "come here".
4. Pass when the task ends ARRIVED and Gazebo ground truth puts the robot
   within 0.25 m and 0.25 rad of the pose it was taught at. Every run appends
   its result to logs/integration/voice_location_scenario.jsonl.

Utterances go through /mock/say, i.e. the same transcript path as speech; with
speech_mode:=audio they go through Piper and WhisperX instead. The intent
interpreter is whatever intent_mode the stack runs (grammar without keys).
"""

import argparse
import json
import math
import sys
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from robot_msgs.msg import TaskStatus
from robot_msgs.srv import ForgetLocation, MockSay, PlacePerson

TERMINAL = {'ARRIVED', 'FAILED', 'CANCELED', 'FAULTED', 'WAITING_USER'}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Scenario(Node):
    def __init__(self):
        super().__init__('voice_location_scenario', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status = self.gt = None
        self.parsed = []
        self.create_subscription(TaskStatus, '/task/status',
                                 lambda m: setattr(self, 'status', m), latched)
        self.create_subscription(PoseStamped, '/gt/robot_pose',
                                 lambda m: setattr(self, 'gt', m), 10)
        self.create_subscription(String, '/intent/parsed',
                                 lambda m: self.parsed.append(json.loads(m.data)), 10)
        self.say_client = self.create_client(MockSay, '/mock/say')
        self.place = self.create_client(PlacePerson, '/mock/place_person')
        self.forget = self.create_client(ForgetLocation, '/locations/forget')

    def wait(self, pred, timeout, label):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if pred():
                return
        raise TimeoutError(label)

    def call(self, client, request, timeout=30):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('service unavailable: %s' % client.srv_name)
        future = client.call_async(request)
        self.wait(future.done, timeout, client.srv_name)
        return future.result()

    def say(self, text, settle=3.0):
        n = len(self.parsed)
        end = time.monotonic() + 10
        while not self.call(self.say_client, MockSay.Request(text=text, duration=1.2)).ok:
            if time.monotonic() > end:
                raise RuntimeError('/mock/say refused')
            self.wait(lambda: False if time.monotonic() < end else True, 0.3, 'retry')
        self.wait(lambda: len(self.parsed) > n, 60, 'intent for %r' % text)
        parsed = self.parsed[-1]
        print('  said %r -> %s%s' % (text, parsed['intent'].get('intent'),
                                      ' [%s]' % parsed['problem'] if parsed.get('problem') else ''),
              flush=True)
        end = time.monotonic() + settle
        self.wait(lambda: time.monotonic() > end, settle + 1, 'settle')
        return parsed

    def run_task(self, text, timeout=150):
        # A repeated phrase continues the task it answers, so a new status
        # event, not a new task id, shows that the manager took the command.
        old = self.status.event_id if self.status else ''
        parsed = self.say(text, settle=0.0)
        self.wait(lambda: self.status and self.status.event_id != old, 20, 'task for %r' % text)
        self.wait(lambda: self.status.state in TERMINAL, timeout, 'outcome of %r' % text)
        return parsed, self.status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--place', default='кухня')
    parser.add_argument('--log', default='/ws/logs/integration/voice_location_scenario.jsonl')
    parser.add_argument('--speech-mode', default='text',
                        help="label for the log: 'text' or 'audio', as the stack was started")
    parser.add_argument('--settle', type=float, default=60.0,
                        help='seconds to let SLAM map what the dock sees before the first phrase')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Scenario()
    ok = False
    try:
        node.wait(lambda: node.status is not None and node.gt is not None, 60, 'live stack')
        # On a map a few seconds old the furniture is not marked yet, the map
        # veto cannot drop it, and the first call ends in a request to repeat.
        ready = time.monotonic() + args.settle
        node.wait(lambda: time.monotonic() >= ready, args.settle + 5, 'map settle')
        node.call(node.forget, ForgetLocation.Request(name=args.place))
        taught = node.gt.pose
        tx, ty = taught.position.x, taught.position.y
        parsed = node.say("Запам'ятай: це %s" % args.place)
        assert parsed['intent']['intent'] == 'remember_location', parsed

        heading = yaw(taught.orientation)
        node.call(node.place, PlacePerson.Request(
            name='person', x=tx + 2.0 * math.cos(heading), y=ty + 2.0 * math.sin(heading),
            yaw=heading + math.pi), 60)
        _p, status = node.run_task('Роботе, до мене!')
        phrases = 1
        while status.state == 'WAITING_USER' and phrases < 3:
            print('  come here -> %s/%s, repeating the phrase' % (status.state, status.reason),
                  flush=True)
            _p, status = node.run_task('Роботе, до мене!')
            phrases += 1
        print('  come here -> %s/%s after %d phrase(s)' % (status.state, status.reason, phrases),
              flush=True)
        away = math.hypot(node.gt.pose.position.x - tx, node.gt.pose.position.y - ty)
        if away < 0.5:
            raise AssertionError('robot did not leave the taught place (%.2f m)' % away)
        node.call(node.place, PlacePerson.Request(name='person', x=50.0, y=50.0, yaw=0.0), 60)

        parsed, status = node.run_task('Відвези ліки на кухню' if args.place == 'кухня'
                                       else 'Їдь до %s' % args.place)
        error = math.hypot(node.gt.pose.position.x - tx, node.gt.pose.position.y - ty)
        turn = yaw(node.gt.pose.orientation) - heading
        turn = abs(math.atan2(math.sin(turn), math.cos(turn)))
        print('  go to %s -> %s/%s target=%r, %.2f m and %.0f deg from the taught pose '
              '(left it by %.2f m)' % (args.place, status.state, status.reason,
                                       status.target_label, error, math.degrees(turn), away),
              flush=True)
        ok = (status.state == 'ARRIVED' and error <= 0.25 and turn <= 0.25
              and parsed['intent']['intent'] == 'go_to_location')
        record = dict(time=datetime.now(timezone.utc).isoformat(timespec='seconds'),
                      place=args.place, speech_mode=args.speech_mode, come_here_phrases=phrases, state=status.state,
                      reason=status.reason, error_m=round(error, 3),
                      heading_error_deg=round(math.degrees(turn), 1), left_by_m=round(away, 2),
                      intent=parsed['intent'], ok=ok)
        log = Path(args.log)
        log.parent.mkdir(parents=True, exist_ok=True)
        with log.open('a', encoding='utf-8') as out:
            out.write(json.dumps(record, ensure_ascii=False) + '\n')
    except Exception as exc:  # noqa: BLE001
        print('scenario error: %s: %s' % (type(exc).__name__, exc), file=sys.stderr)
    finally:
        try:
            node.call(node.forget, ForgetLocation.Request(name=args.place))
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('PASS' if ok else 'FAIL', flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
