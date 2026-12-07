#!/usr/bin/env python3
"""Defence demo: one person talks to the robot, the robot acts (runs INSIDE the sim container).

    python3 demo_driver.py /ws/logs/demo/prep  --steps prepare        # off camera
    python3 demo_driver.py /ws/logs/demo/take1                        # the take itself

Off camera (`prepare`): the harness drives the robot into the kitchen under its own motion-gate lease,
teaches the place «кухня» through /locations/remember and returns to the start pose. This is what a user
does once after unpacking the robot; it also lets SLAM see the whole flat, as in the experiment series.

On camera, every phrase goes through /mock/say, i.e. the transcript path of the speech pipeline, and is
interpreted by whatever intent_mode the stack runs (the LLM with the validator when the keys are set).
The person stands in the living room from the first frame; the object memory is cleared before the take, so
the table has to be found, not recalled:

  1. «Запам'ятай: це вітальня»              - a named place at the start pose (location memory);
  2. «Роботе, під'їдь до мене, будь ласка»  - acoustic grounding on the speaker, repeated on request;
  3. «Знайди стіл на кухні»                 - RGB-D object search: look around, then the taught kitchen;
  4. «Повертайся у вітальню», then «Стоп»   - a named-place task interrupted by voice;
  5. «Не їдь на кухню»                      - a negated command: the validator keeps the robot still;
  6. «Їдь у гараж»                          - an unknown place: a question instead of an invented goal.

The script also acts as the web panel with sound on: it holds the audio lease of the feedback node over the
same WebSocket the browser uses, so the robot's replies are synthesised by Piper and "played" for their real
duration. Everything the video needs goes to <out>/events.jsonl with wall-clock time: phrases, parsed
intents, task states, the robot's replies with the name of the synthesised clip, and ground-truth poses.
Frames of the robot camera with the detector boxes (/objects/image) go to <out>/cam/<ms>.jpg.
"""
import argparse
import asyncio
import json
import math
import sys
import threading
import time
import uuid
from pathlib import Path

import cv2
import numpy as np
import rclpy
import websockets
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_msgs.msg import TaskStatus
from robot_msgs.srv import ForgetLocation, MockSay, MotionControl, PlacePerson, RememberLocation

DONE = {'ARRIVED', 'FAILED', 'CANCELED', 'FAULTED', 'WAITING_USER', 'STOPPED', 'IDLE'}
BASE = (-0.5, -1.8, 0.0)          # world pose the robot is spawned at
KITCHEN = (2.05, -0.45, 90.0)     # world pose of the taught place, as in the T3 series (robot_eval.objects)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Panel(threading.Thread):
    """Stands in for the browser panel with sound enabled."""

    def __init__(self, event, url='ws://localhost:8080/ws'):
        super().__init__(daemon=True)
        self.event, self.url = event, url
        self.done = threading.Event()
        self.ready = threading.Event()

    def run(self):
        asyncio.run(self.main())

    async def finish(self, ws, packet):
        await asyncio.sleep(float(packet.get('duration_s') or 0.0))
        await ws.send(json.dumps({'type': 'audio_ack', 'playback_id': packet['playback_id'], 'phase': 'ended'}))

    async def main(self):
        async with websockets.connect(self.url) as ws:
            await ws.send(json.dumps({'type': 'enable_audio'}))
            pinged, playing = 0.0, None
            while not self.done.is_set():
                if time.time() - pinged > 5:
                    await ws.send(json.dumps({'type': 'ping'}))
                    pinged = time.time()
                try:
                    packet = json.loads(await asyncio.wait_for(ws.recv(), 0.5))
                except asyncio.TimeoutError:
                    continue
                kind = packet.get('type')
                if kind == 'audio_lease':
                    self.ready.set()
                elif kind == 'feedback':
                    self.event('robot', text=packet.get('text'), about=packet.get('kind'),
                               event_id=packet.get('event_id'))
                elif kind == 'audio_play':
                    self.event('audio', file=packet['url'].rsplit('/', 1)[-1],
                               duration=packet.get('duration_s'), event_id=packet.get('event_id'))
                    await ws.send(json.dumps({'type': 'audio_ack', 'playback_id': packet['playback_id'],
                                              'phase': 'started'}))
                    playing = asyncio.create_task(self.finish(ws, packet))
                elif kind == 'audio_stop':
                    if playing and not playing.done():
                        playing.cancel()
                        self.event('audio_stop', reason=packet.get('reason'))
            await ws.send(json.dumps({'type': 'disable_audio'}))


class Demo(Node):
    def __init__(self, out):
        super().__init__('defence_demo', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.out = Path(out)
        (self.out / 'cam').mkdir(parents=True, exist_ok=True)
        self.log = (self.out / 'events.jsonl').open('a', encoding='utf-8')
        self.lock = threading.Lock()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status = self.gt = self.offset = None
        self.parsed = []
        self.last_state = None
        self.last_pose_log = 0.0
        self.create_subscription(TaskStatus, '/task/status', self.on_status, latched)
        self.create_subscription(PoseStamped, '/gt/robot_pose', self.on_pose, 10)
        self.create_subscription(TransformStamped, '/gt/map_offset',
                                 lambda m: setattr(self, 'offset', m), 10)
        self.create_subscription(String, '/intent/parsed', self.on_parsed, 10)
        self.create_subscription(Image, '/objects/image', self.on_image, qos_profile_sensor_data)
        self.say_client = self.create_client(MockSay, '/mock/say')
        self.place = self.create_client(PlacePerson, '/mock/place_person')
        self.forget = self.create_client(ForgetLocation, '/locations/forget')
        self.remember = self.create_client(RememberLocation, '/locations/remember')
        self.motion = self.create_client(MotionControl, '/motion/control')
        self.reset_objects = self.create_client(Trigger, '/objects/reset')
        self.heartbeat = self.create_publisher(String, '/motion/heartbeat', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def event(self, kind, **data):
        record = dict(t=round(time.time(), 3), kind=kind, **data)
        with self.lock:
            self.log.write(json.dumps(record, ensure_ascii=False) + '\n')
            self.log.flush()
        if kind != 'pose':
            print('  %-7s %s' % (kind, json.dumps(data, ensure_ascii=False)), flush=True)

    def on_status(self, msg):
        self.status = msg
        key = (msg.state, msg.reason, msg.target_label)
        if key != self.last_state:
            self.last_state = key
            self.event('state', state=msg.state, reason=msg.reason, target=msg.target_label)

    def on_pose(self, msg):
        self.gt = msg
        now = time.time()
        if now - self.last_pose_log >= 0.1:
            self.last_pose_log = now
            p = msg.pose.position
            self.event('pose', x=round(p.x, 3), y=round(p.y, 3), yaw=round(yaw_of(msg.pose.orientation), 3))

    def on_parsed(self, msg):
        data = json.loads(msg.data)
        self.parsed.append(data)
        self.event('intent', intent=data.get('intent'), problem=data.get('problem'), text=data.get('text'))

    def on_image(self, msg):
        if msg.encoding != 'bgr8':
            return
        frame = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, 3)
        cv2.imwrite(str(self.out / 'cam' / ('%d.jpg' % int(time.time() * 1000))), frame,
                    [cv2.IMWRITE_JPEG_QUALITY, 90])

    def wait(self, pred, timeout, label, each=None):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if each:
                each()
            if pred():
                return True
        self.event('timeout', label=label)
        return False

    def pause(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, request, timeout=30):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('service unavailable: %s' % client.srv_name)
        future = client.call_async(request)
        self.wait(future.done, timeout, client.srv_name)
        return future.result()

    def xy(self):
        p = self.gt.pose.position
        return p.x, p.y

    # -- harness motion, off camera -------------------------------------------------

    def to_map(self, x, y, yaw):
        t = self.offset.transform
        a = yaw_of(t.rotation)
        c, s = math.cos(a), math.sin(a)
        return c * x - s * y + t.translation.x, s * x + c * y + t.translation.y, yaw + a

    def drive_to(self, world, tolerance=0.25, attempts=3):
        x, y, yaw_deg = world
        if not self.nav.wait_for_server(timeout_sec=60):    # a fresh node may not have discovered Nav2 yet
            raise RuntimeError('navigate_to_pose is not available')
        for _ in range(attempts):
            if math.hypot(self.xy()[0] - x, self.xy()[1] - y) <= tolerance:
                return True
            mx, my, myaw = self.to_map(x, y, math.radians(yaw_deg))
            token = 'demo-' + uuid.uuid4().hex[:12]
            if not self.call(self.motion, MotionControl.Request(mode='AUTO', token=token)).accepted:
                raise RuntimeError('motion gate refused the harness lease')
            beat = [0.0]

            def heartbeat():
                if time.monotonic() - beat[0] >= 0.1:
                    self.heartbeat.publish(String(data=token))
                    beat[0] = time.monotonic()

            try:
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = 'map'
                goal.pose.header.stamp = self.get_clock().now().to_msg()
                goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
                goal.pose.pose.orientation.z = math.sin(myaw / 2.0)
                goal.pose.pose.orientation.w = math.cos(myaw / 2.0)
                sent = self.nav.send_goal_async(goal)
                self.wait(sent.done, 30, 'harness goal response', each=heartbeat)
                handle = sent.result()
                if handle is None or not handle.accepted:
                    raise RuntimeError('harness goal rejected')
                result = handle.get_result_async()
                self.wait(result.done, 150, 'harness goal result', each=heartbeat)
            finally:
                self.call(self.motion, MotionControl.Request(mode='STOPPED', token=''))
            self.pause(2.0)
        return math.hypot(self.xy()[0] - x, self.xy()[1] - y) <= tolerance

    def prepare(self):
        for name in ('кухня', 'вітальня', 'база'):
            self.call(self.forget, ForgetLocation.Request(name=name))
        if not self.drive_to(KITCHEN):
            raise RuntimeError('could not reach the kitchen')
        r = self.call(self.remember, RememberLocation.Request(
            name='кухня', overwrite=True, raw_utterance="Запам'ятай: це кухня"))
        self.event('taught', name='кухня', result=int(r.result), message=r.message)
        if not self.drive_to(BASE, tolerance=0.15):
            raise RuntimeError('could not return to the start pose')
        self.event('prepared', x=round(self.xy()[0], 2), y=round(self.xy()[1], 2),
                   yaw=round(yaw_of(self.gt.pose.orientation), 2))

    # -- the dialogue ---------------------------------------------------------------

    def say(self, text, wait_intent=60):
        n = len(self.parsed)
        end = time.monotonic() + 15
        while True:
            self.event('say', text=text)
            if self.call(self.say_client, MockSay.Request(text=text, duration=1.2)).ok:
                break
            self.event('say_refused', text=text)
            if time.monotonic() > end:
                raise RuntimeError('/mock/say refused')
            self.pause(1.0)
        self.wait(lambda: len(self.parsed) > n, wait_intent, 'intent for %r' % text)
        return self.parsed[-1] if len(self.parsed) > n else None

    def run_task(self, text, timeout=150):
        old = self.status.event_id if self.status else ''
        self.say(text)
        self.wait(lambda: self.status and self.status.event_id != old, 20, 'task for %r' % text)
        self.wait(lambda: self.status.state in DONE and self.status.event_id != old, timeout,
                  'outcome of %r' % text)
        return self.status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out')
    parser.add_argument('--person', default='-1.2,-0.2', help='world x,y of the person')
    parser.add_argument('--steps', default='teach,come,find,return,negation,unknown')
    parser.add_argument('--find', default='Знайди стіл на кухні', help='the object command')
    parser.add_argument('--keep-objects', action='store_true', help='do not clear the object memory')
    parser.add_argument('--lead', type=float, default=4.0, help='quiet seconds before the first phrase')
    parser.add_argument('--settle', type=float, default=10.0, help='seconds the person stands before the take starts')
    args = parser.parse_args()
    steps = args.steps.split(',')
    rclpy.init(args=[])
    node = Demo(args.out)
    panel = Panel(node.event)
    code = 0
    try:
        node.wait(lambda: node.status is not None and node.gt is not None and node.offset is not None,
                  60, 'live stack')
        node.call(node.place, PlacePerson.Request(name='person', x=50.0, y=50.0, yaw=0.0), 60)
        if 'prepare' in steps:
            node.prepare()
        if set(steps) - {'prepare'}:
            px, py = (float(v) for v in args.person.split(','))
            rx, ry = node.xy()
            node.call(node.place, PlacePerson.Request(
                name='person', x=px, y=py, yaw=math.atan2(ry - py, rx - px)), 60)
            node.event('person', x=px, y=py)
            if not args.keep_objects:
                r = node.call(node.reset_objects, Trigger.Request())
                node.event('objects_reset', ok=bool(r.success))
            node.pause(args.settle)
            panel.start()
            panel.ready.wait(10)
            node.event('start', steps=steps)
            node.pause(args.lead)

        if 'teach' in steps:
            node.say("Запам'ятай: це вітальня")
            node.pause(6.0)

        if 'come' in steps:
            status = node.run_task("Роботе, під'їдь до мене, будь ласка")
            phrases = 1
            while status.state == 'WAITING_USER' and phrases < 3:
                node.pause(5.0)
                status = node.run_task('Роботе, до мене!')
                phrases += 1
            node.event('result', step='come', state=status.state, reason=status.reason, phrases=phrases)
            node.pause(6.0)

        if 'find' in steps:
            status = node.run_task(args.find, timeout=240)
            node.event('result', step='find', state=status.state, reason=status.reason)
            node.pause(6.0)

        if 'return' in steps:
            x0, y0 = node.xy()
            old = node.status.event_id
            node.say('Повертайся у вітальню')
            node.wait(lambda: node.status.event_id != old, 20, 'return task')
            moved = node.wait(lambda: math.hypot(node.xy()[0] - x0, node.xy()[1] - y0) > 1.0
                              or node.status.state in ('ARRIVED', 'FAILED', 'WAITING_USER'), 60, 'moving back')
            if moved and node.status.state not in ('ARRIVED', 'FAILED', 'WAITING_USER'):
                old = node.status.event_id
                node.say('Стоп')
                node.wait(lambda: node.status.event_id != old and node.status.state in DONE, 20, 'stopped')
            node.event('result', step='return', state=node.status.state, reason=node.status.reason)
            node.pause(7.0)

        if 'negation' in steps:
            x0, y0 = node.xy()
            node.say('Не їдь на кухню')
            node.pause(9.0)
            node.event('result', step='negation', state=node.status.state,
                       moved=round(math.hypot(node.xy()[0] - x0, node.xy()[1] - y0), 3))

        if 'unknown' in steps:
            x0, y0 = node.xy()
            node.pause(2.0)
            node.say('Їдь у гараж')
            node.pause(10.0)
            node.event('result', step='unknown', state=node.status.state, reason=node.status.reason,
                       moved=round(math.hypot(node.xy()[0] - x0, node.xy()[1] - y0), 3))

        node.pause(2.0)
        node.event('end')
    except Exception as exc:  # noqa: BLE001
        node.event('error', error='%s: %s' % (type(exc).__name__, exc))
        code = 1
    finally:
        panel.done.set()
        if panel.is_alive():
            panel.join(3)
        (Path(args.out) / 'stop').touch()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
