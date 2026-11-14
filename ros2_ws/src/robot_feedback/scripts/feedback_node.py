#!/usr/bin/env python3
"""ROS adapter for browser feedback. Network/TTS work runs on a separate loop."""
import asyncio
import concurrent.futures
import re
import threading
import uuid
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.task import Future
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import Bool, String
from robot_msgs.action import Say
from robot_msgs.msg import FastStop, TaskEvent, TaskStatus
from robot_msgs.srv import MockSay, TaskControl

from robot_feedback.core import FeedbackHub
from robot_feedback.event_log import EventLog
from robot_feedback.policy import control_message, typed_control
from robot_feedback.synthesis import PiperSynthesizer
from robot_feedback.web_app import create_app

LATCHED = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class FeedbackNode(Node):
    def __init__(self):
        super().__init__('robot_feedback')
        defaults = {
            'web_host': '0.0.0.0', 'web_port': 8080,
            'model_path': '/ws/models/tts/uk_UA-ukrainian_tts-medium.onnx',
            'speaker_id': 0, 'cache_dir': '/ws/models/tts/cache',
            'log_dir': '/ws/logs/feedback', 'synthesis_timeout': 12.0,
            'simulation_text': True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        self.group = ReentrantCallbackGroup()
        self.speaking_pub = self.create_publisher(Bool, '/tts/speaking', LATCHED)
        self.stop_pub = self.create_publisher(FastStop, '/fast_stop', 1)
        self.text_pub = self.create_publisher(String, '/voice_text', 10)
        self.control_client = self.create_client(TaskControl, '/task/control', callback_group=self.group)
        self.mock_client = self.create_client(MockSay, '/mock/say', callback_group=self.group)
        self.event_log = EventLog(self.p('log_dir'))
        synth = PiperSynthesizer(self.p('model_path'), self.p('cache_dir'),
                                self.p('speaker_id'), self.p('synthesis_timeout'))
        self.hub = FeedbackHub(synth, self.control, self.input_text,
                               speaking=self.publish_speaking, log=self.event_log)
        self.loop = None
        self.server = None
        self.ready = threading.Event()
        self.action_futures = {}
        self.thread = threading.Thread(target=self.run_web, name='feedback-web', daemon=True)
        self.thread.start()
        if not self.ready.wait(5.0):
            raise RuntimeError('Feedback web loop failed to start')
        self.create_subscription(TaskStatus, '/task/status', self.on_status, LATCHED)
        self.create_subscription(TaskEvent, '/task/events', self.on_event, 50)
        self.create_subscription(FastStop, '/fast_stop', self.on_fast_stop, 1)
        self.action = ActionServer(self, Say, '/tts/speak', execute_callback=self.execute_say,
                                   goal_callback=self.accept_say, cancel_callback=self.cancel_say,
                                   callback_group=self.group)
        self.get_logger().info('Feedback UI ready on port %s; audio requires browser opt-in' % self.p('web_port'))
        if self.event_log.error:
            self.get_logger().warn('Feedback log unavailable: %s' % self.event_log.error)

    def run_web(self):
        import uvicorn
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)

        async def serve():
            await self.hub.start()
            app = create_app(self.hub, Path(get_package_share_directory('robot_feedback')) / 'web')
            config = uvicorn.Config(app, host=self.p('web_host'), port=self.p('web_port'),
                                    log_level='warning', access_log=False, ws_max_size=8192,
                                    ws_ping_interval=10.0, ws_ping_timeout=10.0)
            self.server = uvicorn.Server(config)
            self.ready.set()
            try:
                await self.server.serve()
            finally:
                await self.hub.close()
        try:
            self.loop.run_until_complete(serve())
        except Exception as exc:
            self.get_logger().error('Feedback web server stopped: %s' % exc)
            self.publish_speaking(False)
        finally:
            self.loop.close()

    def submit(self, coroutine):
        if self.loop is None or self.loop.is_closed():
            coroutine.close()
            return None
        future = asyncio.run_coroutine_threadsafe(coroutine, self.loop)
        def log_failure(done):
            if not done.cancelled():
                try:
                    done.result()
                except Exception as exc:
                    self.get_logger().error('Feedback event failed: %s' % exc)
        future.add_done_callback(log_failure)
        return future

    def publish_speaking(self, value):
        try:
            self.speaking_pub.publish(Bool(data=bool(value)))
        except Exception:
            # Context shutdown must not keep a playback gate latched in this process.
            pass

    def on_status(self, msg):
        self.submit(self.hub.on_status(dict(message_to_ordereddict(msg))))

    def on_fast_stop(self, msg):
        if msg.engage:
            self.event_log('fast_stop_received', reason=msg.reason)
            self.submit(self.hub.flush('fast_stop'))

    def on_event(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        now = self.get_clock().now().nanoseconds / 1e9
        if stamp > 0 and now - stamp > self.hub.MAX_EVENT_AGE:
            self.event_log('expired_ros_event', event_id=msg.event_id, task_id=msg.task_id)
            return
        self.submit(self.hub.on_event(dict(message_to_ordereddict(msg))))

    async def service(self, client, request):
        if not client.service_is_ready():
            return None
        loop = asyncio.get_running_loop()
        result = loop.create_future()
        ros_future = client.call_async(request)
        def finish(source):
            def resolve():
                if result.done():
                    return
                try:
                    result.set_result(source.result())
                except Exception as exc:
                    result.set_exception(exc)
            if not loop.is_closed():
                loop.call_soon_threadsafe(resolve)
        ros_future.add_done_callback(finish)
        try:
            return await asyncio.wait_for(result, 3.0)
        except asyncio.TimeoutError:
            ros_future.cancel()
            return None

    async def control(self, command, task_id, request_id):
        if command == 'stop':
            msg = FastStop()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.engage = True
            msg.reason = 'ui_stop'
            self.stop_pub.publish(msg)
            self.event_log('stop_published', request_id=request_id, task_id=task_id)
            return {'accepted': True, 'detail': 'Зупинку надіслано.'}
        request = TaskControl.Request()
        request.command, request.task_id, request.request_id = command, task_id, request_id
        response = await self.service(self.control_client, request)
        if response is None:
            return {'accepted': False, 'detail': 'Керування завданням поки недоступне.'}
        self.event_log('control_response', command=command, accepted=response.accepted, detail=response.detail)
        return {'accepted': bool(response.accepted),
                'detail': control_message(command, response.accepted, response.detail)}

    async def input_text(self, text):
        # Typed stop does not wait for a mock utterance or a service round-trip.
        if re.search(r'\b(стоп|стій|зупинись|зупинися)\b', text.lower()):
            await self.hub.flush('typed_stop')
            return await self.control('stop', self.hub.status.get('task_id', ''), uuid.uuid4().hex)
        command = typed_control(text)
        if command:
            if command == 'cancel':
                await self.hub.flush('typed_cancel')
            return await self.control(command, self.hub.status.get('task_id', ''), uuid.uuid4().hex)
        if self.p('simulation_text'):
            request = MockSay.Request()
            request.text, request.duration = text, 1.2
            response = await self.service(self.mock_client, request)
            if response is not None:
                return {'accepted': bool(response.ok), 'detail': 'Імітаційну фразу передано.'}
            # A missing simulated speaker must not silently produce a fake successful DoA path.
            self.text_pub.publish(String(data=text))
            return {'accepted': True,
                    'detail': 'Передано текст. Акустичне моделювання поки недоступне.'}
        self.text_pub.publish(String(data=text))
        return {'accepted': True, 'detail': 'Текст передано.'}

    @staticmethod
    def action_id(handle):
        return bytes(handle.goal_id.uuid).hex()

    def accept_say(self, request):
        if request.priority not in (0, 1, 2) or len(request.text) > 500:
            return GoalResponse.REJECT
        if not request.text.strip() and not request.earcon:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_say(self, handle):
        self.submit(self.hub.cancel_request(self.action_id(handle)))
        future = self.action_futures.get(self.action_id(handle))
        if future:
            future.cancel()
        return CancelResponse.ACCEPT

    async def execute_say(self, handle):
        request_id = self.action_id(handle)
        if handle.is_cancel_requested:
            handle.canceled()
            return Say.Result(spoken=False, detail='action_canceled')
        request = handle.request
        outcome = Future(executor=self.executor)
        submitted = self.submit(self.hub.say(request.text, request.priority, request.earcon,
                                            request.task_id, request.event_id,
                                            request_id=request_id))
        if submitted is None:
            handle.abort()
            return Say.Result(spoken=False, detail='feedback_unavailable')
        self.action_futures[request_id] = submitted
        def complete(done):
            try:
                value = done.result()
            except concurrent.futures.CancelledError:
                value = {'spoken': False, 'detail': 'action_canceled'}
            except Exception:
                value = {'spoken': False, 'detail': 'feedback_error'}
            outcome.set_result(value)
        submitted.add_done_callback(complete)
        if handle.is_cancel_requested:
            submitted.cancel()
        try:
            value = await outcome
        finally:
            self.action_futures.pop(request_id, None)
        result = Say.Result(spoken=bool(value['spoken']), detail=value['detail'])
        if handle.is_cancel_requested:
            handle.canceled()
        elif result.spoken:
            handle.succeed()
        else:
            handle.abort()
        return result

    def stop_web(self):
        if self.loop and not self.loop.is_closed() and self.server:
            self.loop.call_soon_threadsafe(setattr, self.server, 'should_exit', True)
            self.thread.join(timeout=5.0)
        self.event_log.close()


def main():
    rclpy.init()
    node = FeedbackNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_web()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
