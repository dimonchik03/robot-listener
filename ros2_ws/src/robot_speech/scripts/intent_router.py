#!/usr/bin/env python3
"""Turn recognized text into exactly one validated action.

Two inputs, one code path: /voice_text (typed) and /speech/transcript (ASR on
hardware and in audio simulation, mock text otherwise) both call route().

Tier 0 is the word «стоп» and its synonyms: checked by the grammar on the raw
string BEFORE any interpreter and published straight to /fast_stop. It never
waits for the cloud and is identical in every mode, so it is a safety
invariant, not part of the comparison. A stop worded otherwise («Почекай, не
їдь») reaches /fast_stop too once the interpreter returns intent 'stop' - late
by the interpretation time, but never dropped (it was, until 2026-11-30).

Parameter intent_mode (comparison A1, docs/baseline-comparison-plan.md):
  grammar   frozen regex grammar (baseline B0)
  llm       OpenAI structured output + validator (S*); grammar fallback when
            the cloud fails, logged as such
  llm_raw   LLM without the validator - evaluation only
  auto      llm when OPENAI_API_KEY is set, grammar otherwise (default)
Both interpreters produce robot_speech.intents' common schema, so everything
after this point is identical for both.
"""

import json
import os
import sys
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

from robot_msgs.action import Say
from robot_msgs.msg import ComeHereIntent, FastStop, TaskEvent, TaskRequest, TaskStatus, Transcript
from robot_msgs.srv import ForgetLocation, ListLocations, RememberLocation, TaskControl
from robot_speech.grammar import parse
from robot_speech.intents import from_grammar, validate
from robot_speech.llm_interpreter import DEFAULT_MODEL, LlmInterpreter

LATCHED = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
MODES = ('grammar', 'llm', 'llm_raw', 'auto')
CONTROLS = ('cancel', 'retry', 'status', 'repeat', 'where')

PROBLEM_TEXT = {
    'unknown_location': 'Не знаю місця «%s». Коли я буду там, скажіть: запам’ятай, це %s.',
    'missing_location': 'Назвіть, будь ласка, місце.',
    'unknown_object': 'Цей предмет я поки не шукаю. Можу знайти стіл, стілець, диван або крісло.',
    'unknown_intent': 'Не зрозумів команду. Повторіть, будь ласка.',
    'interpreter_error': 'Не розібрав команду. Повторіть, будь ласка.',
}


class IntentRouter(Node):
    def __init__(self):
        super().__init__('intent_router')
        self.declare_parameter('intent_mode', 'auto')
        self.declare_parameter('llm_model', DEFAULT_MODEL)
        self.declare_parameter('llm_cache_dir', '/ws/models/llm_cache')
        self.declare_parameter('log_dir', '/ws/logs/speech')
        self.episode_active = False
        self.task_id = ''
        self.task_state = 'IDLE'
        self.task_reason = ''
        self.speaking = False
        self.locations = []
        self.last_question = None
        self.lock = threading.Lock()
        self.llm = LlmInterpreter(model=self.get_parameter('llm_model').value,
                                  cache_dir=self.get_parameter('llm_cache_dir').value)
        self.log_dir = self.get_parameter('log_dir').value
        self.pool = ThreadPoolExecutor(max_workers=1)

        self.control = self.create_client(TaskControl, '/task/control')
        self.list_client = self.create_client(ListLocations, '/locations/list')
        self.remember_client = self.create_client(RememberLocation, '/locations/remember')
        self.forget_client = self.create_client(ForgetLocation, '/locations/forget')
        self.say_client = ActionClient(self, Say, '/tts/speak')

        self.come_here_pub = self.create_publisher(ComeHereIntent, '/intent/come_here', 5)
        self.task_pub = self.create_publisher(TaskRequest, '/intent/task', 5)
        self.intent_pub = self.create_publisher(String, '/intent/parsed', 10)
        # Volatile on purpose: a latched stop replayed to a node that starts
        # mid-mission would be a hazard, not a safety feature.
        self.stop_pub = self.create_publisher(FastStop, '/fast_stop', 1)

        self.create_subscription(String, '/voice_text', self.on_voice_text, 10)
        self.create_subscription(Transcript, '/speech/transcript', self.on_transcript, 10)
        self.create_subscription(TaskStatus, '/task/status', self.on_status, LATCHED)
        self.create_subscription(TaskEvent, '/task/events', self.on_event, 30)
        self.create_subscription(Bool, '/tts/speaking',
                                 lambda m: setattr(self, 'speaking', m.data), LATCHED)
        self.create_subscription(Bool, '/come_here/active',
                                 lambda m: setattr(self, 'episode_active', m.data), LATCHED)
        self.create_timer(3.0, self.refresh_locations)
        self.get_logger().info('intent router ready (mode %s, llm %s)' % (
            self.mode(), 'available' if self.llm.available() else 'unavailable'))

    # -- state ------------------------------------------------------------------

    def mode(self):
        mode = str(self.get_parameter('intent_mode').value)
        if mode not in MODES:
            mode = 'grammar'
        if mode == 'auto':
            return 'llm' if self.llm.available() else 'grammar'
        return mode

    def on_status(self, msg):
        self.task_id, self.task_state, self.task_reason = msg.task_id, msg.state, msg.reason

    def on_event(self, msg):
        if msg.kind == 'clarify':
            self.last_question = 'Скажіть, будь ласка: тут або до мене.'

    def refresh_locations(self):
        if not self.list_client.service_is_ready():
            return
        future = self.list_client.call_async(ListLocations.Request())
        future.add_done_callback(
            lambda f: setattr(self, 'locations', list(f.result().names)) if f.result() else None)

    # -- inputs -----------------------------------------------------------------

    def on_voice_text(self, msg):
        now = self.get_clock().now().to_msg()
        self.route(msg.data, now, now)

    def on_transcript(self, msg):
        # Typed controls remain available; acoustic self-speech cannot start a task.
        if self.speaking and not self.is_stop(msg.text):
            return
        self.route(msg.text, msg.t_start, msg.t_end)

    # NB: not called `handle` - rclpy.Node.handle is the rcl node handle and is
    # entered as a context manager inside Node.__init__, so shadowing it makes
    # construction fail with a confusing TypeError.
    def route(self, text, t_start, t_end):
        if self.is_stop(text):
            self.fast_stop(t_end, 'kws_stop')
            self.publish_parsed(text, {'intent': 'stop', 'source': 'tier0'}, None, {})
            self.get_logger().warn('FAST STOP')
            return
        # Interpretation may take seconds (cloud): never on the executor thread.
        self.pool.submit(self.interpret_and_dispatch, text, t_start, t_end)

    def fast_stop(self, t_end, reason):
        stop = FastStop()
        # header.stamp is the keyword OFFSET: measuring from onset is
        # physically impossible, the word itself lasts 300-400 ms.
        stop.header.stamp = t_end
        stop.engage = True
        stop.reason = reason
        self.stop_pub.publish(stop)

    @staticmethod
    def is_stop(text):
        result = parse(text)
        return result is not None and result['intent'] == 'stop'

    # -- interpretation ---------------------------------------------------------

    def interpret(self, text):
        mode = self.mode()
        meta = {'mode': mode}
        started = time.monotonic()
        if mode == 'grammar':
            intent = from_grammar(parse(text, episode_active=self.episode_active))
        else:
            state = '%s %s' % (self.task_state, self.task_reason)
            intent, llm_meta = self.llm.interpret(text, self.locations, state.strip(),
                                                  self.last_question)
            meta.update(llm=llm_meta)
            if llm_meta['error']:
                self.get_logger().warn('LLM failed (%s); grammar fallback' % llm_meta['error'])
                intent = from_grammar(parse(text, episode_active=self.episode_active))
                meta['fallback'] = 'grammar'
        meta['interpret_s'] = round(time.monotonic() - started, 3)
        if mode == 'llm_raw':
            return intent, None, meta
        intent, problem = validate(intent, self.locations)
        return intent, problem, meta

    def interpret_and_dispatch(self, text, t_start, t_end):
        try:
            intent, problem, meta = self.interpret(text)
            self.publish_parsed(text, intent, problem, meta)
            self.dispatch(text, intent, problem, t_start, t_end)
        except Exception as exc:  # noqa: BLE001 - a bad utterance must not kill the router
            self.get_logger().error('routing failed for %r: %s' % (text, exc))
            self.say(PROBLEM_TEXT['interpreter_error'])

    def dispatch(self, text, intent, problem, t_start, t_end):
        kind = intent['intent']
        if problem:
            spoken = intent.get('location') or ''
            template = PROBLEM_TEXT.get(problem, PROBLEM_TEXT['unknown_intent'])
            self.say(template % (spoken, spoken) if '%s' in template else template)
            return
        if kind == 'stop':
            # Tier 0 missed the wording, the interpreter did not: stop anyway.
            # Without this branch the A1 frame counted as correct while the
            # robot kept driving.
            self.fast_stop(t_end, 'interpreted_stop')
            self.get_logger().warn('FAST STOP (interpreted: %r)' % text)
        elif kind in CONTROLS:
            self.task_control(kind)
        elif kind == 'come_here':
            msg = ComeHereIntent()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.t_start, msg.t_end = t_start, t_end
            msg.transcript = text
            msg.is_refinement = self.episode_active
            self.come_here_pub.publish(msg)
            self.last_question = None
        elif kind in ('go_to_location', 'find_object'):
            msg = TaskRequest()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.kind = kind
            msg.target = (intent.get('location') if kind == 'go_to_location'
                          else intent.get('object_class')) or ''
            msg.qualifier = intent.get('qualifier') or ''
            msg.transcript = text
            msg.t_start, msg.t_end = t_start, t_end
            msg.source = intent.get('source', '')
            self.task_pub.publish(msg)
            self.last_question = None
        elif kind == 'remember_location':
            self.remember(intent['location'], text)
        elif kind == 'forget_location':
            self.forget(intent['location'])
        elif kind == 'list_locations':
            known = ', '.join(self.locations) if self.locations else 'поки жодного місця'
            self.say('Я знаю: %s.' % known)
        elif kind == 'clarify':
            question = intent.get('clarification_question') or 'Уточніть, будь ласка.'
            self.last_question = question
            self.say(question)
        else:
            self.get_logger().info('no action for %r (%s)' % (text, kind))

    # -- effects ----------------------------------------------------------------

    def task_control(self, command):
        if not self.control.service_is_ready():
            self.get_logger().warn('task control unavailable')
            return
        request = TaskControl.Request()
        request.task_id = self.task_id
        request.request_id = str(uuid.uuid4())
        request.command = command
        self.control.call_async(request)

    def remember(self, name, utterance):
        if not self.remember_client.service_is_ready():
            self.say('Пам’ять місць зараз недоступна.')
            return
        request = RememberLocation.Request(name=name, overwrite=False, raw_utterance=utterance)
        future = self.remember_client.call_async(request)
        future.add_done_callback(lambda f: self.after_memory(f))

    def forget(self, name):
        if not self.forget_client.service_is_ready():
            self.say('Пам’ять місць зараз недоступна.')
            return
        future = self.forget_client.call_async(ForgetLocation.Request(name=name))
        future.add_done_callback(lambda f: self.after_memory(f))

    def after_memory(self, future):
        result = future.result()
        if result is not None and result.message:
            self.say(result.message)
        self.refresh_locations()

    def say(self, text):
        if not text or not self.say_client.server_is_ready():
            self.get_logger().info('robot would say: %s' % text)
            return
        goal = Say.Goal(text=text, priority=Say.Goal.PRIORITY_INFO, earcon=False,
                        task_id=self.task_id, event_id=uuid.uuid4().hex)
        self.say_client.send_goal_async(goal)

    def publish_parsed(self, text, intent, problem, meta):
        record = {'text': text, 'intent': intent, 'problem': problem, 'meta': meta,
                  'locations': list(self.locations)}
        self.intent_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            with self.lock, open(os.path.join(self.log_dir, 'intents.jsonl'), 'a',
                                 encoding='utf-8') as f:
                f.write(json.dumps(dict(record, wall=time.time()), ensure_ascii=False) + '\n')
        except OSError:
            pass


def main():
    rclpy.init()
    node = IntentRouter()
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
