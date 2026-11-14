"""Single-loop feedback arbiter: snapshots never replay speech on reconnect."""
import asyncio
import contextlib
import math
import time
import uuid
from collections import OrderedDict, deque
from dataclasses import dataclass, field

from .policy import TERMINAL_STATES, announcement, norm, status_text


def json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    return value


@dataclass
class Client:
    client_id: str
    queue: asyncio.Queue = field(default_factory=lambda: asyncio.Queue(maxsize=64))
    seen_at: float = 0.0


@dataclass
class Speech:
    request_id: str
    event_id: str
    task_id: str
    attempt_id: int
    text: str
    priority: int
    earcon: bool
    created: float
    future: asyncio.Future
    generation: int = 0
    playback_id: str = ''
    owner: str = ''
    phase: str = 'queued'
    deadline: float = 0.0
    duration: float = 0.0


class FeedbackHub:
    START_TIMEOUT = 2.0
    COMPLETION_GRACE = 2.0
    LEASE_TIMEOUT = 15.0
    MAX_EVENT_AGE = 10.0
    MAX_QUEUE = 8

    def __init__(self, synthesizer, control, text_input, speaking=lambda value: None,
                 log=lambda kind, **fields: None, clock=time.monotonic):
        self.synth = synthesizer
        self.control = control
        self.text_input = text_input
        self.publish_speaking = speaking
        self.log = log
        self.clock = clock
        self.clients = {}
        self.owner = ''
        self.status = {'task_id': '', 'attempt_id': 0, 'state': 'IDLE',
                       'available_actions': [], 'reason': '', 'target_label': ''}
        self.have_status = False
        self.history = deque(maxlen=60)
        self.last_phrase = ''
        self.retired = deque(maxlen=128)
        self.seen_events = OrderedDict()
        self.seen_speech = OrderedDict()
        self.automatic = OrderedDict()
        self.queue = []
        self.current = None
        self.runner = None
        self.wake = asyncio.Event()
        self.workers = []
        self.speaking = False
        self.closed = False
        self.generation = 0
        self.last_status_log_at = float('-inf')
        self.last_status_log_key = None

    async def start(self):
        self.workers = [asyncio.create_task(self._worker()), asyncio.create_task(self._watchdog())]
        self.publish_speaking(False)

    async def close(self):
        self.closed = True
        await self.flush('shutdown')
        for task in self.workers:
            task.cancel()
        await asyncio.gather(*self.workers, return_exceptions=True)
        for client_id in list(self.clients):
            await self.disconnect(client_id)

    @staticmethod
    def _remember(mapping, key, value=True, limit=1024):
        if key in mapping:
            return False
        mapping[key] = value
        while len(mapping) > limit:
            mapping.popitem(last=False)
        return True

    def _emit(self, client_id, packet):
        client = self.clients.get(client_id)
        if client is None:
            return
        try:
            client.queue.put_nowait(packet)
        except asyncio.QueueFull:
            # A stalled tab cannot retain the audio lease or accumulate old playback.
            asyncio.create_task(self.disconnect(client_id))

    def broadcast(self, packet):
        for client_id in list(self.clients):
            self._emit(client_id, packet)

    async def connect(self):
        client = Client(uuid.uuid4().hex, seen_at=self.clock())
        self.clients[client.client_id] = client
        self._emit(client.client_id, {'type': 'snapshot', 'client_id': client.client_id,
                                     'status': self.status, 'history': list(self.history),
                                     'audio_owner': self.owner, 'health': self.synth.health()})
        self.log('client_connected', client_id=client.client_id)
        return client

    async def disconnect(self, client_id):
        client = self.clients.pop(client_id, None)
        if client is None:
            return
        if self.owner == client_id:
            self.owner = ''
            await self.flush('client_disconnected')
            self.broadcast({'type': 'audio_lease', 'owner': ''})
        with contextlib.suppress(asyncio.QueueFull):
            client.queue.put_nowait({'type': 'disconnect'})
        self.log('client_disconnected', client_id=client_id)

    async def enable_audio(self, client_id):
        if self.owner and self.owner != client_id:
            self._emit(client_id, {'type': 'notice', 'text': 'Звук уже відтворюється в іншій вкладці.'})
            return False
        if client_id not in self.clients:
            return False
        if not self.owner:
            # Any queued feedback belongs to the earlier text-only session.
            await self.flush('new_audio_session')
        self.owner = client_id
        self.clients[client_id].seen_at = self.clock()
        self.broadcast({'type': 'audio_lease', 'owner': self.owner})
        self.log('audio_enabled', client_id=client_id)
        return True

    async def on_status(self, status):
        status = json_safe(dict(status))
        task_id = str(status.get('task_id') or '')
        attempt = int(status.get('attempt_id') or 0)
        current_task = self.status.get('task_id', '')
        if task_id and task_id != current_task and task_id in self.retired:
            self.log('stale_status_discarded', task_id=task_id)
            return
        if task_id == current_task and attempt < int(self.status.get('attempt_id') or 0):
            return
        if task_id != current_task or attempt != int(self.status.get('attempt_id') or 0):
            if current_task and task_id != current_task:
                self.retired.append(current_task)
            await self.flush('task_context_changed')
        self.status = status
        self.have_status = True
        log_key = (task_id, attempt, norm(status.get('state')), norm(status.get('reason')))
        if log_key != self.last_status_log_key or self.clock() - self.last_status_log_at >= 1.0:
            self.log('task_status', task_id=task_id, attempt_id=attempt,
                     state=status.get('state'), reason=status.get('reason'),
                     active_elapsed=status.get('active_elapsed'),
                     wait_remaining=status.get('wait_remaining'),
                     distance_remaining=status.get('distance_remaining'),
                     sim_stamp=status.get('header', {}).get('stamp'), snapshot=status)
            self.last_status_log_key = log_key
            self.last_status_log_at = self.clock()
        self.broadcast({'type': 'status', 'status': status})

    async def on_event(self, event):
        event = dict(event)
        event_id = str(event.get('event_id') or '')
        if not event_id or not self._remember(self.seen_events, event_id):
            return
        kind, state = norm(event.get('kind')), norm(event.get('state'))
        task_id = str(event.get('task_id') or '')
        current_task = self.status.get('task_id', '')
        attempt = int(event.get('attempt_id') or 0)
        if task_id in self.retired:
            self.log('stale_event_discarded', event_id=event_id, task_id=task_id)
            return
        if task_id != current_task:
            if kind != 'accepted' and self.have_status:
                self.log('other_task_event_discarded', event_id=event_id, task_id=task_id)
                return
            if current_task:
                self.retired.append(current_task)
            await self.flush('new_task_event')
            self.status = {**self.status, 'task_id': task_id, 'attempt_id': attempt,
                           'state': event.get('state', 'LOCATING'), 'reason': event.get('reason', '')}
        elif attempt < int(self.status.get('attempt_id') or 0):
            return
        elif attempt > int(self.status.get('attempt_id') or 0):
            await self.flush('new_attempt')
            self.status = {**self.status, 'attempt_id': attempt, 'state': event.get('state', '')}
        if (norm(self.status.get('state')) in TERMINAL_STATES
                and kind in ('accepted', 'navigating', 'recovering', 'clarify')
                and state not in TERMINAL_STATES):
            self.log('outdated_transition_discarded', event_id=event_id, task_id=task_id)
            return
        self.log('task_event_received', event=event, event_id=event_id, task_id=task_id)
        # Recovery feedback is transition-based, not a repeated progress announcement.
        # Explicit status/repeat requests always have their own event_id and are not coalesced.
        key = (task_id, attempt, kind, norm(event.get('reason')))
        auto = kind not in ('status', 'repeat', 'where', 'stopping', 'stopped')
        if auto and not self._remember(self.automatic, key):
            return
        decision = announcement(event, self.status, self.last_phrase)
        if decision is None:
            return
        if kind not in ('status', 'repeat'):
            self.last_phrase = decision.text
        item = {'event_id': event_id, 'task_id': task_id, 'kind': kind,
                'text': decision.text, 'backend_monotonic_s': self.clock()}
        self.history.append(item)
        self.broadcast({'type': 'feedback', **item})
        if kind in ('arrived', 'failed', 'fault', 'stopped', 'stopping'):
            await self.flush('terminal_or_safety_event')
        asyncio.create_task(self.say(decision.text, decision.priority, task_id=task_id,
                                     event_id=event_id, attempt_id=attempt, show_text=False,
                                     expected_generation=self.generation))

    async def say(self, text, priority=1, earcon=False, task_id='', event_id='',
                  request_id='', attempt_id=None, show_text=True, expected_generation=None):
        if expected_generation is not None and expected_generation != self.generation:
            return {'spoken': False, 'detail': 'superseded_event'}
        request_id = request_id or uuid.uuid4().hex
        event_id = event_id or request_id
        if not text.strip() and not earcon:
            return {'spoken': False, 'detail': 'empty_text'}
        if len(text) > 500 or priority not in (0, 1, 2):
            return {'spoken': False, 'detail': 'invalid_speech_request'}
        if not self._remember(self.seen_speech, event_id):
            return {'spoken': False, 'detail': 'duplicate_event'}
        if task_id and task_id != self.status.get('task_id'):
            return {'spoken': False, 'detail': 'stale_task'}
        if priority == 0:
            await self.flush('safety_preemption')
        if show_text:
            item = {'event_id': event_id, 'task_id': task_id, 'kind': 'speech', 'text': text,
                    'backend_monotonic_s': self.clock()}
            self.history.append(item)
            self.broadcast({'type': 'feedback', **item})
            self.last_phrase = text
        if not self.owner:
            self.log('speech_text_only', event_id=event_id, task_id=task_id, reason='no_audio_listener')
            return {'spoken': False, 'detail': 'no_audio_listener'}
        if len(self.queue) >= self.MAX_QUEUE:
            self.log('speech_text_only', event_id=event_id, reason='queue_full')
            return {'spoken': False, 'detail': 'queue_full'}
        job = Speech(request_id, event_id, task_id,
                     int(self.status.get('attempt_id') or 0) if attempt_id is None else attempt_id,
                     text, priority, earcon, self.clock(), asyncio.get_running_loop().create_future(),
                     generation=self.generation)
        self.queue.append(job)
        self.queue.sort(key=lambda entry: (entry.priority, entry.created))
        self.log('speech_queued', event_id=event_id, request_id=request_id, task_id=task_id)
        self.wake.set()
        try:
            return await asyncio.shield(job.future)
        except asyncio.CancelledError:
            await self.cancel_request(request_id)
            raise

    def _set_speaking(self, value):
        if self.speaking != value:
            self.speaking = value
            self.publish_speaking(value)
            self.broadcast({'type': 'speaking', 'value': value})

    def _finish(self, job, spoken, detail):
        if job.future.done():
            return
        job.future.set_result({'spoken': spoken, 'detail': detail})
        self.log('speech_result', event_id=job.event_id, request_id=job.request_id,
                 task_id=job.task_id, playback_id=job.playback_id, spoken=spoken, detail=detail,
                 delivery_only=True, elapsed_s=self.clock() - job.created)

    async def cancel_request(self, request_id):
        for job in list(self.queue):
            if job.request_id == request_id:
                self.queue.remove(job)
                self._finish(job, False, 'action_canceled')
        if self.current and self.current.request_id == request_id:
            await self._interrupt_current('action_canceled')

    async def _interrupt_current(self, reason):
        if self.current:
            job = self.current
            self._emit(job.owner or self.owner, {'type': 'audio_stop', 'playback_id': job.playback_id,
                                                'reason': reason})
            self._finish(job, False, reason)
            if self.runner and not self.runner.done():
                self.runner.cancel()
        self._set_speaking(False)

    async def flush(self, reason):
        # Invalidate deferred on_event -> say coroutines as well as enqueued jobs.
        self.generation += 1
        for job in self.queue:
            self._finish(job, False, reason)
        self.queue.clear()
        await self._interrupt_current(reason)
        self.broadcast({'type': 'audio_stop', 'reason': reason})

    def _job_valid(self, job):
        return (job.generation == self.generation and (not job.task_id
                or (job.task_id == self.status.get('task_id')
                    and job.attempt_id == int(self.status.get('attempt_id') or 0))))

    async def _worker(self):
        while not self.closed:
            await self.wake.wait()
            self.wake.clear()
            while self.queue:
                job = self.queue.pop(0)
                if not self._job_valid(job) or self.clock() - job.created > self.MAX_EVENT_AGE:
                    self._finish(job, False, 'stale_feedback')
                    continue
                self.current = job
                self.runner = asyncio.create_task(self._deliver(job))
                try:
                    await self.runner
                except asyncio.CancelledError:
                    self._finish(job, False, 'preempted')
                    if self.closed:
                        return
                except Exception as exc:
                    self._finish(job, False, 'tts_error')
                    self.log('tts_error', event_id=job.event_id, error=str(exc)[:500])
                    self.broadcast({'type': 'notice', 'text': 'Голос недоступний. Повідомлення є в історії.'})
                finally:
                    self._set_speaking(False)
                    self.current = None
                    self.runner = None

    async def _deliver(self, job):
        if not self.owner:
            self._finish(job, False, 'no_audio_listener')
            return
        job.phase = 'synthesizing'
        self.log('synthesis_started', event_id=job.event_id)
        clip = await self.synth.generate(job.text, job.earcon)
        self.log('synthesis_ready', event_id=job.event_id, duration_s=clip.duration)
        if (not self._job_valid(job) or not self.owner or job.future.done()
                or self.clock() - job.created > self.MAX_EVENT_AGE):
            self._finish(job, False, 'stale_feedback')
            return
        job.duration = clip.duration
        job.playback_id = uuid.uuid4().hex
        job.owner = self.owner
        job.phase = 'awaiting_start'
        job.deadline = self.clock() + self.START_TIMEOUT
        self._emit(job.owner, {'type': 'audio_play', 'playback_id': job.playback_id,
                              'event_id': job.event_id, 'task_id': job.task_id,
                              'url': '/audio/' + clip.path.name, 'duration_s': clip.duration,
                              'start_timeout_s': self.START_TIMEOUT})
        self.log('audio_dispatched', playback_id=job.playback_id, event_id=job.event_id,
                 task_id=job.task_id, client_id=job.owner)
        await asyncio.shield(job.future)

    async def acknowledge(self, client_id, playback_id, phase, detail=''):
        job = self.current
        if (not job or job.future.done() or job.owner != client_id or self.owner != client_id
                or job.playback_id != playback_id or phase not in ('started', 'ended', 'error')):
            return False
        if self.clock() > job.deadline:
            await self._interrupt_current('playback_deadline_exceeded')
            return False
        if phase == 'started' and job.phase == 'awaiting_start':
            job.phase = 'playing'
            job.deadline = self.clock() + job.duration + self.COMPLETION_GRACE
            self._set_speaking(True)
        elif phase == 'ended' and job.phase == 'playing':
            self._set_speaking(False)
            self._finish(job, True, 'browser_playback_ended')
        elif phase == 'error':
            self._set_speaking(False)
            self._finish(job, False, 'browser_audio_error')
        else:
            return False
        self.log('browser_audio_' + phase, playback_id=playback_id, event_id=job.event_id,
                 client_id=client_id, detail=str(detail)[:200], delivery_only=True)
        return True

    async def tick(self):
        if self.owner:
            owner = self.clients.get(self.owner)
            if owner is None or self.clock() - owner.seen_at > self.LEASE_TIMEOUT:
                old = self.owner
                self.owner = ''
                await self.flush('audio_lease_expired')
                self.broadcast({'type': 'audio_lease', 'owner': ''})
                self.log('audio_lease_expired', client_id=old)
        if (self.current and not self.current.future.done()
                and self.current.phase in ('awaiting_start', 'playing')
                and self.clock() > self.current.deadline):
            reason = 'playback_start_timeout' if self.current.phase == 'awaiting_start' else 'playback_completion_timeout'
            await self._interrupt_current(reason)

    async def _watchdog(self):
        while not self.closed:
            await asyncio.sleep(0.05)
            await self.tick()

    async def message(self, client_id, data):
        client = self.clients.get(client_id)
        if client is None or not isinstance(data, dict):
            return
        client.seen_at = self.clock()
        kind = data.get('type')
        if kind == 'ping':
            self._emit(client_id, {'type': 'pong'})
        elif kind == 'enable_audio':
            await self.enable_audio(client_id)
        elif kind == 'disable_audio' and self.owner == client_id:
            self.owner = ''
            await self.flush('audio_disabled')
            self.broadcast({'type': 'audio_lease', 'owner': ''})
        elif kind == 'audio_ack':
            await self.acknowledge(client_id, data.get('playback_id'), data.get('phase'), data.get('detail', ''))
        elif kind == 'control':
            command = norm(data.get('command'))
            if command not in ('stop', 'retry', 'cancel', 'status', 'repeat', 'where'):
                return
            task_id = str(data.get('task_id') or '')
            request_id = str(data.get('request_id') or uuid.uuid4().hex)[:100]
            if command in ('stop', 'cancel'):
                await self.flush('user_' + command)
            if command != 'stop' and task_id != self.status.get('task_id', ''):
                result = {'accepted': False, 'detail': 'Стан завдання змінився. Спробуйте ще раз.'}
            else:
                try:
                    result = await asyncio.wait_for(self.control(command, task_id, request_id), 4.0)
                except Exception as exc:
                    self.log('control_failed', command=command, error=str(exc))
                    result = {'accepted': False, 'detail': 'Керування поки недоступне.'}
            self._emit(client_id, {'type': 'control_result', 'request_id': request_id, **result})
        elif kind == 'text':
            text = str(data.get('text') or '').strip()
            if not text or len(text) > 500:
                self._emit(client_id, {'type': 'notice', 'text': 'Введіть команду до 500 символів.'})
                return
            self.log('user_text', text=text)
            try:
                result = await asyncio.wait_for(self.text_input(text), 4.0)
            except Exception as exc:
                self.log('text_input_failed', error=str(exc))
                result = {'accepted': False, 'detail': 'Не вдалося передати команду.'}
            self._emit(client_id, {'type': 'control_result', **result})
