"""Lifecycle tests deliberately need no ROS, browser, network or voice model."""
import asyncio
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_feedback.core import FeedbackHub
from robot_feedback.policy import announcement, status_text, control_message, typed_control, position_text
from robot_feedback.synthesis import Clip


class FakeSynth:
    cache_dir = Path('/tmp')
    def __init__(self):
        self.calls = []
        self.block = None
        self.failure = False
        self.cancelled = False

    def health(self):
        return {'model_ready': True, 'speaker_id': 0}

    async def generate(self, text, earcon=False):
        self.calls.append(text)
        if self.failure:
            self.failure = False
            raise ValueError('test synthesis failure')
        if self.block:
            try:
                await self.block.wait()
            except asyncio.CancelledError:
                self.cancelled = True
                self.block = None
                raise
        return Clip(Path('/tmp/' + 'a' * 64 + '.wav'), 1.0)


class FeedbackTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.time = 100.0
        self.synth = FakeSynth()
        self.gates = []
        self.logs = []
        self.controls = []
        async def control(command, task_id, request_id):
            self.controls.append((command, task_id, request_id))
            return {'accepted': True, 'detail': 'ok'}
        async def text_input(text):
            return {'accepted': True, 'detail': text}
        self.hub = FeedbackHub(self.synth, control, text_input, self.gates.append,
                               lambda kind, **fields: self.logs.append((kind, fields)),
                               lambda: self.time)
        await self.hub.start()
        await self.hub.on_status({'task_id': 'task-a', 'attempt_id': 1, 'state': 'NAVIGATING',
                                  'available_actions': ['stop'], 'target_label': 'Кухня'})
        self.client = await self.hub.connect()
        await self.hub.enable_audio(self.client.client_id)

    async def asyncTearDown(self):
        await self.hub.close()
        await asyncio.sleep(0)

    async def until(self, predicate):
        for _ in range(100):
            if predicate():
                return
            await asyncio.sleep(.002)
        self.fail('condition not reached')

    def say(self, text='Їду до цілі.', **kwargs):
        return asyncio.create_task(self.hub.say(text, task_id='task-a', **kwargs))

    async def dispatched(self):
        await self.until(lambda: self.hub.current is not None
                         and self.hub.current.phase == 'awaiting_start')
        return self.hub.current.playback_id

    async def finish_audio(self, playback=None):
        playback = playback or await self.dispatched()
        await self.hub.acknowledge(self.client.client_id, playback, 'started')
        await self.hub.acknowledge(self.client.client_id, playback, 'ended')

    async def test_success_requires_browser_ended_and_gate_tracks_actual_start(self):
        result = self.say()
        playback = await self.dispatched()
        self.assertFalse(self.hub.speaking)
        self.assertFalse(result.done())
        await self.hub.acknowledge(self.client.client_id, playback, 'started')
        self.assertTrue(self.hub.speaking)
        self.assertFalse(result.done())
        await self.hub.acknowledge(self.client.client_id, playback, 'ended')
        self.assertEqual(await result, {'spoken': True, 'detail': 'browser_playback_ended'})
        self.assertFalse(self.hub.speaking)
        self.assertEqual(self.gates, [False, True, False])

    async def test_dispatch_without_audio_lease_is_text_only(self):
        await self.hub.disconnect(self.client.client_id)
        result = await self.hub.say('Повідомлення', task_id='task-a')
        self.assertFalse(result['spoken'])
        self.assertEqual(result['detail'], 'no_audio_listener')
        self.assertEqual(self.synth.calls, [])
        self.assertEqual(self.hub.history[-1]['text'], 'Повідомлення')

    async def test_no_started_ack_times_out_in_two_seconds(self):
        result = self.say()
        await self.dispatched()
        self.time += 2.01
        await self.hub.tick()
        self.assertEqual((await result)['detail'], 'playback_start_timeout')
        self.assertFalse(self.hub.speaking)

    async def test_completion_watchdog_bounds_latched_speaking(self):
        result = self.say()
        playback = await self.dispatched()
        await self.hub.acknowledge(self.client.client_id, playback, 'started')
        self.time += 3.01
        await self.hub.tick()
        self.assertEqual((await result)['detail'], 'playback_completion_timeout')
        self.assertFalse(self.hub.speaking)

    async def test_late_started_ack_cannot_reopen_gate(self):
        result = self.say()
        playback = await self.dispatched()
        self.time += 2.1
        self.assertFalse(await self.hub.acknowledge(self.client.client_id, playback, 'started'))
        self.assertFalse((await result)['spoken'])
        self.assertFalse(self.hub.speaking)

    async def test_foreign_client_and_out_of_order_ack_are_ignored(self):
        result = self.say()
        playback = await self.dispatched()
        other = await self.hub.connect()
        self.assertFalse(await self.hub.acknowledge(other.client_id, playback, 'started'))
        self.assertFalse(await self.hub.acknowledge(self.client.client_id, playback, 'ended'))
        self.assertFalse(result.done())
        await self.finish_audio(playback)
        self.assertTrue((await result)['spoken'])

    async def test_single_audio_owner_and_disconnect_abort(self):
        result = self.say()
        playback = await self.dispatched()
        await self.hub.acknowledge(self.client.client_id, playback, 'started')
        other = await self.hub.connect()
        self.assertFalse(await self.hub.enable_audio(other.client_id))
        await self.hub.disconnect(self.client.client_id)
        self.assertFalse((await result)['spoken'])
        self.assertFalse(self.hub.speaking)
        self.assertTrue(await self.hub.enable_audio(other.client_id))

    async def test_lease_expires_without_browser_heartbeat(self):
        self.time += 15.1
        await self.hub.tick()
        self.assertEqual(self.hub.owner, '')

    async def test_safety_preempts_cancellable_synthesis(self):
        self.synth.block = asyncio.Event()
        old = self.say('Довге повідомлення')
        await self.until(lambda: bool(self.synth.calls))
        urgent = self.say('Зупинився.', priority=0)
        playback = await self.dispatched()
        self.assertTrue(self.synth.cancelled)
        self.assertEqual((await old)['detail'], 'safety_preemption')
        await self.finish_audio(playback)
        self.assertTrue((await urgent)['spoken'])

    async def test_new_task_flushes_current_and_old_status_cannot_restore_it(self):
        result = self.say()
        await self.dispatched()
        await self.hub.on_status({'task_id': 'task-b', 'attempt_id': 1, 'state': 'LOCATING'})
        self.assertEqual((await result)['detail'], 'task_context_changed')
        await self.hub.on_status({'task_id': 'task-a', 'attempt_id': 2, 'state': 'NAVIGATING'})
        self.assertEqual(self.hub.status['task_id'], 'task-b')
        await self.hub.on_event({'task_id': 'task-a', 'attempt_id': 2, 'kind': 'accepted', 'event_id': 'old'})
        self.assertEqual(self.hub.status['task_id'], 'task-b')

    async def test_retry_attempt_flushes_old_audio(self):
        result = self.say()
        await self.dispatched()
        await self.hub.on_status({'task_id': 'task-a', 'attempt_id': 2, 'state': 'LOCATING'})
        self.assertFalse((await result)['spoken'])
        await self.hub.on_event({'task_id': 'task-a', 'attempt_id': 1, 'kind': 'arrived', 'event_id': 'late'})
        self.assertNotIn('Я прибув.', self.synth.calls)

    async def test_explicit_status_requests_not_coalesced_by_kind(self):
        event = {'task_id': 'task-a', 'attempt_id': 1, 'kind': 'status', 'state': 'NAVIGATING'}
        await self.hub.on_event({**event, 'event_id': 'status-1'})
        await self.finish_audio()
        await self.until(lambda: self.hub.current is None)
        await self.hub.on_event({**event, 'event_id': 'status-2'})
        await self.finish_audio()
        self.assertEqual(len(self.hub.history), 2)
        self.assertEqual(len(self.synth.calls), 2)

    async def test_terminal_event_preempts_even_deferred_burst_announcements(self):
        event = {'task_id': 'task-a', 'attempt_id': 1}
        await self.hub.on_event({**event, 'kind': 'navigating', 'state': 'NAVIGATING', 'event_id': 'burst-nav'})
        await self.hub.on_event({**event, 'kind': 'arrived', 'state': 'ARRIVED', 'event_id': 'burst-end'})
        await self.dispatched()
        self.assertEqual(self.synth.calls, ['Я прибув.'])
        await self.finish_audio()

    async def test_explicit_where_requests_are_not_coalesced_and_keep_task_state(self):
        event = {'task_id': 'task-a', 'attempt_id': 1, 'kind': 'where',
                 'state': 'NAVIGATING', 'reason': 'position_known',
                 'detail': '{"frame":"map","x":1.25,"y":-3.4}'}
        await self.hub.on_event({**event, 'event_id': 'where-1'})
        await self.finish_audio()
        await self.until(lambda: self.hub.current is None)
        await self.hub.on_event({**event, 'event_id': 'where-2'})
        await self.finish_audio()
        self.assertEqual(len(self.synth.calls), 2)
        self.assertEqual(self.hub.status['state'], 'NAVIGATING')
        self.assertIn('ікс 1,2', self.synth.calls[-1])
        self.assertIn('ігрек мінус 3,4', self.synth.calls[-1])

    async def test_position_formatter_rejects_missing_invalid_and_wrong_frame(self):
        for detail in ('not JSON', '{}', '{"frame":"odom","x":1,"y":2}',
                       '{"frame":"map","x":true,"y":2}',
                       '{"frame":"map","x":NaN,"y":2}',
                       '{"frame":"map","x":"1","y":2}'):
            self.assertEqual(position_text({'reason': 'position_known', 'detail': detail}),
                             'Не можу визначити свою позицію на карті.')
        self.assertEqual(position_text({'reason': 'position_unavailable'}),
                         'Не можу визначити свою позицію на карті.')

    async def test_where_control_reaches_manager_without_changing_state(self):
        await self.hub.message(self.client.client_id, {'type': 'control', 'command': 'where',
                                                      'task_id': 'task-a', 'request_id': 'where-control'})
        self.assertEqual(self.controls, [('where', 'task-a', 'where-control')])
        self.assertEqual(self.hub.status['state'], 'NAVIGATING')

    async def test_duplicate_event_id_does_not_repeat(self):
        event = {'task_id': 'task-a', 'attempt_id': 1, 'kind': 'accepted', 'event_id': 'event-1'}
        await self.hub.on_event(event)
        await self.hub.on_event(event)
        await self.finish_audio()
        self.assertEqual(len(self.hub.history), 1)
        self.assertEqual(len(self.synth.calls), 1)

    async def test_recovery_progress_repetition_does_not_spam(self):
        event = {'task_id': 'task-a', 'attempt_id': 1, 'kind': 'recovering', 'reason': 'NAV2_RECOVERY'}
        await self.hub.on_event({**event, 'event_id': 'recovery-1'})
        await self.hub.on_event({**event, 'event_id': 'recovery-2'})
        await self.finish_audio()
        self.assertEqual(len(self.hub.history), 1)

    async def test_repeat_request_repeats_text_even_previous_delivery_failed(self):
        self.hub.last_phrase = 'Прохід закритий. Чекаю.'
        await self.hub.on_event({'task_id': 'task-a', 'attempt_id': 1,
                                 'kind': 'repeat', 'event_id': 'repeat-1'})
        await self.finish_audio()
        self.assertEqual(self.synth.calls[-1], 'Прохід закритий. Чекаю.')

    async def test_reconnect_snapshot_never_contains_play_commands(self):
        result = self.say()
        await self.dispatched()
        await self.hub.disconnect(self.client.client_id)
        self.assertFalse((await result)['spoken'])
        client = await self.hub.connect()
        await self.hub.enable_audio(client.client_id)
        packets = []
        while not client.queue.empty():
            packets.append(client.queue.get_nowait())
        self.assertTrue(any(p['type'] == 'snapshot' and p['history'] for p in packets))
        self.assertFalse(any(p['type'] == 'audio_play' for p in packets))
        self.assertEqual(len(self.hub.queue), 0)

    async def test_slow_synthesis_cannot_deliver_an_expired_event(self):
        self.synth.block = asyncio.Event()
        result = self.say()
        await self.until(lambda: bool(self.synth.calls))
        self.time += 10.1
        self.synth.block.set()
        self.assertEqual((await result)['detail'], 'stale_feedback')
        self.assertFalse(self.hub.speaking)

    async def test_synthesis_failure_does_not_crash_worker(self):
        self.synth.failure = True
        failed = self.say('Перша фраза')
        self.assertEqual((await failed)['detail'], 'tts_error')
        good = self.say('Друга фраза')
        await self.finish_audio()
        self.assertTrue((await good)['spoken'])

    async def test_browser_error_is_not_success(self):
        result = self.say()
        playback = await self.dispatched()
        await self.hub.acknowledge(self.client.client_id, playback, 'error', 'autoplay_denied')
        self.assertFalse((await result)['spoken'])
        self.assertFalse(self.hub.speaking)

    async def test_action_cancel_aborts_audio_and_clears_gate(self):
        result = self.say(request_id='action-1')
        playback = await self.dispatched()
        await self.hub.acknowledge(self.client.client_id, playback, 'started')
        await self.hub.cancel_request('action-1')
        self.assertEqual((await result)['detail'], 'action_canceled')
        self.assertFalse(self.hub.speaking)

    async def test_external_fast_stop_invalidates_deferred_feedback(self):
        await self.hub.on_event({'task_id': 'task-a', 'attempt_id': 1,
                                 'kind': 'navigating', 'event_id': 'before-fast-stop'})
        await self.hub.flush('fast_stop')
        await asyncio.sleep(.01)
        self.assertEqual(self.synth.calls, [])
        self.assertFalse(self.hub.speaking)
        self.assertIsNone(self.hub.current)

    async def test_stop_is_accepted_even_for_stale_task_id(self):
        await self.hub.message(self.client.client_id, {'type': 'control', 'command': 'stop',
                                                      'task_id': 'old-task', 'request_id': 'stop-1'})
        self.assertEqual(self.controls, [('stop', 'old-task', 'stop-1')])

    async def test_stale_retry_does_not_reach_control_service(self):
        await self.hub.message(self.client.client_id, {'type': 'control', 'command': 'retry',
                                                      'task_id': 'old-task'})
        self.assertEqual(self.controls, [])

    async def test_nonfinite_status_can_be_encoded_as_strict_json(self):
        await self.hub.on_status({'task_id': 'task-a', 'attempt_id': 1, 'state': 'LOCATING',
                                  'distance_remaining': float('nan'),
                                  'nested': {'value': float('inf')}})
        encoded = json.dumps(self.hub.status, allow_nan=False)
        self.assertIn('null', encoded)

    async def test_status_logging_uses_wall_throttle_and_always_records_transitions(self):
        self.logs.clear()
        snapshot = {'task_id': 'task-a', 'attempt_id': 1, 'state': 'NAVIGATING',
                    'active_elapsed': 4.5, 'wait_remaining': 20.0,
                    'header': {'stamp': {'sec': 12, 'nanosec': 20}}}
        await self.hub.on_status(snapshot)
        self.assertEqual([x for x in self.logs if x[0] == 'task_status'], [])
        self.time += 1.01
        await self.hub.on_status(snapshot)
        await self.hub.on_status({**snapshot, 'state': 'WAITING_USER'})
        records = [fields for kind, fields in self.logs if kind == 'task_status']
        self.assertEqual(len(records), 2)
        self.assertEqual(records[0]['active_elapsed'], 4.5)
        self.assertEqual(records[0]['wait_remaining'], 20.0)
        self.assertEqual(records[0]['sim_stamp'], {'sec': 12, 'nanosec': 20})

    async def test_accepted_phrase_describes_locating_and_waiting_offers_decision(self):
        accepted = announcement({'kind': 'accepted'}, {'state': 'LOCATING'})
        self.assertEqual(accepted.text, 'Прийняв команду. Визначаю, куди під’їхати.')
        for reason in ('navigation_failed', 'navigation_timeout', 'arrival_outside_tolerance', 'no_path'):
            waiting = announcement({'kind': 'waiting', 'reason': reason}, {'state': 'WAITING_USER'})
            self.assertTrue(waiting.text.endswith('Спробувати ще раз чи скасувати завдання?'))
        arrival = announcement({'kind': 'waiting', 'reason': 'arrival_outside_tolerance'}, {})
        self.assertTrue(arrival.text.startswith('Не можу підтвердити прибуття до цілі.'))
        clarify = announcement({'kind': 'clarify', 'reason': 'fresh_phrase_required'}, {})
        self.assertEqual(clarify.text, 'Повторіть, будь ласка: до мене.')

    async def test_monitor_warnings_say_the_problem_not_the_state(self):
        # The robot is still NAVIGATING while stuck: the warning must not say
        # "Рухаюся до цілі" (found while designing the A4 fault trials).
        stuck = announcement({'kind': 'status', 'reason': 'no_progress_observed'},
                             {'state': 'NAVIGATING', 'target_label': 'кухня'})
        self.assertEqual(stuck.text, 'Поки не просуваюся до цілі. Ціль: кухня.')
        self.assertNotIn('Рухаюся', stuck.text)
        self.assertEqual(stuck.priority, 1)
        unconfirmed = announcement({'kind': 'status', 'reason': 'stop_unconfirmed'},
                                   {'state': 'FAULTED'})
        self.assertEqual(unconfirmed.text, 'Не підтверджено зупинку. Рух заблоковано.')
        # A status request by the user still reports the state.
        asked = announcement({'kind': 'status', 'reason': 'goal_accepted'},
                             {'state': 'NAVIGATING', 'target_label': 'кухня'})
        self.assertTrue(asked.text.startswith('Рухаюся до цілі.'))
        self.assertEqual(asked.priority, 2)

    async def test_slipping_wheels_are_reported_with_the_retry_question(self):
        waiting = announcement({'kind': 'waiting', 'reason': 'wheels_slipping'},
                               {'state': 'WAITING_USER'})
        self.assertTrue(waiting.text.startswith('Колеса буксують'))
        self.assertTrue(waiting.text.endswith('Спробувати ще раз чи скасувати завдання?'))

    async def test_fault_reason_is_normalized_and_urgent(self):
        event = {'kind': 'FAULT', 'reason': 'STOP_UNCONFIRMED'}
        decision = announcement(event, self.hub.status)
        self.assertEqual(decision.priority, 0)
        self.assertIn('Рух заблоковано', decision.text)

    async def test_typed_controls_are_separate_from_simulated_utterances(self):
        cases = {'скасуй': 'cancel', 'Роботе, скасуй завдання!': 'cancel',
                 'статус': 'status', 'що ти робиш?': 'status', 'де ти': 'where',
                 'спробуй ще раз': 'retry', 'повтори повідомлення': 'repeat'}
        for text, expected in cases.items():
            self.assertEqual(typed_control(text), expected)
        self.assertIsNone(typed_control('Роботе, до мене'))

    async def test_control_diagnostics_are_not_exposed_as_ui_labels(self):
        self.assertEqual(control_message('status', True, 'IDLE'), 'Стан завдання оновлено.')
        self.assertNotIn('retry_after', control_message('retry', False, 'retry_after_confirmed_stop'))
        self.assertNotIn('private_error', control_message('retry', False, 'private_error'))

    async def test_status_reports_real_manager_states(self):
        for state in ('LOCATING', 'WAITING_USER', 'FAULTED'):
            self.assertNotIn('Уточнюю стан', status_text({'state': state}))


if __name__ == '__main__':
    unittest.main()
