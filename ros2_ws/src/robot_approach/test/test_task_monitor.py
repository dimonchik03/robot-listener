"""Exercise races and time budgets without ROS or a live simulator."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_approach.task_monitor import TaskMonitor


class Clock:
    sim = 0.0
    wall = 100.0

    def __init__(self):
        self.sim, self.wall = 0.0, 100.0

    def advance(self, sim=0.0, wall=0.1):
        self.sim += sim
        self.wall += wall


def setup():
    clock = Clock()
    return TaskMonitor(lambda: clock.sim, lambda: clock.wall), clock


def stationary(m, clock):
    for _ in range(5):
        m.on_odometry(0.0, 0.0, 0.0, 0.0, 0.0)
        m.tick()
        clock.advance(wall=0.1)


def begin_navigation(m, mode='approach'):
    assert m.begin_intent('phrase')
    assert m.target(m.task_id, m.attempt_id, 'pose', mode)
    serial = m.nav_serial
    m.goal_response(serial, True)
    m.arm_response(serial, True)
    assert m.state == 'NAVIGATING'
    return serial


def event_kinds(m):
    return [e['event']['kind'] for e in m.effects if e['kind'] == 'event']


def test_late_accepted_goal_is_canceled_and_blocks_new_task():
    m, c = setup()
    m.begin_intent('phrase')
    m.target(m.task_id, m.attempt_id, 'pose')
    serial = m.nav_serial
    m.stop('stopped_by_user')
    stationary(m, c)
    assert m.state == 'STOPPING'
    assert not m.begin_intent('new phrase')
    m.goal_response(serial, True)
    assert any(e['kind'] == 'cancel_goal' and e['serial'] == serial for e in m.effects)
    assert not any(e['kind'] == 'arm_motion' for e in m.effects)
    m.result(serial, False)
    stationary(m, c)
    assert m.state == 'CANCELED'


def test_cancel_ack_is_not_enough_and_timeout_remains_closed():
    m, c = setup()
    serial = begin_navigation(m)
    m.stop('canceled_by_user')
    c.advance(wall=5.1)
    stationary(m, c)
    assert m.state == 'FAULTED'
    assert not m.begin_intent('other task')
    assert 'failed' not in event_kinds(m)
    m.result(serial, False)
    stationary(m, c)
    assert m.state == 'FAILED'
    assert event_kinds(m).count('failed') == 1


def test_success_requires_fresh_stable_odometry_and_position_verification():
    m, c = setup()
    serial = begin_navigation(m)
    m.result(serial, True)
    stationary(m, c)
    assert m.state == 'STOPPING'
    m.verify_arrival(True)
    m.tick()
    assert m.state == 'ARRIVED'
    assert event_kinds(m).count('arrived') == 1
    m.stop('stopped_by_user')
    m.tick()
    assert m.state == 'ARRIVED'
    assert m.reason == 'arrived'
    assert event_kinds(m).count('arrived') == 1


def test_outside_arrival_tolerance_asks_user_without_success():
    m, c = setup()
    serial = begin_navigation(m)
    m.result(serial, True)
    m.verify_arrival(False, 'distance=0.9')
    stationary(m, c)
    assert m.state == 'WAITING_USER'
    assert m.reason == 'arrival_outside_tolerance'
    assert 'arrived' not in event_kinds(m)


def test_late_arm_response_must_finish_before_new_goal():
    m, c = setup()
    m.begin_intent('phrase')
    m.target(m.task_id, m.attempt_id, 'pose')
    serial = m.nav_serial
    m.goal_response(serial, True)
    m.stop('stopped_by_user')
    m.result(serial, False)
    stationary(m, c)
    assert m.busy and m.state == 'STOPPING'
    m.arm_response(serial, True)
    assert m.effects[-1]['kind'] == 'gate_stop'
    stationary(m, c)
    assert m.state == 'CANCELED'


def test_nav_timeout_uses_sim_clock_and_does_not_rearm():
    m, c = setup()
    begin_navigation(m)
    c.advance(wall=90.0)
    m.tick()
    assert m.state == 'NAVIGATING'
    c.advance(sim=60.0)
    m.tick()
    assert m.state == 'STOPPING' and m.stop_reason == 'navigation_timeout'
    m.take_effects()
    m.tick()
    assert not any(e['kind'] == 'heartbeat' for e in m.effects)


def test_real_user_wait_expires_while_simulation_is_paused():
    m, c = setup()
    m.begin_intent('phrase')
    m.grounding_failed(m.task_id, m.attempt_id, 'ambiguous')
    stationary(m, c)
    assert m.state == 'WAITING_USER'
    c.advance(wall=30.1)
    m.tick()
    stationary(m, c)
    assert m.state == 'FAILED' and m.reason == 'user_wait_timeout'


def test_retry_requires_fresh_phrase_and_rejects_old_target():
    m, c = setup()
    m.begin_intent('phrase')
    old_attempt = m.attempt_id
    m.grounding_failed(m.task_id, old_attempt, 'no_cluster')
    stationary(m, c)
    accepted, _ = m.request_retry()
    assert accepted and m.awaiting_phrase
    attempt = m.attempt_id
    assert not m.target(m.task_id, old_attempt, 'old pose')
    assert not m.target(m.task_id, attempt, 'unrequested pose')
    assert m.begin_intent('fresh phrase')
    assert m.attempt_id == attempt
    assert m.target(m.task_id, attempt, 'fresh pose')


def test_staged_hop_prompt_is_after_result_and_stopping():
    m, c = setup()
    serial = begin_navigation(m, 'staged')
    assert 'clarify' not in event_kinds(m)
    m.result(serial, True)
    assert 'clarify' not in event_kinds(m)
    stationary(m, c)
    assert m.state == 'WAITING_USER'
    assert m.reason == 'staged_listen'
    assert event_kinds(m).count('clarify') == 1


def test_gate_fault_closes_goal_and_never_rearms_on_heartbeat():
    m, c = setup()
    begin_navigation(m)
    m.gate_state('STOPPED')
    assert m.state == 'STOPPING'
    m.take_effects()
    m.tick()
    assert not any(e['kind'] in {'arm_motion', 'heartbeat'} for e in m.effects)


def test_clock_reset_stops_task_without_resetting_navigation_ownership():
    m, c = setup()
    serial = begin_navigation(m)
    c.advance(sim=10.0)
    m.tick()
    c.advance(sim=-10.0)
    m.tick()
    assert m.state == 'STOPPING' and m.stop_reason == 'simulation_reset'
    assert m.nav_phase == 'active' and m.nav_serial == serial


def test_rotation_counts_as_progress_and_recovery_is_feedback_driven():
    m, c = setup()
    serial = begin_navigation(m)
    c.advance(sim=14.0)
    m.on_odometry(0.0, 0.2, 0.0, 0.0, 0.3)
    m.tick()
    c.advance(sim=2.0)
    m.tick()
    assert m.reason != 'no_progress_observed'
    m.feedback(serial, 3.0, 1)
    assert m.state == 'RECOVERING'
    m.feedback(serial, 2.8, 1)
    assert m.state == 'NAVIGATING'


def test_no_progress_is_status_not_unrequested_recovery():
    m, c = setup()
    begin_navigation(m)
    c.advance(sim=15.1)
    m.tick()
    assert m.state == 'NAVIGATING'
    assert m.last_event['kind'] == 'status'
    assert m.last_event['reason'] == 'no_progress_observed'


def test_total_budget_survives_retry_and_excludes_user_wait():
    m, c = setup()
    m.begin_intent('phrase')
    c.advance(sim=170.0)
    m.tick()
    m.grounding_failed(m.task_id, m.attempt_id, 'ambiguous')
    stationary(m, c)
    c.advance(sim=100.0, wall=1.0)
    m.tick()
    assert m.active_elapsed == 170.0
    stationary(m, c)
    assert m.request_retry()[0]
    c.advance(sim=50.0, wall=1.0)
    m.tick()
    assert m.active_elapsed == 170.0
    m.begin_intent('repeat')
    c.advance(sim=10.1)
    m.tick()
    assert m.state == 'STOPPING' and m.stop_reason == 'task_timeout'


def test_old_attempt_diagnostics_do_not_interrupt_current_attempt():
    m, c = setup()
    m.begin_intent('first')
    old = m.attempt_id
    m.begin_intent('second')
    m.grounding_failed(m.task_id, old, 'goal_blocked')
    assert m.state == 'LOCATING' and m.reason == 'locating_target'


def test_stale_odom_does_not_confirm_stop():
    m, c = setup()
    begin_navigation(m)
    stationary(m, c)
    c.advance(wall=1.0)
    m.stop('stopped_by_user')
    m.result(m.nav_serial, False)
    m.tick()
    assert m.state == 'STOPPING'


def test_unavailable_navigation_reason_is_preserved():
    m, c = setup()
    m.begin_intent('phrase')
    m.target(m.task_id, m.attempt_id, 'pose')
    m.goal_response(m.nav_serial, False, 'nav2_unavailable')
    stationary(m, c)
    assert m.reason == 'nav2_unavailable'


def test_third_consumed_phrase_exhausts_user_retry_budget():
    m, c = setup()
    for i in range(3):
        assert m.begin_intent('phrase')
        m.grounding_failed(m.task_id, m.attempt_id, 'low_doa_quality')
        stationary(m, c)
    assert 'retry' not in m.available_actions()
    assert not m.request_retry()[0]


def test_motion_and_user_wait_counters_use_separate_clocks_and_reset_per_task():
    m, c = setup()
    serial = begin_navigation(m)
    c.advance(sim=1.0, wall=.2)
    m.on_odometry(.2, 0, .2, 0, 0)
    m.tick()
    assert m.motion_elapsed == 1.0
    c.advance(wall=.2)  # Paused simulation, including fresh nonzero odometry.
    m.on_odometry(.2, 0, .2, 0, 0)
    m.tick()
    assert m.motion_elapsed == 1.0
    c.advance(sim=.5, wall=.1)
    m.on_odometry(0, 0, .2, 0, 0)
    m.tick()
    assert m.motion_elapsed == 1.0
    m.on_odometry(.2, 0, .2, 0, 0)
    c.advance(sim=1, wall=.6)  # Stale odometry must not become measured motion.
    m.tick()
    assert m.motion_elapsed == 1.0

    m.result(serial, False)
    stationary(m, c)
    m.tick()
    assert m.state == 'WAITING_USER'
    waited = m.user_wait_elapsed
    c.advance(wall=2.0)
    m.tick()
    assert math.isclose(m.user_wait_elapsed - waited, 2.0)
    assert m.motion_elapsed == 1.0
    m.stop('canceled_by_user')
    stationary(m, c)
    m.tick()
    waited = m.user_wait_elapsed
    c.advance(wall=1.0)
    m.tick()
    assert m.user_wait_elapsed == waited

    begin_navigation(m)
    assert m.motion_elapsed == 0 and m.user_wait_elapsed == 0
    c.advance(sim=.5, wall=.1)
    m.on_odometry(0, .1, .2, 0, .1)  # Rotation is measured motion too.
    m.tick()
    assert m.motion_elapsed == .5
    c.sim = -2.0
    m.tick()
    assert m.state == 'STOPPING' and m.reason == 'simulation_reset'
    assert m.motion_elapsed == .5


class Request:
    def __init__(self, kind, target=''):
        self.kind, self.target = kind, target


def waiting_after_missed_arrival(m, c, payload='phrase'):
    assert m.begin_intent(payload)
    assert m.target(m.task_id, m.attempt_id, 'pose')
    serial = m.nav_serial
    m.goal_response(serial, True)
    m.arm_response(serial, True)
    m.result(serial, True)
    m.verify_arrival(False, 'distance=0.9')
    stationary(m, c)
    assert m.state == 'WAITING_USER'


def test_repeated_phrase_while_waiting_continues_the_task():
    m, c = setup()
    waiting_after_missed_arrival(m, c)
    task = m.task_id
    assert m.begin_intent('phrase')
    assert m.task_id == task
    assert m.utterances == 2


def test_other_request_while_waiting_starts_a_new_task():
    m, c = setup()
    waiting_after_missed_arrival(m, c)
    task = m.task_id
    m.utterances = 3  # the call for the robot has used up its phrases
    assert m.begin_intent(Request('go_to_location', 'кухня'))
    assert m.task_id != task
    assert (m.state, m.utterances, m.attempt_id) == ('LOCATING', 1, 1)


def test_named_target_change_while_waiting_starts_a_new_task():
    m, c = setup()
    waiting_after_missed_arrival(m, c, Request('go_to_location', 'кухня'))
    task = m.task_id
    assert m.begin_intent(Request('go_to_location', 'балкон'))
    assert m.task_id != task
