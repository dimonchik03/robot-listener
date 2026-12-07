"""ROS-independent task lifecycle and navigation watchdog.

Only the manager consumes these effects. In particular, the monitor does not
create a second action client or restart a failed navigation goal.
"""

import math
import uuid

NAV_TIMEOUT = 60.0
TASK_TIMEOUT = 180.0
USER_WAIT_TIMEOUT = 30.0
CANCEL_TIMEOUT = 5.0
ODOM_FRESHNESS = 0.5
STOP_HOLD = 0.3
MAX_UTTERANCES = 3
MAX_STAGED_HOPS = 2
# Object search (object_search.ObjectSearch plans the legs; this is a backstop).
MAX_SEARCH_LEGS = 20
TERMINAL = {'IDLE', 'ARRIVED', 'CANCELED', 'FAILED'}
ACTIVE = {'LOCATING', 'NAVIGATING', 'RECOVERING'}


class TaskMonitor:
    def __init__(self, sim_clock, wall_clock, nav_timeout=NAV_TIMEOUT,
                 task_timeout=TASK_TIMEOUT, user_wait_timeout=USER_WAIT_TIMEOUT):
        self.nav_timeout = float(nav_timeout)
        self.task_timeout = float(task_timeout)
        self.user_wait_timeout = float(user_wait_timeout)
        if min(self.nav_timeout, self.task_timeout, self.user_wait_timeout) <= 0:
            raise ValueError('task timeouts must be positive')
        self.sim_clock = sim_clock
        self.wall_clock = wall_clock
        self.task_id = ''
        self.attempt_id = 0
        self.state = 'IDLE'
        self.reason = ''
        self.goal_pose = None
        self.distance_remaining = float('nan')
        self.active_elapsed = 0.0
        self.motion_elapsed = 0.0
        self.user_wait_elapsed = 0.0
        self.utterances = 0
        self.staged_hops = 0
        self.search_legs = 0
        self.payload = None
        self.awaiting_phrase = False
        self.wait_deadline = None
        self.nav_serial = 0
        self.nav_phase = None
        self.nav_mode = 'approach'
        self.nav_started = None
        self.arm_pending = False
        self.arm_inflight = None
        self.arm_deadline = None
        self.send_deadline = None
        self.motion_armed = False
        self.stop_destination = 'CANCELED'
        self.stop_reason = ''
        self.stop_detail = ''
        self.arrival_verified = None
        self.stop_deadline = None
        self.odom_received = None
        self.odom_moving = False
        self.stopped_since = None
        self.progress_pose = None
        self.progress_at = None
        self.progress_warned = False
        self.recoveries = 0
        self.effects = []
        self.last_event = None
        self._last_sim = sim_clock()
        self._last_wall = wall_clock()

    @property
    def busy(self):
        return (self.nav_phase is not None or self.arm_inflight is not None
                or self.state in {'STOPPING', 'FAULTED'})

    @property
    def token(self):
        return '%s:%d' % (self.task_id, self.attempt_id)

    def matches(self, task_id, attempt_id):
        return bool(self.task_id) and (task_id, attempt_id) == (self.task_id, self.attempt_id)

    def effect(self, kind, **data):
        self.effects.append(dict(kind=kind, **data))

    def emit(self, kind, reason='', detail='', update_reason=True):
        if update_reason:
            self.reason = reason
        event = dict(event_id=uuid.uuid4().hex, task_id=self.task_id,
                     attempt_id=self.attempt_id, kind=kind, state=self.state,
                     reason=reason, detail=detail)
        self.last_event = event
        self.effect('event', event=event)

    def take_effects(self):
        effects, self.effects = self.effects, []
        return effects

    def stopped(self):
        wall = self.wall_clock()
        return (self.odom_received is not None
                and wall - self.odom_received <= ODOM_FRESHNESS
                and self.stopped_since is not None
                and wall - self.stopped_since >= STOP_HOLD)

    def on_odometry(self, linear, angular, x, y, yaw):
        wall = self.wall_clock()
        if self.odom_received is None or wall - self.odom_received > ODOM_FRESHNESS:
            self.stopped_since = None
        self.odom_received = wall
        self.odom_moving = (math.isfinite(linear) and math.isfinite(angular)
                            and (abs(linear) > 0.03 or abs(angular) > 0.05))
        if abs(linear) <= 0.03 and abs(angular) <= 0.05:
            if self.stopped_since is None:
                self.stopped_since = wall
        else:
            self.stopped_since = None
        pose = (x, y, yaw)
        if self.progress_pose is None:
            moved = True
        else:
            px, py, pa = self.progress_pose
            turn = abs(math.atan2(math.sin(yaw - pa), math.cos(yaw - pa)))
            moved = math.hypot(x - px, y - py) >= 0.03 or turn >= 0.05
        if moved:
            self.progress_pose = pose
            self.progress_at = self.sim_clock()
            self.progress_warned = False

    @staticmethod
    def request(payload):
        """What a command asks for: 'come here' or a named target."""
        return getattr(payload, 'kind', 'come_here'), getattr(payload, 'target', '')

    def begin_intent(self, payload):
        if self.busy:
            if self.state not in {'STOPPING', 'FAULTED'}:
                self.stop('new_command_while_moving', 'WAITING_USER')
            return False
        if self.state in TERMINAL or (self.state == 'WAITING_USER'
                                      and self.request(payload) != self.request(self.payload)):
            # A repeated phrase continues the task it answers; a different
            # request given while the robot waits is a new task with its own
            # budgets, not one more phrase of the old one.
            self.task_id = uuid.uuid4().hex
            self.attempt_id = 0
            self.active_elapsed = 0.0
            self.motion_elapsed = 0.0
            self.user_wait_elapsed = 0.0
            self.utterances = 0
            self.staged_hops = 0
            self.awaiting_phrase = False
        elif self.state not in {'LOCATING', 'WAITING_USER'}:
            return False
        self.search_legs = 0
        if not self.awaiting_phrase:
            self.attempt_id += 1
        self.awaiting_phrase = False
        self.wait_deadline = None
        self.utterances += 1
        if self.utterances > MAX_UTTERANCES or self.active_elapsed >= self.task_timeout:
            self.stop('utterance_budget' if self.utterances > MAX_UTTERANCES
                      else 'task_timeout', 'FAILED')
            return False
        self.state = 'LOCATING'
        self.goal_pose = None
        self.distance_remaining = float('nan')
        self.effect('gate_stop')
        self.emit('accepted', 'locating_target')
        self.payload = payload
        self.effect('locate', payload=payload, task_id=self.task_id,
                    attempt_id=self.attempt_id)
        return True

    def target(self, task_id, attempt_id, pose, mode='approach'):
        if (not self.matches(task_id, attempt_id) or self.state != 'LOCATING'
                or self.awaiting_phrase or self.nav_phase is not None):
            return False
        if mode == 'staged':
            if self.staged_hops >= MAX_STAGED_HOPS:
                self.stop('staged_budget', 'WAITING_USER')
                return False
            self.staged_hops += 1
        elif mode == 'search':
            if self.search_legs >= MAX_SEARCH_LEGS:
                self.stop('object_not_found', 'WAITING_USER', 'search_budget')
                return False
            self.search_legs += 1
        self.goal_pose = pose
        self.nav_mode = mode
        self.nav_serial += 1
        self.nav_phase = 'sending'
        self.send_deadline = self.wall_clock() + 5.0
        self.nav_started = self.sim_clock()
        self.progress_at = self.nav_started
        self.progress_pose = None
        self.progress_warned = False
        self.recoveries = 0
        self.effect('send_goal', serial=self.nav_serial, pose=pose)
        return True

    def relocate(self, reason, detail=''):
        """Interrupt a search leg: the object is in memory now, go for it."""
        if (self.nav_mode != 'search' or self.state not in {'NAVIGATING', 'RECOVERING'}
                or self.nav_phase is None):
            return False
        self.stop(reason, 'LOCATING', detail)
        return True

    def slipping(self, detail=''):
        """The wheels turn but the lidar says the robot stands (slip.py):
        stop and hand the decision over before odometry drags SLAM along."""
        if self.state not in {'NAVIGATING', 'RECOVERING'} or self.nav_phase is None:
            return False
        self.stop('wheels_slipping', 'WAITING_USER', detail)
        return True

    def grounding_failed(self, task_id, attempt_id, reason, detail=''):
        if (not self.matches(task_id, attempt_id) or self.state != 'LOCATING'
                or self.awaiting_phrase or self.nav_phase is not None):
            return
        self.stop(reason, 'WAITING_USER', detail)

    def goal_response(self, serial, accepted, reason='goal_rejected'):
        if serial != self.nav_serial or self.nav_phase != 'sending':
            if accepted:
                self.effect('cancel_goal', serial=serial)
            return
        self.nav_phase = 'active' if accepted else None
        if self.state in {'STOPPING', 'FAULTED'}:
            if accepted:
                self.effect('cancel_goal', serial=serial)
            return
        if not accepted:
            self.stop(reason, 'WAITING_USER')
            return
        self.arm_pending = True
        self.arm_inflight = serial
        self.arm_deadline = self.wall_clock() + 2.0
        self.effect('arm_motion', serial=serial, token=self.token)

    def arm_response(self, serial, accepted):
        if self.arm_inflight == serial:
            self.arm_inflight = None
        if (serial != self.nav_serial or self.nav_phase != 'active'
                or self.state in {'STOPPING', 'FAULTED'} or not self.arm_pending):
            if accepted:
                self.effect('gate_stop')
            return
        self.arm_pending = False
        if not accepted:
            self.stop('motion_not_armed', 'WAITING_USER')
            return
        self.motion_armed = True
        self.state = 'NAVIGATING'
        if self.nav_mode == 'search':
            reason = 'search_started' if self.search_legs == 1 else 'search_leg'
        else:
            reason = 'staged_approach' if self.nav_mode == 'staged' else 'goal_accepted'
        self.emit('navigating', reason)

    def gate_state(self, mode):
        if self.motion_armed and mode != 'AUTO':
            self.stop('motion_gate_stopped', 'WAITING_USER')

    def feedback(self, serial, distance, recovery_count):
        if (serial != self.nav_serial or self.nav_phase != 'active'
                or self.state not in {'NAVIGATING', 'RECOVERING'}):
            return
        if math.isfinite(distance):
            previous = self.distance_remaining
            self.distance_remaining = max(0.0, distance)
        else:
            previous = float('nan')
        if recovery_count > self.recoveries:
            self.recoveries = recovery_count
            self.state = 'RECOVERING'
            self.emit('recovering', 'nav2_recovery')
        elif (self.state == 'RECOVERING' and math.isfinite(previous)
              and distance < previous - 0.05):
            self.state = 'NAVIGATING'
            self.emit('navigating', 'progress_resumed')

    def result(self, serial, succeeded, detail=''):
        if serial != self.nav_serial or self.nav_phase != 'active':
            return
        self.nav_phase = None
        self.arm_pending = False
        self.motion_armed = False
        if self.state in {'STOPPING', 'FAULTED'}:
            return
        if self.nav_mode == 'search':
            # A search leg ends in another look at the object memory, never in
            # "arrived": the viewpoint is not the target.
            self.stop('search_leg_done' if succeeded else 'search_leg_failed',
                      'LOCATING', '' if succeeded else detail)
        elif succeeded and self.nav_mode == 'staged':
            self.stop('staged_listen', 'WAITING_USER')
        elif succeeded:
            self.stop('arrived', 'ARRIVED')
        else:
            self.stop('navigation_failed', 'WAITING_USER', detail)

    def prepare_manual_exit(self):
        if self.state in TERMINAL:
            self.task_id = uuid.uuid4().hex
            self.attempt_id = 0
            self.active_elapsed = 0.0
            self.motion_elapsed = 0.0
            self.user_wait_elapsed = 0.0
            self.utterances = 0
            self.staged_hops = 0
        self.state = 'LOCATING'
        self.stop('manual_to_auto', 'WAITING_USER')

    def verify_arrival(self, valid, detail=''):
        if self.state != 'STOPPING' or self.stop_destination != 'ARRIVED':
            return
        self.arrival_verified = valid
        if not valid:
            self.stop_destination = 'WAITING_USER'
            self.stop_reason = 'arrival_outside_tolerance'
            self.stop_detail = detail

    def stop(self, reason, destination='CANCELED', detail=''):
        if self.state in TERMINAL and self.nav_phase is None and self.arm_inflight is None:
            self.effect('gate_stop')
            self.emit('status', self.reason, 'stop_acknowledged: ' + reason)
            return
        # A second stop may strengthen the outcome, but cannot refresh the
        # cancellation watchdog indefinitely.
        was_stopping = self.state in {'STOPPING', 'FAULTED'}
        self.stop_destination = destination
        self.stop_reason = reason
        self.stop_detail = detail
        self.arrival_verified = None if destination == 'ARRIVED' else True
        self.wait_deadline = None
        self.awaiting_phrase = False
        self.arm_pending = False
        self.motion_armed = False
        self.effect('gate_stop')
        if self.nav_phase == 'active':
            self.effect('cancel_goal', serial=self.nav_serial)
        if not was_stopping:
            self.state = 'STOPPING'
            self.stop_deadline = self.wall_clock() + CANCEL_TIMEOUT
            self.emit('stopping', reason, detail)

    def request_retry(self):
        if self.state != 'WAITING_USER' or self.busy or not self.stopped():
            return False, 'retry_requires_confirmed_stop'
        if self.utterances >= MAX_UTTERANCES or self.active_elapsed >= self.task_timeout:
            self.stop('task_budget_exhausted', 'FAILED')
            return False, 'task_budget_exhausted'
        self.attempt_id += 1
        self.goal_pose = None
        self.distance_remaining = float('nan')
        self.state = 'LOCATING'
        self.awaiting_phrase = True
        self.wait_deadline = self.wall_clock() + self.user_wait_timeout
        self.emit('clarify', 'fresh_phrase_required')
        return True, 'fresh_phrase_required'

    def available_actions(self):
        if not self.task_id:
            return ['status', 'where', 'manual']
        actions = ['status', 'where', 'repeat']
        if self.state == 'WAITING_USER':
            if self.utterances < MAX_UTTERANCES and self.active_elapsed < self.task_timeout:
                actions.append('retry')
            actions.append('cancel')
        elif self.state in ACTIVE or self.state in {'STOPPING', 'FAULTED'}:
            actions.append('cancel')
        if self.state in TERMINAL and not self.busy:
            actions.append('manual')
        return actions

    def tick(self):
        sim, wall = self.sim_clock(), self.wall_clock()
        delta = sim - self._last_sim
        wall_delta = max(0.0, wall - self._last_wall)
        self._last_sim = sim
        self._last_wall = wall
        # Measurement counters use their own clock domains, independent of the
        # task budgets: simulator pause cannot add motion time, but the person
        # still spends real time deciding while WAITING_USER is active.
        if self.state == 'WAITING_USER':
            self.user_wait_elapsed += wall_delta
        if (delta >= 0.0 and self.state in {'NAVIGATING', 'RECOVERING'}
                and self.odom_moving and self.odom_received is not None
                and wall - self.odom_received <= ODOM_FRESHNESS):
            self.motion_elapsed += delta
        if delta < -1e-6:
            self.progress_pose = None
            self.progress_at = None
            if self.task_id and self.state not in TERMINAL:
                self.stop('simulation_reset', 'FAILED')
        elif self.state in ACTIVE and not self.awaiting_phrase:
            self.active_elapsed += max(0.0, delta)
        if (self.arm_pending and wall >= self.arm_deadline
                and self.state not in {'STOPPING', 'FAULTED'}):
            self.stop('motion_arm_timeout', 'FAILED')
        if (self.nav_phase == 'sending' and wall >= self.send_deadline
                and self.state not in {'STOPPING', 'FAULTED'}):
            self.stop('goal_response_timeout', 'FAILED')
        if self.state in ACTIVE and self.active_elapsed >= self.task_timeout:
            self.stop('task_timeout', 'FAILED')
        elif (self.nav_phase is not None and self.nav_started is not None
              and sim - self.nav_started >= self.nav_timeout
              and self.state not in {'STOPPING', 'FAULTED'}):
            self.stop('navigation_timeout', 'WAITING_USER')
        if (self.state in {'WAITING_USER', 'LOCATING'} and self.wait_deadline is not None
                and wall >= self.wait_deadline):
            self.stop('user_wait_timeout', 'FAILED')
        if self.state in {'STOPPING', 'FAULTED'}:
            if (self.nav_phase is None and self.arm_inflight is None and self.stopped()
                    and (self.state == 'FAULTED' or self.stop_destination != 'ARRIVED'
                         or self.arrival_verified)):
                faulted = self.state == 'FAULTED'
                self.state = 'FAILED' if faulted else self.stop_destination
                reason = 'stop_confirmed_after_fault' if faulted else self.stop_reason
                if self.state == 'LOCATING':
                    # Between search legs: confirmed stop, then the next look.
                    self.goal_pose = None
                    self.distance_remaining = float('nan')
                    self.emit('searching', reason, self.stop_detail)
                    self.effect('locate', payload=self.payload, task_id=self.task_id,
                                attempt_id=self.attempt_id)
                    return
                if self.state == 'WAITING_USER':
                    self.wait_deadline = wall + self.user_wait_timeout
                    kind = 'clarify' if reason == 'staged_listen' else 'waiting'
                else:
                    kind = {'ARRIVED': 'arrived', 'CANCELED': 'stopped'}.get(self.state, 'failed')
                self.emit(kind, reason, self.stop_detail)
            elif self.state != 'FAULTED' and wall >= self.stop_deadline:
                self.state = 'FAULTED'
                self.emit('status', 'stop_unconfirmed')
        if (self.state in {'NAVIGATING', 'RECOVERING'} and self.progress_at is not None
                and sim - self.progress_at >= 15.0 and not self.progress_warned):
            self.progress_warned = True
            self.emit('status', 'no_progress_observed')
        if (self.nav_phase == 'active' and self.state not in {'STOPPING', 'FAULTED'}
                and (self.motion_armed or self.arm_pending)):
            self.effect('heartbeat', token=self.token)
