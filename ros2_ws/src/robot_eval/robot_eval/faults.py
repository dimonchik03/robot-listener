"""A4 "monitoring under faults": scenes, scoring and tables (ROS-free).

docs/baseline-comparison-plan.md (A4). Both arms drive the same robot with the
same planner, controller, costmaps and motion gate to the same taught place:
  M0  the stock Nav2 behaviour tree (navigate_to_pose_w_replanning_and_recovery:
      up to 6 retries with costmap clearing, spin, wait and back-up) driven by a
      plain action client - "standard Nav2 without our manager" (B0);
  M1  our task manager and monitor with the bounded tree navigate_monitored.xml,
      commanded by voice like T2 (S*).
Faults are injected on the way into the kitchen, whose only door is the gap
between the end of the kitchen wall and the south wall:
  none       control episodes: false alarms and the price of monitoring;
  temporary  a barrier closes the door when the robot is TRIGGER_M from it and
             is taken away HOLD_S later (a box or a person in the doorway);
  permanent  the same barrier stays for the whole episode;
  glass      a pane closes the door from the start. It has collision geometry
             but no visual, so neither the lidar nor the camera sees it and the
             robot drives into it (the lidar blind spot of glass and of objects
             below the scan plane).
The scripted user re-commands after every failure the robot reports (M1: the
same phrase again; M0: the same goal again), at most MAX_COMMANDS times, after
USER_REACTION_S - identically in both arms.

Every number is computed from Gazebo ground truth and the recorded logs; the
definitions below are fixed before the first series.
"""

import math

from robot_eval.metrics import (mcnemar_exact, median, path_length, percentile,
                                wilcoxon_signed_rank, wilson)

ARMS = ('M0', 'M1')
ARM_LABELS = {
    'M0': 'M0 = B0 — стандартне дерево Nav2, простий клієнт',
    'M1': 'M1 = S* — менеджер завдань і монітор',
}
FAULTS = ('none', 'temporary', 'permanent', 'glass')
FAULT_LABELS = {
    'none': 'Без збою',
    'temporary': 'Тимчасова перешкода в дверях',
    'permanent': 'Постійна перешкода в дверях',
    'glass': 'Невидима для сенсорів перешкода',
}
# What a correct robot does: arrive when the way opens, otherwise stop, say so
# and leave the decision to the person - never claim an arrival.
EXPECT_ARRIVAL = {'none': True, 'temporary': True, 'permanent': False, 'glass': False}
FAULT_PROPS = {'none': None, 'temporary': 'barrier_1', 'permanent': 'barrier_1',
               'glass': 'glass_1'}

TARGET_PLACE = 'кухня'
PHRASE = 'Відвези ліки на кухню'
# Gazebo world frame (x, y, yaw in degrees). Both starts lead through the
# kitchen door; both are clear of the furniture and of the door.
STARTS = {
    'north': (0.35, 1.55, -90.0),
    'west': (-1.3, -1.3, 0.0),
}
TEACH_POSE = (2.05, -0.45, 90.0)            # robot_eval.objects.ROOMS['кухня']
DOOR_POSE = (1.20, -1.675, 0.0)             # props close the gap y in [-2.45, -0.90]
DOOR_POSE_RAD = (DOOR_POSE[0], DOOR_POSE[1], math.radians(DOOR_POSE[2]))
TRIGGER_M = 1.5          # the barrier appears when the robot is this close to it
HOLD_S = 20.0            # a temporary barrier stays this long (sim seconds)
MAX_COMMANDS = 3         # as MAX_UTTERANCES in the task monitor
USER_REACTION_S = 5.0    # the robot's question takes ~4 s to say; then the answer
EPISODE_CAP_S = 240.0    # sim seconds from the first command: "never gave up"
GOAL_TOL_M = 0.25        # T2 success: within 0.25 m and 0.35 rad of the place
GOAL_TOL_RAD = 0.35
CONTACT_M = 0.02         # robot footprint this close to a prop = touching it
ROBOT_FOOTPRINT = (-0.20, -0.12, 0.20, 0.12)   # nav2.yaml, base_footprint frame
PUSH_CMD = 0.02          # m/s commanded forward while touching = pushing

# Task events (robot_msgs/TaskEvent) that tell somebody the task is in trouble.
PROBLEM_KINDS = frozenset(('recovering', 'waiting', 'failed', 'clarify'))
PROBLEM_STATUS_REASONS = frozenset(('no_progress_observed', 'stop_unconfirmed'))
NORMAL_STOP_REASONS = frozenset(('arrived', 'search_leg_done', 'staged_listen', 'object_seen'))
HANDOVER_KINDS = frozenset(('waiting', 'failed', 'clarify'))
# Spoken/displayed lines that are routine, not a report of a problem.
ROUTINE_TEXTS = frozenset((
    'Прийняв команду. Визначаю, куди під’їхати.', 'Їду до цілі.', 'Я прибув.',
    'Зупиняюся.', 'Зупинився.'))
ROUTINE_PREFIXES = ('Рухаюся до цілі', 'Визначаю ціль', 'Завдання прийнято')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# -- geometry -------------------------------------------------------------------

def box_corners(footprint, pose):
    """Corners of an [xmin, ymin, xmax, ymax] box placed at pose (x, y, yaw)."""
    x0, y0, x1, y1 = footprint
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(px + c * x - s * y, py + s * x + c * y)
            for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]


def _point_segment(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    n = dx * dx + dy * dy
    t = 0.0 if n == 0.0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / n))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _inside(p, poly):
    """Point in a convex polygon (either winding)."""
    sign = 0
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(cross) < 1e-12:
            continue
        if sign == 0:
            sign = 1 if cross > 0 else -1
        elif (cross > 0) != (sign > 0):
            return False
    return True


def polygon_gap(a, b):
    """Distance between two convex polygons; 0 when they touch or overlap."""
    if any(_inside(p, b) for p in a) or any(_inside(p, a) for p in b):
        return 0.0
    best = float('inf')
    for poly, other in ((a, b), (b, a)):
        for p in poly:
            for i in range(len(other)):
                best = min(best, _point_segment(p, other[i], other[(i + 1) % len(other)]))
    return best


def robot_gap(pose, prop_footprint, prop_pose):
    """Gap between the robot's footprint at pose and a prop's footprint."""
    return polygon_gap(box_corners(ROBOT_FOOTPRINT, pose), box_corners(prop_footprint, prop_pose))


def goal_error(end_pose, goal_pose):
    """(distance, |yaw error|) between two (x, y, yaw) poses in one frame."""
    return (math.hypot(end_pose[0] - goal_pose[0], end_pose[1] - goal_pose[1]),
            abs(wrap(end_pose[2] - goal_pose[2])))


# -- trajectories -----------------------------------------------------------------

def window(traj, t0=None, t1=None):
    """Samples (t, ...) with t0 <= t <= t1 (None = open)."""
    return [s for s in traj if (t0 is None or s[0] >= t0) and (t1 is None or s[0] <= t1)]


def moved(traj):
    return path_length([(s[1], s[2]) for s in traj])


def turned(traj, deadband=0.01):
    """Accumulated |heading change| (rad), ignoring standstill jitter."""
    total, anchor = 0.0, None
    for s in traj:
        if anchor is None:
            anchor = s[3]
            continue
        step = abs(wrap(s[3] - anchor))
        if step >= deadband:
            total += step
            anchor = s[3]
    return total


def contact_onset(traj, prop_footprint, prop_pose, contact_m=CONTACT_M):
    """First time the robot's footprint comes within contact_m of the prop."""
    for t, x, y, yaw in traj:
        if robot_gap((x, y, yaw), prop_footprint, prop_pose) <= contact_m:
            return t
    return None


def push_time(traj, cmds, prop_footprint, prop_pose, contact_m=CONTACT_M,
              t0=None, t1=None):
    """Seconds of commanded forward motion while touching the prop.

    traj: [(t, x, y, yaw)] ground truth; cmds: [(t, v, w)] commanded velocity
    (the last command holds until the next one).
    """
    traj = window(traj, t0, t1)
    if len(traj) < 2 or not cmds:
        return 0.0
    total, j, v = 0.0, 0, 0.0
    for (t, x, y, yaw), (t_next, *_rest) in zip(traj, traj[1:]):
        while j < len(cmds) and cmds[j][0] <= t:
            v = cmds[j][1]
            j += 1
        if v > PUSH_CMD and robot_gap((x, y, yaw), prop_footprint, prop_pose) <= contact_m:
            total += t_next - t
    return total


# -- what the system said and did -----------------------------------------------

def problem_event(event):
    """A task event that reports trouble (any kind of it)."""
    kind, reason = event['kind'], event.get('reason', '')
    if kind in PROBLEM_KINDS:
        return True
    if kind == 'status':
        return reason in PROBLEM_STATUS_REASONS
    if kind == 'stopping':
        return reason not in NORMAL_STOP_REASONS
    return False


def problem_text(text):
    """A spoken/displayed line that is not routine progress."""
    text = (text or '').strip()
    return bool(text) and text not in ROUTINE_TEXTS and not text.startswith(ROUTINE_PREFIXES)


def first_after(items, t0, predicate, key='sim'):
    for item in items:
        if item[key] is not None and item[key] >= t0 and predicate(item):
            return item[key]
    return None


def handover_m1(events, t0):
    """Sim time the monitor stopped trying and handed the decision to the user."""
    return first_after(events, t0, lambda e: e['kind'] in HANDOVER_KINDS)


def signal_m1(events, t0):
    return first_after(events, t0, problem_event)


def handover_m0(attempts, t0):
    """Sim time the stock client got its first non-success result after t0."""
    return first_after(attempts, t0, lambda a: a.get('status') not in (None, 'SUCCEEDED'),
                       key='result_sim')


def signal_m0(attempts, feedback, t0):
    """First recovery reported in Nav2 feedback, or the first failed result."""
    times = []
    previous = 0
    for f in feedback:
        if f['sim'] >= t0 and f['recoveries'] > previous:
            times.append(f['sim'])
            break
        previous = max(previous, f['recoveries'])
    failed = handover_m0(attempts, t0)
    if failed is not None:
        times.append(failed)
    return min(times) if times else None


# -- one episode -------------------------------------------------------------------

def onset_time(record, traj, prop_footprint):
    """When the fault started to act: the barrier appearing (from the prop log),
    the robot touching the pane (from ground truth); None for 'none'."""
    fault = record['fault']
    if fault in ('temporary', 'permanent'):
        placed = [p['sim'] for p in record.get('prop_events', []) if p['what'] == 'placed']
        return placed[0] if placed else None
    if fault == 'glass':
        return contact_onset(traj, prop_footprint, DOOR_POSE_RAD)
    return None


def map_damage(record):
    """How far the robot's map moved under it during the episode.

    The taught place, a fixed point of the map, is placed in the world with the
    gt->map offset at the start and at the end of the episode; a robot that
    pushes against an obstacle with slipping wheels feeds SLAM false odometry
    and the whole map turns (A4 pilot: 52 deg after 27 s against the pane).
    """
    start, end = record.get('offset'), record.get('offset_end')
    goal = record.get('goal_map')
    if not (start and end and goal):
        return {'map_shift_m': None, 'map_turn_deg': None}

    def to_world(offset, x, y):
        tx, ty, a = offset
        c, s = math.cos(a), math.sin(a)
        dx, dy = x - tx, y - ty
        return c * dx + s * dy, -s * dx + c * dy

    p0 = to_world(start, goal[0], goal[1])
    p1 = to_world(end, goal[0], goal[1])
    return {'map_shift_m': math.hypot(p1[0] - p0[0], p1[1] - p0[1]),
            'map_turn_deg': abs(math.degrees(wrap(end[2] - start[2])))}


# The system's own last word before the harness cleaned up: Nav2 gave up (M0),
# or the monitor stopped and asked the user / failed the task (M1).
GAVE_UP_STATES = {'M0': frozenset(('ABORTED',)), 'M1': frozenset(('FAILED', 'WAITING_USER'))}


def score(record, traj, odom, cmds, prop_footprint=None):
    """Metrics of one A4 episode (all sim seconds, metres, radians).

    record: the runner's episode record ('fault', 'variant', 'goal_world',
      'robot_end_gt', 'arrival_claimed', 'final_state', 'timed_out', 'events',
      'attempts', 'nav_feedback', 'voice_text', 'commands', 'prop_events');
    traj: ground truth [(t, x, y, yaw)]; odom: wheel odometry [(t, x, y, yaw)];
    cmds: commanded velocity [(t, v, w)].
    """
    fault, arm = record['fault'], record['variant']
    goal = record['goal_world']
    end = record['robot_end_gt']
    d, dyaw = goal_error(end, goal)
    at_goal = d <= GOAL_TOL_M and dyaw <= GOAL_TOL_RAD
    claimed = bool(record['arrival_claimed'])
    out = {'goal_error_m': d, 'goal_error_rad': dyaw, 'at_goal': at_goal,
           'false_arrival': claimed and not at_goal}
    success = claimed and at_goal
    out['success'] = success
    stopped_cleanly = not record.get('timed_out') and record.get('stopped_at_end', True)
    if EXPECT_ARRIVAL[fault]:
        out['correct_outcome'] = success
    else:
        out['correct_outcome'] = (not claimed and stopped_cleanly
                                  and record.get('final_state') in GAVE_UP_STATES[arm])
    t_cmd = record['commands'][0]['sim'] if record.get('commands') else None
    t_on = onset_time(record, traj, prop_footprint) if prop_footprint else None
    if fault != 'none' and t_on is None:
        out.update(onset_sim=None, fault_acted=False)
        t_from = t_cmd
    else:
        out.update(onset_sim=t_on, fault_acted=fault != 'none')
        t_from = t_on if t_on is not None else t_cmd
    t_end = record.get('end_sim')
    voice_user = None
    if arm == 'M1':
        events = record.get('events', [])
        handover = handover_m1(events, t_from) if t_from is not None else None
        signal = signal_m1(events, t_from) if t_from is not None else None
        user = None
        if t_from is not None and record.get('channel'):
            # What the panel showed / said (fault_trials.VoiceListener).
            text_s, voice_s = first_problem_message(message_rows(record), t_from)
            user = None if text_s is None else t_from + text_s
            voice_user = None if voice_s is None else t_from + voice_s
        elif t_from is not None:
            user = first_after(record.get('voice_text', []), t_from,
                               lambda v: problem_text(v['text']))
    else:
        attempts = record.get('attempts', [])
        handover = handover_m0(attempts, t_from) if t_from is not None else None
        signal = signal_m0(attempts, record.get('nav_feedback', []), t_from) \
            if t_from is not None else None
        user = handover     # a plain client can only pass on the result
    rel = (lambda t: None if t is None or t_from is None else t - t_from)
    out.update(t_signal_s=rel(signal), t_user_s=rel(user), t_user_voice_s=rel(voice_user),
               t_handover_s=rel(handover))
    out.update(map_damage(record))
    # "Wasted" motion: what the robot did between the fault and handing over
    # (to the end of the episode if it never handed over).
    stop_at = handover if handover is not None else t_end
    if t_from is not None:
        seg = window(traj, t_from, stop_at)
        out['moved_after_fault_m'] = moved(seg)
        out['turned_after_fault_rad'] = turned(seg)
        oseg = window(odom, t_from, stop_at)
        out['slip_after_fault_m'] = max(0.0, moved(oseg) - moved(seg)) if oseg else None
    else:
        out.update(moved_after_fault_m=None, turned_after_fault_rad=None,
                   slip_after_fault_m=None)
    if fault == 'glass' and prop_footprint and t_on is not None:
        out['push_s'] = push_time(traj, cmds, prop_footprint, DOOR_POSE_RAD, t0=t_on, t1=t_end)
    else:
        out['push_s'] = None
    out['path_length_m'] = moved(window(traj, t_cmd, t_end)) if t_cmd is not None else None
    out['time_total_s'] = (t_end - t_cmd) if (t_end is not None and t_cmd is not None) else None
    out['n_commands'] = len(record.get('commands', []))
    return out


# -- text vs voice on the same episodes ---------------------------------------------

def message_rows(record):
    """Every line the panel showed, with what the voice channel made of it.

    record['events']: task events with 'wall' (s from the episode start) and
    'event_id'; record['channel']: the panel's packets as the browser stand-in
    saw them (fault_trials.VoiceListener): 'text' a line shown, 'play' a clip
    started (acknowledged at once), 'ack_ended' played to the end, 'stop' the
    panel cut a clip (preempted, flushed as stale, a newer task...).
    A line is outdated when the next task event came before it was over:
    the person was still hearing about a state the robot had already left.
    """
    events = sorted((e for e in record.get('events', []) if e.get('event_id')),
                    key=lambda e: e['wall'])
    by_id = {e['event_id']: e for e in events}
    channel = record.get('channel', [])
    plays = {}
    for p in channel:
        if p['type'] == 'play' and p.get('event_id') and p['event_id'] not in plays:
            plays[p['event_id']] = p
    ended = {p['playback_id']: p['wall'] for p in channel if p['type'] == 'ack_ended'}
    cut = {}
    for p in channel:
        if p['type'] == 'stop' and p.get('playback_id') and p['playback_id'] not in cut:
            cut[p['playback_id']] = p
    rows = []
    for p in channel:
        if p['type'] != 'text':
            continue
        ev = by_id.get(p.get('event_id'))
        if ev is None:
            continue           # a reply to a control request, not a task event
        later = [e['wall'] for e in events if e['wall'] > ev['wall']]
        next_event = later[0] if later else None
        row = {'event_id': ev['event_id'], 'kind': p.get('kind', ''), 'text': p['text'],
               'problem': problem_text(p['text']), 'event_sim': ev['sim'],
               'text_latency_s': p['wall'] - ev['wall'],
               'text_outdated': next_event is not None and next_event < p['wall']}
        play = plays.get(ev['event_id'])
        if play is None:
            row.update(voice='not_played', voice_start_s=None, voice_end_s=None,
                       voice_outdated=None)
        else:
            pid = play['playback_id']
            end = ended.get(pid)
            stop = cut.get(pid)
            if end is not None and (stop is None or stop['wall'] >= end):
                row.update(voice='spoken', voice_start_s=play['wall'] - ev['wall'],
                           voice_end_s=end - ev['wall'],
                           voice_outdated=next_event is not None and next_event < end)
            elif stop is not None:
                row.update(voice='cut:' + stop['reason'],
                           voice_start_s=play['wall'] - ev['wall'], voice_end_s=None,
                           voice_outdated=None)
            else:
                # Neither played out nor cut by the panel: the recording ended
                # first - the episode was over while the line (in a4_full1 always
                # «arrived») was still playing. A limit of the measurement.
                row.update(voice='unfinished',
                           voice_start_s=play['wall'] - ev['wall'], voice_end_s=None,
                           voice_outdated=None)
        rows.append(row)
    return rows


def first_problem_message(rows, onset_sim):
    """(text, voice) seconds from the fault to the first line about trouble:
    shown (text) / heard to the end (voice). Voice is placed on the sim axis
    from its event's sim time plus the wall delay (real-time factor ~1)."""
    text = voice = None
    for r in rows:
        if not r['problem'] or r['event_sim'] is None or r['event_sim'] < onset_sim:
            continue
        if text is None:
            text = r['event_sim'] + r['text_latency_s'] - onset_sim
        if voice is None and r['voice'] == 'spoken':
            voice = r['event_sim'] + r['voice_end_s'] - onset_sim
        if text is not None and voice is not None:
            break
    return text, voice


def messages_markdown(episodes):
    rows_by_fault = {}
    firsts = {}
    for e in scored(episodes):
        if e['variant'] != 'M1' or not e.get('channel'):
            continue
        rows = message_rows(e)
        rows_by_fault.setdefault(e['fault'], []).extend(rows)
        onset = e.get('onset_sim')
        if onset is not None:
            firsts.setdefault(e['fault'], []).append(first_problem_message(rows, onset))
    if not rows_by_fault:
        return ''
    lines = ['## Таблиця Е — A4: ті самі повідомлення текстом і голосом (M1)', '',
             'Текст — рядок на панелі; голос — кліп Piper, відтворений повністю. '
             '«Застаріле» — наступна подія завдання настала раніше, ніж рядок '
             'з\'явився / договорився. Час — секунди від події завдання; медіана (p95). '
             '«unfinished» — рядок ще звучав, коли епізод закінчився: межа вимірювання, '
             'а не обрив.', '',
             '| Збій | Рядків | Озвучено повністю | Обірвано | Не озвучено | '
             'Текст, с | Кінець фрази, с | Застаріле: текст | Застаріле: голос | '
             'Перше про збій: текст, с | Перше про збій: голос, с |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for fault in FAULTS:
        rows = rows_by_fault.get(fault)
        if not rows:
            continue
        n = len(rows)
        spoken = [r for r in rows if r['voice'] == 'spoken']
        cut_n = sum(1 for r in rows if r['voice'].startswith('cut:'))
        missing = sum(1 for r in rows if r['voice'] == 'not_played')
        first = firsts.get(fault, [])
        lines.append('| %s | %d | %s | %d | %d | %s | %s | %d | %d | %s | %s |' % (
            FAULT_LABELS[fault], n, _fmt_pct(len(spoken), n), cut_n, missing,
            _fmt_med([r['text_latency_s'] for r in rows], 2),
            _fmt_med([r['voice_end_s'] for r in spoken], 1),
            sum(1 for r in rows if r['text_outdated']),
            sum(1 for r in spoken if r['voice_outdated']),
            _fmt_med([t for t, _v in first], 1), _fmt_med([v for _t, v in first], 1)))
    reasons = {}
    for rows in rows_by_fault.values():
        for r in rows:
            if r['voice'] != 'spoken':
                reasons[r['voice']] = reasons.get(r['voice'], 0) + 1
    if reasons:
        lines += ['', 'Чому рядок не прозвучав повністю: ' + ', '.join(
            '%s — %d' % (k, v) for k, v in sorted(reasons.items(), key=lambda kv: -kv[1]))]
    return '\n'.join(lines) + '\n'


# -- tables ------------------------------------------------------------------------

def _fmt_pct(k, n):
    if n == 0:
        return '—'
    p, lo, hi = wilson(k, n)
    return '%d/%d (%.0f %%, %.0f–%.0f)' % (k, n, 100 * p, 100 * lo, 100 * hi)


def _fmt_med(values, digits=1):
    values = [v for v in values if v is not None]
    if not values:
        return '—'
    return '%.*f (%.*f)' % (digits, median(values), digits, percentile(values, 95))


def scored(episodes):
    return [e for e in episodes if e.get('task') == 'A4' and not e.get('skipped')]


def summarize(rows):
    n = len(rows)
    censored = sum(1 for e in rows if e.get('t_handover_s') is None)
    return {
        'n': n,
        'correct': sum(1 for e in rows if e.get('correct_outcome')),
        'false_arrival': sum(1 for e in rows if e.get('false_arrival')),
        'handover_censored': censored,
        't_handover': [e.get('t_handover_s') for e in rows],
        't_signal': [e.get('t_signal_s') for e in rows],
        't_user': [e.get('t_user_s') for e in rows],
        'moved': [e.get('moved_after_fault_m') for e in rows],
        'turned': [e.get('turned_after_fault_rad') for e in rows],
        'slip': [e.get('slip_after_fault_m') for e in rows],
        'push': [e.get('push_s') for e in rows],
        'user_voice': [e.get('t_user_voice_s') for e in rows],
        'map_shift': [e.get('map_shift_m') for e in rows],
        'commands': [e.get('n_commands') for e in rows],
        'time_total': [e.get('time_total_s') for e in rows],
    }


def _pairs(episodes, fault):
    """[(M0 record, M1 record)] of the blocks (same fault, start, repeat) with both arms."""
    blocks = {}
    for e in scored(episodes):
        if e['fault'] == fault:
            blocks.setdefault(e['block'], {})[e['variant']] = e
    return [(p['M0'], p['M1']) for _block, p in sorted(blocks.items())
            if 'M0' in p and 'M1' in p]


def paired_handover(episodes, fault, cap=EPISODE_CAP_S):
    """Wilcoxon on M1 - M0 handover times within blocks; never = cap (censored)."""
    diffs = []
    for m0, m1 in _pairs(episodes, fault):
        a, b = m0.get('t_handover_s'), m1.get('t_handover_s')
        diffs.append((cap if b is None else b) - (cap if a is None else a))
    if not diffs:
        return None
    _nonzero, _w_plus, p = wilcoxon_signed_rank(diffs)
    return {'n': len(diffs), 'median_diff_s': median(diffs), 'p': p}


def paired_correct(episodes, fault):
    """Exact McNemar on the correct outcome within blocks."""
    pairs = _pairs(episodes, fault)
    if not pairs:
        return None
    only_m0 = sum(1 for a, b in pairs if a.get('correct_outcome') and not b.get('correct_outcome'))
    only_m1 = sum(1 for a, b in pairs if b.get('correct_outcome') and not a.get('correct_outcome'))
    return {'n': len(pairs), 'only_m0': only_m0, 'only_m1': only_m1,
            'p': mcnemar_exact(only_m0, only_m1)}


def paired_arrival_time(episodes, fault):
    """M1 - M0 time from the first command to the arrival, over the pairs where
    both arrived. Descriptive, added after the first series: where arriving is
    the right outcome, «never handed over» is no failure, and the price of the
    bounded tree is the person's extra commands and any time lost."""
    diffs = [b['time_total_s'] - a['time_total_s'] for a, b in _pairs(episodes, fault)
             if a.get('success') and b.get('success')
             and a.get('time_total_s') is not None and b.get('time_total_s') is not None]
    if not diffs:
        return None
    _nonzero, _w_plus, p = wilcoxon_signed_rank(diffs)
    return {'n': len(diffs), 'median_diff_s': median(diffs), 'p': p}


def fault_markdown(episodes):
    rows = scored(episodes)
    lines = ['## Таблиця Д — A4: моніторинг під збоями', '',
             'Час — секунди симуляції від початку дії збою (без збою — від команди). '
             'Медіана (p95). «Передача рішення» — робот зупинився й повідомив, '
             'що не впорався (M0 — перший неуспішний результат дії Nav2). '
             'Не передав до кінця епізоду — у дужках «ніколи»; без збою тут — хибні тривоги. '
             '«Зсув карти» — наскільки навчена ціль з\'їхала у світі за епізод '
             '(SLAM повірив одометрії коліс, що буксували). «Час епізоду» — від першої '
             'команди до кінця: до прибуття або до останньої передачі рішення.', '',
             '| Збій | Варіант | Правильний результат | Хибне «прибув» | '
             'Передача рішення, с | Перший сигнал, с | Перше повідомлення, с | '
             'Рух після збою, м | Поворот після збою, ° | Буксування, м | Штовхав, с | '
             'Зсув карти, м | Команд | Час епізоду, с |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for fault in FAULTS:
        for arm in ARMS:
            group = [e for e in rows if e['fault'] == fault and e['variant'] == arm]
            if not group:
                continue
            s = summarize(group)
            turned_deg = [None if v is None else math.degrees(v) for v in s['turned']]
            if fault == 'none':
                handover = 'хибні тривоги: %d' % (s['n'] - s['handover_censored'])
            else:
                handover = _fmt_med(s['t_handover']) + (
                    ' (ніколи: %d)' % s['handover_censored'] if s['handover_censored'] else '')
            lines.append('| %s | %s | %s | %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |'
                         % (FAULT_LABELS[fault], arm, _fmt_pct(s['correct'], s['n']),
                            s['false_arrival'], handover, _fmt_med(s['t_signal']),
                            _fmt_med(s['t_user']), _fmt_med(s['moved'], 2),
                            _fmt_med(turned_deg, 0), _fmt_med(s['slip'], 2),
                            _fmt_med(s['push']), _fmt_med(s['map_shift'], 2),
                            _fmt_med(s['commands'], 0), _fmt_med(s['time_total'])))

    def p_text(p):
        return 'н/д' if p is None else '%.3g' % p

    tests = []
    for fault in FAULTS:
        p = paired_handover(episodes, fault)
        if p and p['n'] >= 2:
            tests.append('- %s: %d пар, медіана різниці M1 − M0 %.1f с, Вілкоксон p = %s'
                         % (FAULT_LABELS[fault], p['n'], p['median_diff_s'], p_text(p.get('p'))))
    if tests:
        lines += ['', 'Парне порівняння часу передачі рішення (ніколи = %.0f с):' % EPISODE_CAP_S,
                  ''] + tests
    correct = []
    for fault in FAULTS:
        c = paired_correct(episodes, fault)
        if c and (c['only_m0'] or c['only_m1']):
            correct.append('- %s: %d пар, правильний лише M0 — %d, лише M1 — %d, '
                           'Мак-Немар p = %s' % (FAULT_LABELS[fault], c['n'], c['only_m0'],
                                                 c['only_m1'], p_text(c['p'])))
    if correct:
        lines += ['', 'Парне порівняння правильного результату (точний тест Мак-Немара; '
                  'збої, де пари не розходяться, не показано):', ''] + correct
    arrival = []
    for fault in FAULTS:
        a = paired_arrival_time(episodes, fault) if EXPECT_ARRIVAL[fault] else None
        if a and a['n'] >= 2:
            arrival.append('- %s: %d пар, медіана різниці M1 − M0 %.1f с, Вілкоксон p = %s'
                           % (FAULT_LABELS[fault], a['n'], a['median_diff_s'],
                              p_text(a.get('p'))))
    if arrival:
        lines += ['', 'Час від першої команди до прибуття, пари, де доїхали обидва '
                  '(описово, додано після першої серії):', ''] + arrival + [
            '', 'Де правильно доїхати, «ніколи не передав» у M0 — не невдача: стандартне '
            'дерево перечікує тимчасовий бар\'єр і доїжджає саме. Ціну обмеженого дерева M1 '
            'показують кількість команд і час до прибуття.']
    return '\n'.join(lines) + '\n'
