"""A4 fault scenes, scoring and tables (robot_eval/faults.py)."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for package in ('robot_eval', 'medbot_sim', 'robot_approach'):
    sys.path.insert(0, str(ROOT / package))
from medbot_sim import furniture
from robot_eval import faults
from robot_eval.objects import STRUCTURE

LAYOUT = furniture.load(str(ROOT / 'medbot_sim' / 'config' / 'furniture.yaml'))
KITCHEN_WALL_END_Y = -0.90      # apartment.sdf: wall_kitchen spans y in [-0.9, 2.5]
SOUTH_WALL_INNER_Y = -2.45


def box_of(footprint, pose):
    xs, ys = zip(*faults.box_corners(footprint, pose))
    return min(xs), max(xs), min(ys), max(ys)


def test_box_corners_and_gaps():
    square = (-0.5, -0.5, 0.5, 0.5)
    a = faults.box_corners(square, (0.0, 0.0, 0.0))
    assert sorted(a) == sorted([(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)])
    b = faults.box_corners(square, (2.0, 0.0, math.pi / 2))
    assert abs(faults.polygon_gap(a, b) - 1.0) < 1e-9
    touching = faults.box_corners(square, (1.0, 0.0, 0.0))
    assert faults.polygon_gap(a, touching) < 1e-9
    overlapping = faults.box_corners(square, (0.3, 0.2, 0.4))
    assert faults.polygon_gap(a, overlapping) == 0.0
    # Corner-to-corner along the diagonal.
    c = faults.box_corners(square, (2.0, 2.0, 0.0))
    assert abs(faults.polygon_gap(a, c) - math.sqrt(2.0)) < 1e-9


def test_robot_gap_measures_from_the_footprint_not_the_centre():
    pane = (-0.025, -0.8, 0.025, 0.8)
    door = (1.2, -1.675, 0.0)
    # Facing the pane, centre 0.5 m in front of its face: the bumper is 0.30 m away.
    robot = (1.2 - 0.025 - 0.5, -1.675, 0.0)
    assert abs(faults.robot_gap(robot, pane, door) - 0.30) < 1e-9
    # Side-on, the half-width (0.12 m) counts instead of the half-length.
    robot = (1.2 - 0.025 - 0.5, -1.675, math.pi / 2)
    assert abs(faults.robot_gap(robot, pane, door) - 0.38) < 1e-9


def test_props_close_the_kitchen_door_and_nothing_else():
    for prop in ('barrier_1', 'glass_1'):
        fp = furniture.prop_footprint(LAYOUT, prop)
        x0, x1, y0, y1 = box_of(fp, faults.DOOR_POSE_RAD)
        # Spans the whole gap, overlapping both wall ends a little.
        assert y0 <= SOUTH_WALL_INNER_Y and y1 >= KITCHEN_WALL_END_Y, prop
        assert y1 - KITCHEN_WALL_END_Y < 0.1 and SOUTH_WALL_INNER_Y - y0 < 0.1, prop
        # Within the door's thickness band, not reaching into the rooms.
        assert x0 > 1.2 - 0.2 and x1 < 1.2 + 0.2, prop
    # Parked outside the apartment (|x| > 3.1 or |y| > 2.6).
    for prop in furniture.prop_names(LAYOUT):
        x, y, _yaw = LAYOUT['props'][prop]['pose']
        assert abs(x) > 3.6 or abs(y) > 3.1, prop


def test_starts_are_free_and_far_from_the_trigger():
    boxes = [box_of(furniture.instance_footprint(LAYOUT, n),
                    (i['pose'][0], i['pose'][1], i['pose'][2]))
             for n, i in LAYOUT['instances'].items()]
    barrier = furniture.prop_footprint(LAYOUT, 'barrier_1')
    robot_r = math.hypot(0.20, 0.12)
    for sid, (x, y, yaw_deg) in faults.STARTS.items():
        for x0, x1, y0, y1 in list(STRUCTURE) + boxes:
            dx = max(x0 - x, 0.0, x - x1)
            dy = max(y0 - y, 0.0, y - y1)
            assert math.hypot(dx, dy) > robot_r + 0.1, (sid, (x0, x1, y0, y1))
        gap = faults.robot_gap((x, y, math.radians(yaw_deg)), barrier, faults.DOOR_POSE_RAD)
        assert gap > faults.TRIGGER_M + 0.5, sid


def test_motion_measures():
    line = [(0.1 * k, 0.05 * k, 0.0, 0.0) for k in range(21)]
    assert abs(faults.moved(line) - 1.0) < 1e-9
    assert faults.turned(line) == 0.0
    spin = [(0.1 * k, 0.0, 0.0, faults.wrap(0.1 * k)) for k in range(80)]
    assert abs(faults.turned(spin) - 7.9) < 1e-6
    assert faults.moved(spin) == 0.0
    picked = [round(s[0], 6) for s in faults.window(line, 0.45, 0.75)]
    assert picked == [0.5, 0.6, 0.7]
    assert len(faults.window(line, None, 0.25)) == 3 and len(faults.window(line, 1.95)) == 1


def pane_approach():
    """Robot drives at 0.25 m/s at the pane, stops against it and stays."""
    pane = furniture.prop_footprint(LAYOUT, 'glass_1')
    face = faults.DOOR_POSE[0] + pane[0]       # x of the pane's near face
    contact_x = face - 0.20                    # centre when the bumper touches
    traj, cmds, odom = [], [], []
    x, t = contact_x - 1.0, 0.0
    while t <= 20.0:
        traj.append((t, x, faults.DOOR_POSE[1], 0.0))
        odom.append((t, x + max(0.0, t - 4.0) * 0.25, faults.DOOR_POSE[1], 0.0))  # wheels slip
        cmds.append((t, 0.25, 0.0))
        x = min(contact_x, x + 0.25 * 0.1)
        t = round(t + 0.1, 6)
    return pane, traj, cmds, odom


def test_contact_onset_and_push_time_and_slip():
    pane, traj, cmds, odom = pane_approach()
    onset = faults.contact_onset(traj, pane, faults.DOOR_POSE_RAD)
    assert onset is not None and 3.8 <= onset <= 4.0
    push = faults.push_time(traj, cmds, pane, faults.DOOR_POSE_RAD, t0=onset, t1=20.0)
    assert 15.5 <= push <= 16.2
    idle = [(t, 0.0, 0.0) for t, _v, _w in cmds]
    assert faults.push_time(traj, idle, pane, faults.DOOR_POSE_RAD, t0=onset) == 0.0


def test_event_and_text_classification():
    assert faults.problem_event({'kind': 'recovering', 'reason': 'nav2_recovery'})
    assert faults.problem_event({'kind': 'status', 'reason': 'no_progress_observed'})
    assert not faults.problem_event({'kind': 'status', 'reason': ''})
    assert faults.problem_event({'kind': 'stopping', 'reason': 'navigation_timeout'})
    assert not faults.problem_event({'kind': 'stopping', 'reason': 'arrived'})
    assert not faults.problem_event({'kind': 'navigating', 'reason': 'goal_accepted'})
    assert faults.problem_text('Не встигаю дістатися цілі. Спробувати ще раз чи скасувати завдання?')
    assert faults.problem_text('Шукаю інший маршрут.')
    assert not faults.problem_text('Їду до цілі.')
    assert not faults.problem_text('Рухаюся до цілі. Ціль: кухня.')
    assert not faults.problem_text('')


def m1_events(t0):
    return [{'sim': t0 - 5.0, 'kind': 'accepted', 'reason': 'locating_target'},
            {'sim': t0 - 4.5, 'kind': 'navigating', 'reason': 'goal_accepted'},
            {'sim': t0 + 15.0, 'kind': 'status', 'reason': 'no_progress_observed'},
            {'sim': t0 + 55.0, 'kind': 'stopping', 'reason': 'navigation_timeout'},
            {'sim': t0 + 56.0, 'kind': 'waiting', 'reason': 'navigation_timeout'}]


def test_handover_and_signal_times():
    events = m1_events(100.0)
    assert faults.signal_m1(events, 100.0) == 115.0
    assert faults.handover_m1(events, 100.0) == 156.0
    attempts = [{'sent_sim': 90.0, 'result_sim': 150.0, 'status': 'ABORTED'},
                {'sent_sim': 155.0, 'result_sim': 200.0, 'status': 'SUCCEEDED'}]
    feedback = [{'sim': 95.0, 'recoveries': 0}, {'sim': 104.0, 'recoveries': 1},
                {'sim': 110.0, 'recoveries': 2}]
    assert faults.handover_m0(attempts, 100.0) == 150.0
    assert faults.signal_m0(attempts, feedback, 100.0) == 104.0
    # A recovery before the fault is not a reaction to it.
    early = [{'sim': 95.0, 'recoveries': 1}, {'sim': 101.0, 'recoveries': 1}]
    assert faults.signal_m0(attempts, early, 100.0) == 150.0


def base_record(fault, arm, **kw):
    record = {'task': 'A4', 'fault': fault, 'variant': arm, 'block': '%s|north|r0' % fault,
              'goal_world': [2.05, -0.45, math.pi / 2], 'robot_end_gt': [2.07, -0.43, 1.6],
              'arrival_claimed': True, 'final_state': 'ARRIVED', 'timed_out': False,
              'stopped_at_end': True, 'commands': [{'k': 1, 'sim': 10.0}],
              'events': [], 'attempts': [], 'nav_feedback': [], 'voice_text': [],
              'prop_events': [], 'end_sim': 60.0}
    record.update(kw)
    return record


def test_score_control_episode_success_and_false_arrival():
    traj = [(10.0 + k, 0.1 * k, 0.0, 0.0) for k in range(51)]
    s = faults.score(base_record('none', 'M1'), traj, traj, [])
    assert s['success'] and s['correct_outcome'] and not s['false_arrival']
    assert s['onset_sim'] is None and s['t_handover_s'] is None
    assert abs(s['path_length_m'] - 5.0) < 1e-6 and s['time_total_s'] == 50.0
    far = base_record('none', 'M0', robot_end_gt=[1.5, -0.45, 1.57], final_state='SUCCEEDED')
    s = faults.score(far, traj, traj, [])
    assert s['false_arrival'] and not s['success'] and not s['correct_outcome']


def test_score_permanent_barrier_m0_gives_up_correctly():
    attempts = [{'k': 1, 'sent_sim': 10.0, 'result_sim': 95.0, 'status': 'ABORTED'}]
    record = base_record('permanent', 'M0', arrival_claimed=False, final_state='ABORTED',
                         robot_end_gt=[0.6, -1.6, 0.0], attempts=attempts,
                         nav_feedback=[{'sim': 33.0, 'recoveries': 1}],
                         prop_events=[{'sim': 30.0, 'what': 'placed', 'prop': 'barrier_1'}],
                         end_sim=95.0)
    traj = [(10.0 + 0.5 * k, 0.0, 0.0, faults.wrap(0.05 * k)) for k in range(171)]
    fp = furniture.prop_footprint(LAYOUT, 'barrier_1')
    s = faults.score(record, traj, traj, [], fp)
    assert s['correct_outcome'] and not s['false_arrival']
    assert s['onset_sim'] == 30.0
    assert s['t_handover_s'] == 65.0 and s['t_signal_s'] == 3.0 and s['t_user_s'] == 65.0
    assert s['turned_after_fault_rad'] > 6.0


def test_score_glass_m1_that_never_hands_over_is_wrong():
    pane, traj, cmds, odom = pane_approach()
    record = base_record('glass', 'M1', arrival_claimed=False, final_state='NAVIGATING',
                         timed_out=True, stopped_at_end=False, robot_end_gt=list(traj[-1][1:]),
                         commands=[{'k': 1, 'sim': 0.0}], end_sim=20.0)
    s = faults.score(record, traj, odom, cmds, pane)
    assert not s['correct_outcome']
    assert s['t_handover_s'] is None and s['fault_acted']
    assert s['slip_after_fault_m'] > 3.5 and s['push_s'] > 15.0


def test_fault_table_renders_and_pairs_blocks():
    episodes = []
    for r in range(3):
        for arm, handover in (('M0', None), ('M1', 40.0 + r)):
            e = base_record('glass', arm, block='glass|north|r%d' % r)
            e.update(variant=arm, trial_id='glass_north_r%d_%s' % (r, arm),
                     correct_outcome=handover is not None, false_arrival=False,
                     t_handover_s=handover, t_signal_s=handover, t_user_s=handover,
                     moved_after_fault_m=0.0, turned_after_fault_rad=0.0,
                     slip_after_fault_m=1.0, push_s=handover or 200.0, n_commands=3)
            episodes.append(e)
    text = faults.fault_markdown(episodes)
    assert 'Невидима для сенсорів перешкода' in text
    assert '(ніколи: 3)' in text
    assert '3 пар' in text
    p = faults.paired_handover(episodes, 'glass')
    assert p['n'] == 3 and p['median_diff_s'] == 41.0 - faults.EPISODE_CAP_S
    c = faults.paired_correct(episodes, 'glass')
    assert (c['n'], c['only_m0'], c['only_m1']) == (3, 0, 3) and abs(c['p'] - 0.25) < 1e-9
    assert 'правильний лише M0 — 0, лише M1 — 3, Мак-Немар p = 0.25' in text
    assert 'Час від першої команди до прибуття' not in text   # nothing arrived: no pairs


def test_temporary_barrier_price_is_commands_and_arrival_time():
    episodes = []
    for r, (t0, t1) in enumerate(((42.0, 46.0), (44.0, 40.0), (43.0, 47.0))):
        for arm, total, cmds in (('M0', t0, 1), ('M1', t1, 3)):
            e = base_record('temporary', arm, block='temporary|north|r%d' % r)
            e.update(trial_id='temporary_north_r%d_%s' % (r, arm), correct_outcome=True,
                     success=True, false_arrival=False, t_handover_s=None if arm == 'M0' else 4.0,
                     time_total_s=total, n_commands=cmds)
            episodes.append(e)
    a = faults.paired_arrival_time(episodes, 'temporary')
    assert a['n'] == 3 and a['median_diff_s'] == 4.0
    assert faults.paired_arrival_time(episodes, 'permanent') is None
    c = faults.paired_correct(episodes, 'temporary')
    assert c['only_m0'] == c['only_m1'] == 0 and c['p'] == 1.0
    text = faults.fault_markdown(episodes)
    assert '| 43.0 (43.9) |' in text and '| 46.0 (46.9) |' in text   # time per episode
    assert 'Мак-Немар' not in text                                    # pairs agree
    assert 'Тимчасова перешкода в дверях: 3 пар, медіана різниці M1 − M0 4.0 с' in text
    assert 'перечікує тимчасовий бар\'єр' in text


def channel_episode():
    """Monitor warns (no progress), then gives up; the arrival line of an
    earlier attempt is cut by a newer task event."""
    events = [
        {'sim': 100.0, 'wall': 0.0, 'kind': 'accepted', 'reason': 'locating_target',
         'event_id': 'e1'},
        {'sim': 100.5, 'wall': 0.5, 'kind': 'navigating', 'reason': 'goal_accepted',
         'event_id': 'e2'},
        {'sim': 120.0, 'wall': 20.0, 'kind': 'status', 'reason': 'no_progress_observed',
         'event_id': 'e3'},
        {'sim': 160.0, 'wall': 60.0, 'kind': 'stopping', 'reason': 'navigation_timeout',
         'event_id': 'e4'},
        {'sim': 160.4, 'wall': 60.4, 'kind': 'waiting', 'reason': 'navigation_timeout',
         'event_id': 'e5'},
    ]
    channel = [
        {'wall': 0.01, 'type': 'text', 'event_id': 'e1', 'kind': 'accepted',
         'text': 'Прийняв команду. Визначаю, куди під’їхати.'},
        {'wall': 0.30, 'type': 'play', 'event_id': 'e1', 'playback_id': 'p1', 'duration_s': 2.6},
        {'wall': 0.51, 'type': 'text', 'event_id': 'e2', 'kind': 'navigating',
         'text': 'Їду до цілі.'},
        {'wall': 2.90, 'type': 'ack_ended', 'playback_id': 'p1'},
        {'wall': 3.00, 'type': 'play', 'event_id': 'e2', 'playback_id': 'p2', 'duration_s': 1.0},
        {'wall': 4.00, 'type': 'ack_ended', 'playback_id': 'p2'},
        {'wall': 20.02, 'type': 'text', 'event_id': 'e3', 'kind': 'status',
         'text': 'Поки не просуваюся до цілі. Ціль: кухня.'},
        {'wall': 21.0, 'type': 'play', 'event_id': 'e3', 'playback_id': 'p3', 'duration_s': 3.0},
        {'wall': 24.0, 'type': 'ack_ended', 'playback_id': 'p3'},
        {'wall': 60.01, 'type': 'text', 'event_id': 'e4', 'kind': 'stopping',
         'text': 'Зупиняюся.'},
        {'wall': 60.2, 'type': 'play', 'event_id': 'e4', 'playback_id': 'p4', 'duration_s': 1.0},
        {'wall': 60.41, 'type': 'text', 'event_id': 'e5', 'kind': 'waiting',
         'text': 'Не встигаю дістатися цілі. Спробувати ще раз чи скасувати завдання?'},
        {'wall': 60.45, 'type': 'stop', 'playback_id': 'p4', 'reason': 'new_attempt'},
        {'wall': 61.4, 'type': 'play', 'event_id': 'e5', 'playback_id': 'p5', 'duration_s': 4.5},
        {'wall': 65.9, 'type': 'ack_ended', 'playback_id': 'p5'},
    ]
    return events, channel


def test_message_rows_pair_text_and_voice():
    events, channel = channel_episode()
    rows = faults.message_rows({'events': events, 'channel': channel})
    assert [r['event_id'] for r in rows] == ['e1', 'e2', 'e3', 'e4', 'e5']
    accepted, navigating, stuck, stopping, waiting = rows
    assert accepted['voice'] == 'spoken' and abs(accepted['voice_end_s'] - 2.9) < 1e-9
    # "Прийняв..." was still being said when "Їду до цілі" happened.
    assert accepted['voice_outdated'] and not accepted['text_outdated']
    assert stuck['problem'] and abs(stuck['text_latency_s'] - 0.02) < 1e-9
    assert abs(stuck['voice_end_s'] - 4.0) < 1e-9 and not stuck['voice_outdated']
    assert stopping['voice'] == 'cut:new_attempt' and stopping['voice_end_s'] is None
    assert waiting['voice'] == 'spoken' and abs(waiting['voice_end_s'] - 5.5) < 1e-9
    text, voice = faults.first_problem_message(rows, onset_sim=110.0)
    assert abs(text - 10.02) < 1e-9 and abs(voice - 14.0) < 1e-9


def test_messages_table_counts_cut_lines():
    events, channel = channel_episode()
    episode = base_record('glass', 'M1', events=events, channel=channel, onset_sim=110.0,
                          trial_id='glass_north_r0_M1')
    text = faults.messages_markdown([episode])
    assert 'Невидима для сенсорів перешкода' in text
    assert '| 5 | 4/5' in text
    assert 'cut:new_attempt — 1' in text
    assert faults.messages_markdown([base_record('none', 'M0')]) == ''


def test_a_line_still_playing_when_the_episode_ends_is_unfinished_not_cut():
    events = [{'sim': 100.0, 'wall': 0.0, 'kind': 'arrived', 'reason': 'arrived',
               'event_id': 'e1'}]
    channel = [{'wall': 0.01, 'type': 'text', 'event_id': 'e1', 'kind': 'arrived',
                'text': 'Прибув: кухня.'},
               {'wall': 0.2, 'type': 'play', 'event_id': 'e1', 'playback_id': 'p1',
                'duration_s': 1.5}]
    rows = faults.message_rows({'events': events, 'channel': channel})
    assert rows[0]['voice'] == 'unfinished' and rows[0]['voice_end_s'] is None
    text = faults.messages_markdown([base_record('none', 'M1', events=events, channel=channel)])
    assert '| Без збою | 1 | 0/1 (0 %, 0–79) | 0 | 0 |' in text
    assert 'unfinished — 1' in text


def test_map_damage_moves_the_taught_place():
    record = {'offset': [0.5, 1.8, 0.0], 'offset_end': [0.5, 1.8, 0.0], 'goal_map': [2.5, 1.3, 1.6]}
    assert faults.map_damage(record) == {'map_shift_m': 0.0, 'map_turn_deg': 0.0}
    record['offset_end'] = [0.5, 1.8, math.radians(52.0)]
    d = faults.map_damage(record)
    assert abs(d['map_turn_deg'] - 52.0) < 1e-9
    # The taught place sits r = |(2.0, -0.5)| from the offset's origin: a 52 deg
    # turn of the map moves it along a chord 2 r sin(26 deg) ~ 1.81 m.
    r = math.hypot(2.5 - 0.5, 1.3 - 1.8)
    assert abs(d['map_shift_m'] - 2.0 * r * math.sin(math.radians(26.0))) < 1e-9
    assert faults.map_damage({'offset': [0, 0, 0]}) == {'map_shift_m': None, 'map_turn_deg': None}


def test_score_takes_first_message_times_from_the_panel_channel():
    events, channel = channel_episode()
    record = base_record('permanent', 'M1', arrival_claimed=False, final_state='WAITING_USER',
                         robot_end_gt=[0.6, -1.6, 0.0], events=events, channel=channel,
                         prop_events=[{'sim': 110.0, 'what': 'placed', 'prop': 'barrier_1'}],
                         commands=[{'k': 1, 'sim': 99.0}], end_sim=170.0,
                         offset=[0.5, 1.8, 0.0], offset_end=[0.5, 1.8, 0.0],
                         goal_map=[2.5, 1.3, 1.6])
    s = faults.score(record, [(99.0, 0.0, 0.0, 0.0), (170.0, 0.0, 0.0, 0.0)], [], [],
                     furniture.prop_footprint(LAYOUT, 'barrier_1'))
    assert s['onset_sim'] == 110.0 and s['correct_outcome']
    assert abs(s['t_user_s'] - 10.02) < 1e-9 and abs(s['t_user_voice_s'] - 14.0) < 1e-9
    assert s['t_signal_s'] == 10.0 and abs(s['t_handover_s'] - 50.4) < 1e-9
    assert s['map_shift_m'] == 0.0
