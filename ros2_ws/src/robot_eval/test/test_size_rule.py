"""Post-hoc size-rule check (robot_eval/size_rule.py)."""
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for package in ('robot_eval', 'medbot_sim', 'robot_vision'):
    sys.path.insert(0, str(ROOT / package))
from medbot_sim import furniture  # noqa: E402
from robot_eval import size_rule  # noqa: E402
from robot_vision import classes  # noqa: E402

LAYOUT = furniture.load(str(ROOT / 'medbot_sim' / 'config' / 'furniture.yaml'))


def det(instance, category, centre, long_side, short_side, label='chair', score=0.9, n=300):
    cx, cy = centre
    hx, hy = long_side / 2.0, short_side / 2.0
    hull = [[cx - hx, cy - hy], [cx + hx, cy - hy], [cx + hx, cy + hy], [cx - hx, cy + hy]]
    return {'label': label, 'score': score, 'box': [0, 0, 1, 1],
            'truth': {'instance': instance, 'category': category, 'label_fits': True},
            'rgbd': {'ok': True, 'centre': [cx, cy], 'n': n, 'hull': hull,
                     'extent': [long_side, short_side], 'height': 0.6}}


def frame(t, camera_xy, detections):
    return {'t': t, 'frame': int(t), 'task_state': 'LOCATING',
            'camera': [camera_xy[0], camera_xy[1], 1.0], 'camera_yaw': 0.0,
            'detections': detections}


class FakeTrack:
    def __init__(self, x, y):
        self.centre = (x, y)


def test_short_rule_splits_chair_and_armchair_on_the_short_side():
    # A chair merged with a table edge: the long rule calls it an armchair.
    assert size_rule.top_category(classes.category_weights('chair', 0.78)) == 'armchair'
    assert size_rule.top_category(size_rule.weights_short('chair', 0.78, 0.45)) == 'chair'
    assert size_rule.top_category(size_rule.weights_short('chair', 0.84, 0.69)) == 'armchair'
    # Unchanged: the table, the sofa test on the long side, no extent at all.
    assert size_rule.weights_short('dining table', 1.6, 0.9) == [('table', 1.0)]
    assert size_rule.weights_short('couch', 1.9, 1.0) == classes.category_weights('couch', 1.9)
    assert size_rule.weights_short('chair', None, None) == classes.category_weights('chair', None)
    assert size_rule.weights_short('couch', 0.9, 0.5) == [('armchair', classes.AMBIGUOUS_WEIGHT)]


def test_true_sides_come_from_the_layout():
    long_side, short_side = size_rule.true_sides(LAYOUT, 'chair_1')
    assert abs(long_side - 0.540) < 1e-6 and abs(short_side - 0.431) < 1e-6
    long_side, short_side = size_rule.true_sides(LAYOUT, 'armchair_1')
    assert abs(long_side - 0.703) < 1e-6 and abs(short_side - 0.702) < 1e-6


def test_detection_rows_score_both_rules():
    frames = [frame(0.0, (0.0, 0.0), [
        det('chair_1', 'chair', (1.0, 1.0), 0.78, 0.45),        # merged with the table
        det('armchair_1', 'armchair', (3.0, 1.0), 0.84, 0.69),  # seen whole
        det('armchair_1', 'armchair', (3.0, 1.0), 0.76, 0.17),  # one face only
    ])]
    rows = size_rule.detection_rows(frames)
    assert [(r['ok_long'], r['ok_short']) for r in rows] == [(False, True), (True, True),
                                                             (True, False)]
    text = size_rule.detection_markdown(rows, LAYOUT)
    assert '| chair_1 | chair | 1 | 0.54 × 0.43 | 0.78 × 0.45 |' in text


def test_hull_points_fill_the_polygon_uniformly():
    rng = np.random.default_rng(1)
    pts = size_rule.hull_points([[0, 0], [2, 0], [2, 1], [0, 1]], 4000, rng)
    assert pts.shape == (4000, 2)
    assert (pts[:, 0] > -1e-9).all() and (pts[:, 0] < 2 + 1e-9).all()
    assert (pts[:, 1] > -1e-9).all() and (pts[:, 1] < 1 + 1e-9).all()
    assert abs((pts[:, 0] < 1.0).mean() - 0.5) < 0.05
    assert len(size_rule.hull_points([[0, 0], [1, 0]], 50, rng)) == 2


def test_map_to_world_inverts_the_offset():
    offset = (0.49, 1.77, -0.017)     # map = R(yaw) world + t
    wx, wy = -0.592, -1.736
    c, s = math.cos(offset[2]), math.sin(offset[2])
    x, y = size_rule.map_to_world(offset, offset[0] + c * wx - s * wy,
                                  offset[1] + s * wx + c * wy)
    assert abs(x - wx) < 1e-9 and abs(y - wy) < 1e-9


def test_choose_keeps_the_room_then_strong_evidence_then_the_nearest():
    far_strong, near_weak, near_ok, other_room = (FakeTrack(3, 0), FakeTrack(1, 0),
                                                  FakeTrack(1.5, 0), FakeTrack(9, 0))
    found = [(5.0, other_room), (2.0, far_strong), (1.2, near_ok), (0.4, near_weak)]
    assert size_rule.choose(found, (2.0, 0.0), (0.0, 0.0)) is near_ok
    assert size_rule.choose(found, None, (0.0, 0.0)) is other_room
    assert size_rule.choose([], None, (0.0, 0.0)) is None


def test_choice_constants_match_the_approach_manager():
    src = (ROOT / 'robot_approach' / 'scripts' / 'approach_manager.py').read_text(
        encoding='utf-8')
    for name in ('QUALIFIER_RADIUS_M', 'EVIDENCE_SHARE'):
        value = float(re.search(r'^%s = ([\d.]+)' % name, src, re.M).group(1))
        assert value == getattr(size_rule, name), name


def test_replay_finds_the_merged_kitchen_chair_only_by_the_short_side():
    record = {'trial_id': 'chair_kitchen_home_r0_V2', 'phrase': 'Знайди стілець на кухні',
              'target': 'chair_1', 'offset': [0.0, 0.0, 0.0],
              'furniture_gt': {'chair_1': [1.62, 1.75, 0.0], 'armchair_1': [-2.2, -1.75, 0.6],
                               'table_1': [2.35, 1.4, 1.5708]},
              'events': [{'sim': 10.0, 'kind': 'accepted', 'reason': 'locating_target'}]}
    taught = {'кухня': [2.05, 1.0, 1.57], 'вітальня': [-1.0, -1.0, 3.1]}
    frames = [frame(10.0 + k, (0.5, 0.5), [det('chair_1', 'chair', (1.59, 1.75), 0.78, 0.45)])
              for k in range(3)]
    first = size_rule.replay_episode(frames, record, LAYOUT, taught)
    assert first['long'] is None
    assert first['short']['instance'] == 'chair_1' and first['short']['t'] == 0.0
    assert first['short']['long_m'] > classes.CHAIR_MAX_M > first['short']['short_m']
    assert size_rule.verdict('chair_1', first['long'], first['short']) == 'fixes'


def test_verdicts_and_the_replay_table():
    a = {'instance': 'chair_2', 't': 8.0, 'long_m': 0.66, 'short_m': 0.52}
    b = {'instance': 'armchair_1', 't': 9.0, 'long_m': 0.9, 'short_m': 0.73}
    assert size_rule.verdict('armchair_1', a, b) == 'fixes'
    assert size_rule.verdict('chair_2', a, b) == 'breaks'
    assert size_rule.verdict('armchair_1', a, None) == 'avoids'
    assert size_rule.verdict('chair_2', a, dict(a)) == 'same'
    assert size_rule.verdict('table_1', a, b) == 'other'
    results = [{'trial_id': 'armchair_moved_home_r0_V2', 'target': 'armchair_1',
                'success': False, 'live': {'instance': 'chair_2', 't': 9.5},
                'long': a, 'short': None}]
    text = size_rule.replay_markdown(results)
    assert '**1 з 1**' in text
    assert 'chair_2, 8 с (0.66 × 0.52 м)' in text and 'знімає хибний вибір' in text
    # Where the long-rule replay does not reproduce the live choice, the
    # comparison of the rules says nothing about the live robot.
    mismatch = dict(results[0], live={'instance': 'armchair_1', 't': 9.0})
    assert size_rule.episode_verdict(mismatch) == 'mismatch'
    text = size_rule.replay_markdown(results + [mismatch])
    assert 'Серед 1 епізодів' in text and 'не рахується' in text
