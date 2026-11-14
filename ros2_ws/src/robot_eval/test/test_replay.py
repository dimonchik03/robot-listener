"""Offline ladder on a synthetic snapshot: every rung, same inputs."""
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'robot_eval'))
sys.path.insert(0, str(ROOT / 'robot_approach'))
from robot_eval.replay import RUNGS, replay_snapshot, summarize_rows

N_BEAMS = 400
RANGE_MAX = 8.0


def ray_circle(ox, oy, a, cx, cy, r):
    dx, dy = math.cos(a), math.sin(a)
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    disc = b * b - (fx * fx + fy * fy - r * r)
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t > 0 else None


def scan(circles):
    inc = 2.0 * math.pi / N_BEAMS
    ranges = []
    for i in range(N_BEAMS):
        a = -math.pi + i * inc
        hits = [d for d in (ray_circle(0.0, 0.0, a, *c) for c in circles) if d]
        ranges.append(min(hits) if hits else RANGE_MAX + 1.0)
    return {'t': 0.0, 'angle_min': -math.pi, 'angle_increment': inc,
            'range_min': 0.12, 'range_max': RANGE_MAX, 'ranges': ranges}


def snapshot(person=(2.5, 0.0), clutter=(), sigma_deg=10.0, bias_deg=0.0, seed=1):
    rng = random.Random(seed)
    true = math.atan2(person[1], person[0])
    frames = [{'t': 0.1 * i, 'azimuth_rad': rng.gauss(true + math.radians(bias_deg),
                                                       math.radians(sigma_deg)),
               'speech_energy': 0.9, 'device_vad': True, 'self_speech': False}
              for i in range(16)]
    legs = [(person[0], person[1] + 0.09, 0.06), (person[0], person[1] - 0.09, 0.06)]
    s = scan(legs + list(clutter))
    return {'snapshot_id': 'synthetic', 'scenario_id': 'x', 'repeat': 0, 'utterance': 1,
            'distance': math.hypot(*person), 'noise': {'sigma_deg': sigma_deg},
            'stationary': True, 'doa_window': frames,
            'poses_map': {'mic': [0.0, 0.0, 0.0], 'base': [0.0, 0.0, 0.0],
                          'lidar': [0.0, 0.0, 0.0]},
            'scans_mid': [s, s, s, s], 'scans_recent': [s] * 5, 'scan_latest': s,
            'map_sha': None, 'costmap_sha': None, 'person_map': list(person)}


def rows_by_rung(snap):
    return {r['rung']: r for r in replay_snapshot(snap, lambda sha: None)}


def test_every_rung_produces_one_row():
    rows = replay_snapshot(snapshot(), lambda sha: None)
    assert [r['rung'] for r in rows] == [r for r, _b, _g in RUNGS]


def test_clean_scene_full_method_and_oracle_reach_the_zone():
    rows = rows_by_rung(snapshot(sigma_deg=4.0))
    assert rows['A2.3']['outcome'] == 'commit' and rows['A2.3']['target_correct']
    assert rows['A2.3']['goal_in_zone']
    assert rows['ORACLE']['outcome'] == 'commit' and rows['ORACLE']['goal_in_zone']
    assert rows['ORACLE']['bearing_error_deg'] < 1e-9


def test_bearing_only_misjudges_range():
    rows = rows_by_rung(snapshot(person=(3.5, 0.0), sigma_deg=2.0))
    assert rows['A2.0']['outcome'] == 'commit'
    assert rows['A2.0']['person_error_m'] > 1.0 and not rows['A2.0']['target_correct']


def test_ladder_separates_rungs_over_many_noisy_snapshots():
    chair = [(1.3 * math.cos(math.radians(15)), 1.3 * math.sin(math.radians(15)), 0.15)]
    rows = []
    for seed in range(40):
        rows += replay_snapshot(snapshot(clutter=chair, sigma_deg=12.0, seed=seed),
                                lambda sha: None)
    by = {r: summarize_rows([x for x in rows if x['rung'] == r]) for r, _b, _g in RUNGS}
    # The full method commits to the wrong target less often than the naive baseline.
    assert by['A2.3']['wrong_commit'] < by['A2.1']['wrong_commit']
    assert by['A2.3']['correct_commit'] > by['A2.1']['correct_commit']
    assert by['ORACLE']['correct_commit'] == 40
