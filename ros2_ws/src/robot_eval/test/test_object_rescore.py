"""T3 re-scoring with walls (robot_eval/object_rescore.py)."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for package in ('robot_eval', 'medbot_sim', 'robot_approach'):
    sys.path.insert(0, str(ROOT / package))
from medbot_sim import furniture  # noqa: E402
from robot_eval import object_rescore as rs  # noqa: E402

LAYOUT = furniture.load(str(ROOT / 'medbot_sim' / 'config' / 'furniture.yaml'))
CHAIR_1 = (furniture.instance_footprint(LAYOUT, 'chair_1'), (1.62, 1.75, 0.0))
DEFAULT_GT = {name: list(inst['pose']) for name, inst in LAYOUT['instances'].items()}


def record(trial_id, end, start=(0.35, 1.55, -1.57), **kw):
    r = {'task': 'T3', 'trial_id': trial_id, 'scene_id': 'chair_kitchen', 'start_id': 'north',
         'variant': 'V0', 'target': 'chair_1', 'furniture_gt': DEFAULT_GT,
         'robot_start_gt': list(start), 'robot_end_gt': list(end) + [0.0],
         'collision': False, 'n_utterances': 1, 'final_state': 'ARRIVED',
         'path_length_m': 7.0, 'success': True, 'success_at_1': True, 'false_arrival': False,
         'correct_instance': True, 'reference_length_m': 0.45, 'spl': 0.06}
    r.update(kw)
    return r


def test_segment_box_clipping():
    wall = (1.15, 1.25, -0.9, 2.55)
    assert rs.segment_hits_box((0.75, 1.45), (1.32, 1.53), wall)       # through the wall
    assert not rs.segment_hits_box((1.56, 1.13), (1.60, 1.53), wall)   # inside the kitchen
    assert not rs.segment_hits_box((0.0, -2.0), (2.0, -2.0), wall)     # through the door gap
    assert rs.segment_hits_box((1.20, 3.0), (1.20, 2.0), wall)         # along it, into it
    assert not rs.segment_hits_box((1.0, 3.0), (1.0, -3.0), wall)      # parallel, beside it


def test_the_kitchen_chair_is_not_reached_from_the_next_room():
    fp, pose = CHAIR_1
    # t3_full1, chair_kitchen_home_r0_V0: 0.58 m from the chair, behind the wall.
    ok, d = rs.in_success_zone(0.75, 1.45, fp, pose)
    assert not ok and abs(d - 0.57) < 0.02
    assert not rs.line_of_sight(0.75, 1.45, fp, pose)
    # The oracle's end in the kitchen, south of the chair.
    ok, d = rs.in_success_zone(1.56, 1.13, fp, pose)
    assert ok and 0.35 < d < 0.45


def test_ground_truth_grid_has_the_walls_and_the_furniture():
    grid = rs.gt_grid([CHAIR_1])
    assert grid.value_at(1.20, 1.00) >= rs.OCCUPIED   # kitchen wall
    assert grid.value_at(1.60, 1.75) >= rs.OCCUPIED   # the chair
    assert grid.value_at(1.20, -1.70) == 0            # the door
    assert grid.value_at(0.35, 1.55) == 0             # the north start


def test_reference_goes_round_through_the_door():
    others = [(furniture.instance_footprint(LAYOUT, n), tuple(p))
              for n, p in DEFAULT_GT.items() if n != 'chair_1']
    north = rs.reference_length((0.35, 1.55), CHAIR_1, others)
    assert north is not None and north > 4.5          # recorded: 0.28-0.48 m, behind the wall
    near = rs.reference_length((1.56, 0.60), CHAIR_1, others)
    assert near is not None and near < 0.6
    assert rs.reference_length((1.56, 1.13), CHAIR_1, others) == 0.0


def test_rescore_turns_the_success_behind_the_wall_into_a_false_arrival():
    behind = record('chair_kitchen_home_r0_V0', (0.75, 1.45), start=(-0.5, -1.8, 0.0),
                    path_length_m=3.63, reference_length_m=3.31, spl=0.90)
    kitchen = record('chair_kitchen_north_r0_ORACLE', (1.56, 1.13), variant='ORACLE',
                     path_length_m=7.13, reference_length_m=0.46, spl=0.06)
    skipped = {'task': 'T3', 'trial_id': 'x_V1', 'skipped': True}
    out, changes = rs.rescore_all([behind, kitchen, skipped], LAYOUT)
    b, k, s = out
    assert not b['success'] and b['false_arrival'] and b['spl'] == 0.0
    assert b['success_recorded'] and b['spl_recorded'] == 0.90 and not b['correct_instance']
    assert k['success'] and k['reference_length_m'] > 4.5 and 0.6 < k['spl'] < 0.9
    assert s == skipped
    assert changes == [('chair_kitchen_home_r0_V0', True, False)]
    text = rs.rescore_markdown(out, changes)
    assert 'chair_kitchen_home_r0_V0 (так → ні)' in text
    assert 'chair_kitchen|north' in text


def test_reference_is_shared_by_the_variants_of_a_block():
    cache = {}
    a = rs.rescore(record('b_V0', (1.56, 1.13)), LAYOUT, cache)
    b = rs.rescore(record('b_V2', (1.58, 1.10), variant='V2'), LAYOUT, cache)
    assert len(cache) == 1 and a['reference_length_m'] == b['reference_length_m']
    assert math.isfinite(a['reference_length_m'])
