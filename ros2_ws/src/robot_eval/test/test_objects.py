"""T3 scenes, scoring and tables (robot_eval/objects.py)."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for package in ('robot_eval', 'medbot_sim', 'robot_approach'):
    sys.path.insert(0, str(ROOT / package))
from medbot_sim import furniture
from robot_eval.objects import (OBJECT_POINTS, ROOMS, SCENES, STARTS, VARIANTS, add_session,
                                chosen_instance, layout_problems, object_markdown,
                                object_reference, object_success, scene_poses,
                                vision_markdown, vision_rows)
from robot_eval.planning import OccGrid

LAYOUT = furniture.load(str(ROOT / 'medbot_sim' / 'config' / 'furniture.yaml'))


def test_every_scene_is_a_valid_layout_and_names_a_real_target():
    for scene in SCENES:
        sid, target, phrase, moved = scene
        assert target in LAYOUT['instances'], sid
        assert set(moved) <= set(LAYOUT['instances']), sid
        assert phrase.startswith('Знайди'), sid
        assert layout_problems(LAYOUT, scene_poses(LAYOUT, scene)) == [], sid


def test_moved_scenes_really_move_the_target_away_from_the_taught_point():
    for sid, target, _phrase, moved in SCENES:
        if target not in moved:
            continue
        x0, y0, _ = LAYOUT['instances'][target]['pose']
        x1, y1, _ = moved[target]
        assert math.hypot(x1 - x0, y1 - y0) > 1.0, sid


def test_start_poses_and_rooms_are_clear_of_every_scene():
    places = list(STARTS.values()) + list(ROOMS.values())
    for scene in SCENES:
        poses = scene_poses(LAYOUT, scene)
        for x, y, _yaw in places:
            for name, pose in poses.items():
                fp = furniture.instance_footprint(LAYOUT, name)
                assert furniture.signed_distance(x, y, fp, pose) > 0.35, (scene[0], name, x, y)


def test_object_points_cover_every_target():
    assert set(OBJECT_POINTS.values()) == {s[1] for s in SCENES}
    assert set(VARIANTS.values()) == {'memory', 'rgb_lidar', 'rgbd', 'oracle'}


def test_success_zone_and_collision_edge():
    fp, pose = [-0.5, -0.5, 0.5, 0.5], (0.0, 0.0, 0.0)
    assert object_success((1.0, 0.0), fp, pose) == (True, 0.5)
    assert not object_success((1.2, 0.0), fp, pose)[0]
    assert not object_success((0.55, 0.0), fp, pose)[0]     # nose in the table


def test_reference_goes_around_the_other_furniture():
    grid = OccGrid([0] * (100 * 60), 100, 60, 0.05, -2.5, -1.5)
    target = ([-0.3, -0.3, 0.3, 0.3], (1.5, 0.0, 0.0))
    wall = ([-0.1, -1.0, 0.1, 1.0], (0.0, 0.0, 0.0))
    length, path = object_reference(grid, (-1.5, 0.0), target, [wall])
    # Straight would be 3.0 - 0.3 - 0.6 = 2.1 m; the wall forces a detour.
    assert length is not None and length > 2.4
    # A synthetic frame: the walls of apartment.sdf do not apply here.
    assert object_success(path[-1], *target, walls=())[0]


def test_chosen_instance_is_the_nearest_footprint():
    boxes = {'a': ([-0.2, -0.2, 0.2, 0.2], (0.0, 0.0, 0.0)),
             'b': ([-0.2, -0.2, 0.2, 0.2], (2.0, 0.0, 0.0))}
    assert chosen_instance((1.5, 0.0), boxes)[0] == 'b'
    assert chosen_instance(None, boxes)[0] is None


def episode(variant, block, success, spl):
    return {'task': 'T3', 'variant': variant, 'block': block, 'scene_id': 'table_moved',
            'success': success, 'success_at_1': success, 'correct_instance': success,
            'spl': spl, 'time_to_arrival_s': 20.0 if success else None,
            'n_utterances': 1, 'search_legs': 3}


def test_tables_render_with_pairs():
    eps = [episode('V0', 'b%d' % k, False, 0.0) for k in range(4)] + \
          [episode('V2', 'b%d' % k, True, 0.8) for k in range(4)]
    text = object_markdown(eps)
    assert 'V0 = B0' in text and 'V0 → V2 | 4 | 0 / 4' in text
    rows = vision_rows([{'detections': [
        {'label': 'dining table', 'score': 0.7,
         'truth': {'instance': 'table_1', 'label_fits': True},
         'rgbd': {'ok': True, 'centre': [0, 0], 'edge_m': -0.2, 'centre_error_m': 0.1},
         'rgb_lidar': {'ok': True, 'centre': [0, 0], 'edge_m': 0.6, 'centre_error_m': 0.9}},
        {'label': 'bench', 'score': 0.6, 'truth': {'instance': 'table_1', 'label_fits': False}},
    ]}])
    assert len(rows) == 1 and rows[0]['rgbd_edge'] == -0.2 and rows[0]['rgb_lidar_edge'] == 0.6
    table = vision_markdown(rows)
    assert 'V2 — RGB-D | 1 | 100' in table
    assert 'V1 — RGB + лідар | 1 | 100 % [21–100] | 0 %' in table


def test_bystander_stands_in_the_kitchen_door_clear_of_every_scene():
    from robot_eval.objects import BYSTANDER
    _name, x, y, _yaw = BYSTANDER
    assert 1.25 < x < 1.8 and -2.45 < y < -0.9        # just inside the kitchen door
    for sx, sy, _syaw in STARTS.values():
        assert math.hypot(sx - x, sy - y) > 1.5
    for scene in SCENES:
        for name, pose in scene_poses(LAYOUT, scene).items():
            fp = furniture.instance_footprint(LAYOUT, name)
            assert furniture.signed_distance(x, y, fp, pose) > 0.5, (scene[0], name)


def test_add_session_keeps_every_stack_of_a_series():
    plan1 ={'run_id': 't3_x', 'task': 'T3', 'created_utc': 't1', 'args': {'limit': 32},
             'code_sha256': 'aaa'}
    doc, stack = add_session({}, plan1, {'кухня': [2.5, 1.3, 1.6]})
    assert stack == '1' and doc['taught'] == {'кухня': [2.5, 1.3, 1.6]}
    assert doc['stacks']['1']['code_sha256'] == 'aaa'
    assert doc['sessions'] == [{'stack': 1, 'created_utc': 't1', 'args': {'limit': 32},
                                'code_sha256': 'aaa'}]
    # A fresh stack teaches again: stack 2; the first one stays.
    plan2 = dict(plan1, created_utc='t2', code_sha256='bbb')
    doc, stack = add_session(doc, plan2, {'кухня': [2.6, 1.2, 1.6]})
    assert stack == '2' and doc['stacks']['1']['taught']['кухня'] == [2.5, 1.3, 1.6]
    assert doc['stacks']['2']['code_sha256'] == 'bbb' and doc['created_utc'] == 't1'
    # --skip-teach on the same stack goes on with stack 2.
    doc, stack = add_session(doc, dict(plan1, created_utc='t3'), None)
    assert stack == '2' and [s['stack'] for s in doc['sessions']] == [1, 2, 2]
    assert len(doc['stacks']) == 2


def test_add_session_reads_the_hand_made_first_series_and_a_bare_skip_teach():
    old = {'run_id': 't3_full1', 'taught': {'кухня': [2.5, 1.27, 1.6]},
           'code_sha256': 'old', 'created_utc': 't0'}
    doc, stack = add_session(old, {'created_utc': 't1', 'code_sha256': 'new'},
                             {'кухня': [2.4, 1.3, 1.6]})
    assert stack == '2' and doc['stacks']['1']['code_sha256'] == 'old'
    assert old.get('stacks') is None          # the caller's doc is not modified
    doc, stack = add_session({}, {'created_utc': 't1', 'code_sha256': 'c'}, None)
    assert stack == '1' and doc['stacks']['1']['taught'] is None
    assert 'note' in doc['stacks']['1']
