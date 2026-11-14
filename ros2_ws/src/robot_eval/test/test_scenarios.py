"""Scenario plan: placement validity, determinism, pairing and counterbalancing."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_eval.planning import OccGrid
from robot_eval.scenarios import (VARIANTS, generate, placement_check, relative_pose,
                                  trial_order, trial_seed)

RES = 0.05


def room(width_m=6.0, height_m=5.0, unknown_border=False):
    w, h = int(width_m / RES), int(height_m / RES)
    data = []
    for row in range(h):
        for col in range(w):
            edge = row in (0, h - 1) or col in (0, w - 1)
            data.append(100 if edge else 0)
    return OccGrid(data, w, h, RES, 0.0, 0.0)


def test_relative_pose_faces_the_robot():
    px, py, yaw = relative_pose((1.0, 1.0, math.pi / 2), 2.0, 0.0)
    assert math.isclose(px, 1.0, abs_tol=1e-9) and math.isclose(py, 3.0)
    assert math.isclose(yaw, -math.pi / 2)


def test_placement_rejects_walls_occlusion_and_unknown():
    grid = room()
    assert placement_check(grid, (1.0, 2.5), (3.0, 2.5)) == (True, 'ok')
    assert placement_check(grid, (1.0, 2.5), (5.8, 2.5))[1] == 'near_structure'
    assert placement_check(grid, (1.0, 2.5), (1.5, 2.5))[1] == 'too_close'
    assert placement_check(grid, (1.0, 2.5), (9.0, 2.5))[1] == 'off_map'
    for row in range(grid.height):
        grid.data[row * grid.width + int(2.0 / RES)] = 100     # wall at x = 2.0
    assert placement_check(grid, (1.0, 2.5), (3.5, 2.5))[1] == 'occluded'
    grid.data[int(2.5 / RES) * grid.width + int(4.5 / RES)] = -1
    assert placement_check(grid, (3.0, 2.5), (4.5, 2.5))[1] == 'unknown_floor'


def test_generate_is_deterministic_and_bounded():
    grid = room()
    home = (1.0, 2.5, 0.0)
    a = generate(grid, home, home[:2], [1.0, 2.0], range(-90, 91, 15), 3, seed=7)
    b = generate(grid, home, home[:2], [1.0, 2.0], range(-90, 91, 15), 3, seed=7)
    assert a == b
    scenarios, rejected = a
    assert sum(1 for s in scenarios if s['distance'] == 1.0) <= 3
    assert all(r['reason'] for r in rejected)
    assert len({s['id'] for s in scenarios}) == len(scenarios)


def test_every_variant_of_a_block_shares_the_seed():
    assert trial_seed(1, 'd2.0_b+030', 0) == trial_seed(1, 'd2.0_b+030', 0)
    assert trial_seed(1, 'd2.0_b+030', 0) != trial_seed(1, 'd2.0_b+030', 1)
    assert trial_seed(1, 'd2.0_b+030', 0) != trial_seed(1, 'd2.0_b+045', 0)


def test_trial_order_keeps_blocks_together_and_rotates_variants():
    scenarios = [{'id': 's%d' % i} for i in range(6)]
    variants = ['B0', 'S', 'ORACLE']
    order = trial_order(scenarios, variants, 1, seed=3)
    assert len(order) == 18
    firsts = []
    for i in range(0, 18, 3):
        block = order[i:i + 3]
        assert len({(s['id'], r) for s, r, _v in block}) == 1
        assert sorted(v for _s, _r, v in block) == sorted(variants)
        firsts.append(block[0][2])
    assert set(firsts) == set(variants)     # no variant always goes first


def test_variants_cover_the_ladder():
    assert VARIANTS['B0'] == {'bearing_mode': 'single_frame', 'grounding_mode': 'naive'}
    assert VARIANTS['S'] == {'bearing_mode': 'utterance', 'grounding_mode': 'full'}
    assert VARIANTS['ORACLE'] == {'bearing_mode': 'single_frame', 'grounding_mode': 'oracle'}
