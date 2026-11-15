"""Multi-session runs (robot_eval/sessions.py)."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'robot_eval'))
from robot_eval.sessions import block_key, continue_plan  # noqa: E402


def plan(created, scenarios, code='aaa'):
    return {'run_id': 't1_x', 'created_utc': created, 'args': {'limit': 24},
            'home_map': [0.0, 0.0, 0.0], 'code_sha256': code, 'variants': ['B0', 'S', 'ORACLE'],
            'sigmas': [10.0], 'scenarios': scenarios, 'rejected': []}


def test_the_first_session_plans_and_later_ones_keep_its_scenarios():
    first = [{'id': 'd1.0_b+030', 'distance': 1.0, 'bearing_deg': 30.0}]
    out, reused = continue_plan(None, plan('t1', first))
    assert not reused and out['scenarios'] == first and len(out['sessions']) == 1
    # A fresh stack made a different list (its map differs): the run's stays.
    other = [{'id': 'd1.0_b+045', 'distance': 1.0, 'bearing_deg': 45.0}]
    out2, reused = continue_plan(out, plan('t2', other, code='bbb'))
    assert reused and out2['scenarios'] == first and out2['created_utc'] == 't1'
    assert [s['created_utc'] for s in out2['sessions']] == ['t1', 't2']
    assert out2['sessions'][1]['code_sha256'] == 'bbb'
    assert len(out['sessions']) == 1            # the caller's plan is not modified


def test_a_plan_without_scenarios_is_replaced():
    out, reused = continue_plan({'run_id': 't1_x'}, plan('t1', [{'id': 'a'}]))
    assert not reused and out['scenarios'] == [{'id': 'a'}]


def test_block_key_strips_the_variant_even_without_a_block_field():
    assert block_key({'trial_id': 'd2.0_b+045_r1_s10_B0', 'variant': 'B0'}) == 'd2.0_b+045_r1_s10'
    assert block_key({'trial_id': 'd2.0_b+045_r1_s10_ORACLE', 'variant': 'ORACLE'}) == \
        'd2.0_b+045_r1_s10'
    assert block_key({'trial_id': 'chair_kitchen_north_r2_V0'}) == 'chair_kitchen_north_r2'
