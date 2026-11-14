"""Offline ladder: every rung of A2 on the SAME recorded inputs.

A snapshot holds exactly what the live estimator and grounder saw for one
utterance: the DoA frames of the phrase, the scans around its midpoint and the
latest scan, the TF poses at the midpoint, the map and the costmap. Replaying
all rungs on one snapshot gives a perfectly paired comparison - same noise
realization, same scans - which online trials cannot give (each online run is a
new physical episode).

The rungs call the very functions the live nodes call (robot_approach.bearing,
robot_approach.grounding), so offline and online cannot drift apart.
"""

import math
from types import SimpleNamespace

from robot_approach.bearing import estimate
from robot_approach.goals import Grid
from robot_approach.grounding import (ground_bearing, ground_full, ground_naive,
                                      ground_oracle)
from robot_eval.metrics import come_here_success, wrap

# (rung, bearing mode, grounding mode); docs/baseline-comparison-plan.md, A2.
RUNGS = (
    ('A2.0', 'single_frame', 'bearing'),
    ('A2.1', 'single_frame', 'naive'),
    ('A2.2', 'utterance', 'naive'),
    ('A2.3', 'utterance', 'full'),
    ('ORACLE', None, 'oracle'),
)
# A committed estimate further than this from the true body centre went to
# something else (furniture, a wall, the other person).
CORRECT_TARGET_M = 0.5
N_SCANS_MIN = 3
N_SCANS_MAX = 5
ASK_STATUSES = ('ambiguous', 'no_cluster', 'ray_blocked')


def grid_from_dict(d):
    if d is None:
        return None
    return Grid(d['data'], d['width'], d['height'], d['resolution'],
                d['origin_x'], d['origin_y'])


def scan_from_dict(d):
    return SimpleNamespace(ranges=d['ranges'], angle_min=d['angle_min'],
                           angle_increment=d['angle_increment'],
                           range_min=d['range_min'], range_max=d['range_max'])


def window_from_snapshot(snap):
    """(frame, gate_ok) pairs. The runner only speaks while the robot stands
    still and records that flag; a moving snapshot keeps its truth."""
    gate = bool(snap.get('stationary', True))
    return [(SimpleNamespace(**f), gate) for f in snap['doa_window']]


def full_scans(snap):
    """Same selection as acoustic_grounder.select_scans."""
    mid = [scan_from_dict(s) for s in snap.get('scans_mid', [])][:N_SCANS_MAX]
    if len(mid) >= N_SCANS_MIN:
        return mid, False
    return [scan_from_dict(s) for s in snap.get('scans_recent', [])][-N_SCANS_MAX:], True


def replay_snapshot(snap, load_grid):
    """One row per rung for one recorded utterance."""
    mic = snap['poses_map']['mic']
    base = snap['poses_map']['base']
    lidar = tuple(snap['poses_map']['lidar'])
    origin = (mic[0], mic[1])
    robot_xy = (base[0], base[1])
    mic_yaw_offset = wrap(mic[2] - base[2])
    person = tuple(snap['person_map'])
    theta_true = math.atan2(person[1] - mic[1], person[0] - mic[0])
    true_range = math.hypot(person[0] - mic[0], person[1] - mic[1])
    map_grid = grid_from_dict(load_grid(snap.get('map_sha')))
    costmap = grid_from_dict(load_grid(snap.get('costmap_sha')))
    window = window_from_snapshot(snap)
    latest = scan_from_dict(snap['scan_latest']) if snap.get('scan_latest') else None

    rows = []
    for rung, bearing_mode, grounding_mode in RUNGS:
        row = {'snapshot': snap.get('snapshot_id'), 'trial_id': snap.get('trial_id'),
               'scenario_id': snap.get('scenario_id'), 'repeat': snap.get('repeat'),
               'utterance': snap.get('utterance'), 'distance': snap.get('distance'),
               'bearing_deg': snap.get('bearing_deg'), 'noise': snap.get('noise'),
               'rung': rung, 'true_range_m': true_range}
        sigma = math.radians(8.0)
        if grounding_mode == 'oracle':
            theta = theta_true
            res = ground_oracle(person, origin, robot_xy, costmap)
        else:
            est = estimate(bearing_mode, window)
            if not est['ok']:
                row.update(outcome='ask', reason=est['reason'])
                rows.append(row)
                continue
            theta = wrap(base[2] + est['azimuth'] + mic_yaw_offset)
            sigma = est['sigma']
            if grounding_mode == 'bearing':
                res = ground_bearing(origin, theta)
            elif grounding_mode == 'naive':
                if latest is None:
                    row.update(outcome='fail', reason='no_scan_recorded')
                    rows.append(row)
                    continue
                res = ground_naive(latest, lidar, origin, theta)
            else:
                scans, substituted = full_scans(snap)
                row['substituted_scans'] = substituted
                res = ground_full(scans, lidar, origin, theta, sigma, map_grid,
                                  costmap, robot_xy)

        row['bearing_error_deg'] = math.degrees(abs(wrap(theta - theta_true)))
        row['reason'] = res['reason']
        row['status'] = res['status']
        if res['status'] == 'ok':
            row['outcome'] = 'commit'
        elif res['status'] in ASK_STATUSES:
            row['outcome'] = 'ask'
        else:
            row['outcome'] = 'fail'
        if res['status'] == 'ok' and res['person'] is not None:
            err = math.hypot(res['person'][0] - person[0], res['person'][1] - person[1])
            row['person_error_m'] = err
            row['target_correct'] = err <= CORRECT_TARGET_M
        if res['status'] == 'ok' and res['goal'] is not None:
            gx, gy, gyaw = res['goal'][:3]
            ok, d, h = come_here_success((gx, gy), gyaw, person)
            row['goal_in_zone'] = ok
            row['goal_person_distance_m'] = d
            row['goal_heading_error_deg'] = math.degrees(h)
        rows.append(row)
    return rows


def summarize_rows(rows):
    """Ladder table entries for one group of replay rows."""
    n = len(rows)
    commits = [r for r in rows if r.get('outcome') == 'commit']
    correct = [r for r in commits if r.get('target_correct')]
    wrong = [r for r in commits if r.get('target_correct') is False]
    in_zone = [r for r in commits if r.get('goal_in_zone')]
    asks = [r for r in rows if r.get('outcome') == 'ask']
    return {
        'n': n,
        'commit': len(commits),
        'ask': len(asks),
        'correct_commit': len(correct),
        'wrong_commit': len(wrong),
        'goal_in_zone': len(in_zone),
        'bearing_errors': [r['bearing_error_deg'] for r in rows if 'bearing_error_deg' in r],
        'person_errors': [r['person_error_m'] for r in commits if 'person_error_m' in r],
    }
