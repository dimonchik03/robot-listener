"""Scenario plan for "come here" trials and the variants being compared.

A scenario is a person placement RELATIVE to the robot's home pose (distance,
bearing), chosen once per run from the live map and written to disk before
the first trial - the plan is fixed before any result is seen. Every variant
then runs the same scenario with the same noise seed (paired design).
"""

import math
import random

from robot_eval.planning import OCCUPIED

# What each compared system sets on the live nodes
# (docs/baseline-comparison-plan.md, sections 2 and 3, A2).
VARIANTS = {
    'B0': {'bearing_mode': 'single_frame', 'grounding_mode': 'naive'},
    'A20': {'bearing_mode': 'single_frame', 'grounding_mode': 'bearing'},
    'A22': {'bearing_mode': 'utterance', 'grounding_mode': 'naive'},
    'S': {'bearing_mode': 'utterance', 'grounding_mode': 'full'},
    # The upper bound must not inherit refusals from the bearing estimator: the
    # oracle target ignores the bearing, so the never-refusing single-frame mode
    # only serves to open the request.
    'ORACLE': {'bearing_mode': 'single_frame', 'grounding_mode': 'oracle'},
}
DEFAULT_MODES = VARIANTS['S']

PERSON_CLEARANCE_M = 0.45     # no mapped structure this close to the body centre
SIGHT_END_MARGIN_M = 0.20     # the last stretch of the sight line is the person
MIN_DISTANCE_M = 0.8


def relative_pose(robot_pose, distance, bearing):
    """Person pose at (distance, bearing) from a robot pose, facing the robot."""
    x, y, yaw = robot_pose
    a = yaw + bearing
    px, py = x + distance * math.cos(a), y + distance * math.sin(a)
    return px, py, math.atan2(y - py, x - px)


def _occupied(grid, x, y):
    v = grid.value_at(x, y)
    return v is not None and v >= OCCUPIED


def placement_check(grid, sensor_xy, person_xy, clearance=PERSON_CLEARANCE_M):
    """(ok, reason) for a person standing at person_xy, seen from sensor_xy.

    The map is the SLAM map in the same frame. A valid placement stands on
    known free floor, keeps `clearance` to mapped structure, and has a clear
    line of sight from the microphone (occlusion is a separate factor, not an
    accident of the scenario generator).
    """
    px, py = person_xy
    v = grid.value_at(px, py)
    if v is None:
        return False, 'off_map'
    if v < 0:
        return False, 'unknown_floor'
    if v >= 25:
        return False, 'not_free'
    if math.hypot(px - sensor_xy[0], py - sensor_xy[1]) < MIN_DISTANCE_M:
        return False, 'too_close'
    steps = int(math.ceil(clearance / grid.resolution))
    for dc in range(-steps, steps + 1):
        for dr in range(-steps, steps + 1):
            x = px + dc * grid.resolution
            y = py + dr * grid.resolution
            if math.hypot(x - px, y - py) <= clearance and _occupied(grid, x, y):
                return False, 'near_structure'
    sx, sy = sensor_xy
    length = math.hypot(px - sx, py - sy)
    n = max(1, int(math.ceil(length / (grid.resolution * 0.5))))
    for i in range(n + 1):
        t = i / n
        if t * length > length - SIGHT_END_MARGIN_M:
            break
        if _occupied(grid, sx + (px - sx) * t, sy + (py - sy) * t):
            return False, 'occluded'
    return True, 'ok'


def generate(grid, home_pose, sensor_xy, distances, bearings_deg, per_distance, seed):
    """Fixed scenario list: up to `per_distance` valid bearings per distance.

    Returns (scenarios, rejected) where rejected lists every candidate that
    failed placement_check and why - reported, so a thin distance level is
    visible rather than silently under-sampled.
    """
    rng = random.Random(seed)
    scenarios, rejected = [], []
    for distance in distances:
        valid = []
        for bearing in bearings_deg:
            px, py, _ = relative_pose(home_pose, distance, math.radians(bearing))
            ok, reason = placement_check(grid, sensor_xy, (px, py))
            if ok:
                valid.append(bearing)
            else:
                rejected.append({'distance': distance, 'bearing_deg': bearing, 'reason': reason})
        rng.shuffle(valid)
        for bearing in sorted(valid[:per_distance]):
            scenarios.append({
                'id': 'd%.1f_b%+04d' % (distance, int(round(bearing))),
                'distance': float(distance),
                'bearing_deg': float(bearing),
            })
    return scenarios, rejected


def trial_seed(base_seed, scenario_id, repeat):
    """Same seed for every variant of one scenario repeat (paired noise)."""
    h = 2166136261
    for ch in '%s#%d' % (scenario_id, repeat):
        h = ((h ^ ord(ch)) * 16777619) & 0xFFFFFFFF
    return (base_seed * 7919 + h) & 0x7FFFFFFF


def trial_order(scenarios, variants, repeats, seed):
    """Interleaved, counterbalanced order of (scenario, repeat, variant).

    Variants of one scenario repeat run back to back, in an order rotated per
    block, so drift over a long session (map, load) cannot line up with one
    variant. The block order itself is shuffled with a fixed seed.
    """
    rng = random.Random(seed)
    blocks = [(s, r) for s in scenarios for r in range(repeats)]
    rng.shuffle(blocks)
    order = []
    for i, (scenario, repeat) in enumerate(blocks):
        k = i % len(variants)
        rotated = list(variants[k:]) + list(variants[:k])
        for variant in rotated:
            order.append((scenario, repeat, variant))
    return order
