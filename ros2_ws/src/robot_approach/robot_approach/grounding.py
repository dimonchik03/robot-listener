"""Target estimators for "come here", shared by the live node and the offline replay.

One function per rung of the comparison ladder
(docs/baseline-comparison-plan.md, A2). Each rung changes one mechanism, so the
evaluation can attribute an improvement to it:

  bearing  - A2.0: assume the speaker at a typical range along the bearing;
             no lidar at all.
  naive    - A2.1 / A2.2: the nearest lidar return on the ray in ONE scan,
             goal a standoff before it. What a "turn to the voice and drive
             until close" robot does.
  full     - A2.3 = the thesis method: leg clusters per scan, retrospective
             association over 3-5 scans, leg pairing, map veto, wedge scoring,
             ambiguity detection and a reachable standoff ring.
  oracle   - the ground-truth person with the same goal selection as `full`:
             the upper bound that separates perception from navigation.

The baselines deliberately commit and never ask for a repeat; only `full`
reports AMBIGUOUS / NO_CLUSTER / RAY_BLOCKED and lets the manager clarify.

Every function returns the same dict, so the node publishes and the replay
scores all rungs through one code path:
  mode, status ('ok' | 'no_cluster' | 'ambiguous' | 'ray_blocked' |
  'goal_blocked'), reason, person (x, y) or None, goal (x, y, yaw, standoff,
  approach_offset) or None, scored candidates, chosen index, n_scans.
"""

import math

from robot_approach.angles import wrap_pi
from robot_approach.clustering import associate, cluster_scan, pair_legs
from robot_approach.goals import (RAY_BLOCKED_DIST_M, disc_occupied, pick_goal,
                                  raycast_free_distance)
from robot_approach.wedge import (collapse_same_person, decide, person_position,
                                  score_candidates)

GROUNDING_MODES = ('full', 'naive', 'bearing', 'oracle')

MAP_VETO_RADIUS_M = 0.15

# Baseline constants. The standoff equals the full method's nominal standoff,
# so the rungs differ in how they find the person, not in where they stop.
BASELINE_STANDOFF_M = 0.5
# +/-3 deg is about +/-3 beams of the X3 model (0.9 deg/beam): the ray itself
# plus the neighbours that a single leg would occupy.
NAIVE_RAY_HALF_WIDTH_RAD = math.radians(3.0)
NAIVE_MIN_RANGE_M = 0.30
NAIVE_MAX_RANGE_M = 5.0
# Bearing-only assumption: a speaker addressing a robot usually stands 1.5-3 m
# away; 2 m puts the goal 1.5 m out, mid-band.
BEARING_ONLY_RANGE_M = 2.0


def result(mode, status, reason, person=None, goal=None, scored=(), chosen=-1, n_scans=0):
    return {'mode': mode, 'status': status, 'reason': reason, 'person': person,
            'goal': goal, 'scored': list(scored), 'chosen': chosen, 'n_scans': n_scans}


def point_on_ray(origin, theta, distance):
    return (origin[0] + distance * math.cos(theta), origin[1] + distance * math.sin(theta))


def ray_goal(origin, theta, distance):
    """A goal on the ray itself, facing along it - i.e. facing the speaker."""
    gx, gy = point_on_ray(origin, theta, max(0.0, distance))
    return (gx, gy, wrap_pi(theta), BASELINE_STANDOFF_M, 0.0)


def scan_points(scan, lidar_pose):
    """Valid scan endpoints in the map frame, as (x, y) tuples."""
    lx, ly, lyaw = lidar_pose
    out = []
    for i, r in enumerate(scan.ranges):
        if not (math.isfinite(r) and scan.range_min <= r <= scan.range_max):
            continue
        a = lyaw + scan.angle_min + i * scan.angle_increment
        out.append((lx + r * math.cos(a), ly + r * math.sin(a)))
    return out


def nearest_return_on_ray(scan, lidar_pose, origin, theta,
                          half_width=NAIVE_RAY_HALF_WIDTH_RAD,
                          min_range=NAIVE_MIN_RANGE_M, max_range=NAIVE_MAX_RANGE_M):
    """(distance from origin, (x, y)) of the closest return on the ray, or None.

    Angles and distances are measured from the microphone origin, i.e. from
    where the bearing was measured, not from the lidar.
    """
    ox, oy = origin
    best = None
    for x, y in scan_points(scan, lidar_pose):
        dx, dy = x - ox, y - oy
        d = math.hypot(dx, dy)
        if d < min_range or d > max_range:
            continue
        if abs(wrap_pi(math.atan2(dy, dx) - theta)) > half_width:
            continue
        if best is None or d < best[0]:
            best = (d, (x, y))
    return best


def ground_bearing(origin, theta):
    """A2.0: bearing only, an assumed range, no lidar."""
    person = point_on_ray(origin, theta, BEARING_ONLY_RANGE_M)
    goal = ray_goal(origin, theta, BEARING_ONLY_RANGE_M - BASELINE_STANDOFF_M)
    return result('bearing', 'ok', 'assumed_range', person, goal)


def ground_naive(scan, lidar_pose, origin, theta):
    """A2.1 / A2.2: first thing on the ray in one scan; bearing-only fallback."""
    hit = nearest_return_on_ray(scan, lidar_pose, origin, theta)
    if hit is None:
        fallback = ground_bearing(origin, theta)
        fallback.update(mode='naive', reason='no_return_fallback', n_scans=1)
        return fallback
    distance, person = hit
    goal = ray_goal(origin, theta, distance - BASELINE_STANDOFF_M)
    return result('naive', 'ok', 'ray_hit d=%.2f' % distance, person, goal, n_scans=1)


def ground_full(scans, lidar_pose, origin, theta, sigma, map_grid, costmap, robot_xy):
    """A2.3: the thesis method (formerly inline in acoustic_grounder)."""
    lx, ly, lyaw = lidar_pose
    cos_l, sin_l = math.cos(lyaw), math.sin(lyaw)
    ox, oy = origin

    per_scan = []
    for scan in scans:
        clusters = cluster_scan(list(scan.ranges), scan.angle_min,
                                scan.angle_increment, scan.range_min, scan.range_max)
        # The stationary gate held, so one transform serves all the scans -
        # cheaper, and it removes five independent TF failure modes.
        for c in clusters:
            cx, cy = c['centroid']
            c['centroid'] = (lx + cos_l * cx - sin_l * cy,
                             ly + sin_l * cx + cos_l * cy)
        per_scan.append(clusters)

    tracks = associate(per_scan)
    for t in tracks:
        dx, dy = t['centroid'][0] - ox, t['centroid'][1] - oy
        t['range'] = math.hypot(dx, dy)
        t['bearing'] = math.atan2(dy, dx)
    candidates = pair_legs(tracks)
    for c in candidates:
        dx, dy = c['centroid'][0] - ox, c['centroid'][1] - oy
        c['range'] = math.hypot(dx, dy)
        c['bearing'] = math.atan2(dy, dx)

    overlaps = [disc_occupied(map_grid, c['centroid'][0], c['centroid'][1],
                              MAP_VETO_RADIUS_M) for c in candidates]
    scored = score_candidates(candidates, theta, sigma, len(scans), overlaps)
    # Collapse the legs of one person into one candidate before deciding, so
    # AMBIGUOUS keeps meaning "two people" and the estimate lands on the body
    # centre rather than on one shin.
    scored = collapse_same_person(scored)
    index, reason = decide(scored)

    if index < 0:
        if reason == 'ambiguous':
            status = 'ambiguous'
        else:
            blocked = raycast_free_distance(map_grid, ox, oy, theta)
            status = 'ray_blocked' if blocked < RAY_BLOCKED_DIST_M else 'no_cluster'
        return result('full', status, reason, scored=scored, n_scans=len(scans))

    person = person_position(scored[index], origin)
    goal = pick_goal(person, origin, robot_xy, costmap)
    if goal is None:
        return result('full', 'goal_blocked', 'ring_blocked', person, None,
                      scored, index, len(scans))
    return result('full', 'ok', reason, person, goal, scored, index, len(scans))


def ground_oracle(person, origin, robot_xy, costmap):
    """Upper bound: true person, the same reachable-ring goal as `full`."""
    goal = pick_goal(person, origin, robot_xy, costmap)
    if goal is None:
        return result('oracle', 'goal_blocked', 'ring_blocked', person)
    return result('oracle', 'ok', 'ground_truth', person, goal)
