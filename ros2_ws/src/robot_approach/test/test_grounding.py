"""Rungs of the comparison ladder: bearing estimators and target estimators.

Pure functions only. The live nodes and the offline replay both call these,
so a property shown here holds for both.
"""
import math
import random
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_approach.angles import ang_diff, wrap_pi
from robot_approach.bearing import (estimate, single_frame_bearing,
                                    utterance_bearing)
from robot_approach.grounding import (BASELINE_STANDOFF_M, BEARING_ONLY_RANGE_M,
                                      ground_bearing, ground_full, ground_naive,
                                      ground_oracle, nearest_return_on_ray)

N_BEAMS = 400
RANGE_MAX = 8.0
LEG_RADIUS = 0.06
LEG_HALF_SEP = 0.09


def frame(azimuth, energy=0.9, vad=True, self_speech=False):
    return SimpleNamespace(azimuth_rad=azimuth, speech_energy=energy,
                           device_vad=vad, self_speech=self_speech)


def noisy_window(true_az, sigma, n, rng, gate=True):
    return [(frame(wrap_pi(rng.gauss(true_az, sigma))), gate) for _ in range(n)]


def ray_circle(ox, oy, a, cx, cy, radius):
    """Distance along a unit ray to a circle, or None."""
    dx, dy = math.cos(a), math.sin(a)
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - radius * radius
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t > 0 else None


def synth_scan(circles, lidar=(0.0, 0.0, 0.0), wall=None):
    """400-beam scan of circles (and an optional surrounding wall range).

    Beams that hit nothing are out of band (range_max + 1), the X3 model's
    encoding of "no return".
    """
    lx, ly, lyaw = lidar
    inc = 2.0 * math.pi / N_BEAMS
    ranges = []
    for i in range(N_BEAMS):
        a = lyaw - math.pi + i * inc
        hits = [d for d in (ray_circle(lx, ly, a, cx, cy, r) for cx, cy, r in circles)
                if d is not None]
        if hits:
            ranges.append(min(hits))
        elif wall is not None:
            ranges.append(wall)
        else:
            ranges.append(RANGE_MAX + 1.0)
    return SimpleNamespace(ranges=ranges, angle_min=-math.pi, angle_increment=inc,
                           range_min=0.12, range_max=RANGE_MAX)


def person_circles(px, py, facing):
    """Two legs 0.18 m apart, perpendicular to the direction the person faces."""
    nx, ny = -math.sin(facing), math.cos(facing)
    return [(px + LEG_HALF_SEP * nx, py + LEG_HALF_SEP * ny, LEG_RADIUS),
            (px - LEG_HALF_SEP * nx, py - LEG_HALF_SEP * ny, LEG_RADIUS)]


# -- bearing estimators --------------------------------------------------------

def test_single_frame_takes_the_last_voiced_frame():
    window = [(frame(0.1), True), (frame(0.2), True), (frame(0.3, vad=False), True),
              (frame(0.9, self_speech=True), True)]
    est = single_frame_bearing(window)
    assert est['ok'] and est['n_frames'] == 1
    assert math.isclose(est['azimuth'], 0.2)


def test_single_frame_ignores_the_gate_but_needs_a_voiced_frame():
    assert single_frame_bearing([(frame(0.4), False)])['ok']
    est = single_frame_bearing([(frame(0.4, energy=0.0, vad=False), True)])
    assert not est['ok'] and est['reason'] == 'no_voiced_frame'


def test_utterance_mode_keeps_its_refusals():
    rng = random.Random(1)
    assert utterance_bearing(noisy_window(0.5, math.radians(5), 12, rng, gate=False))[
        'reason'] == 'gate_never_latched'
    assert utterance_bearing([(frame(0.5), True)] * 2)['reason'] == 'too_few_frames'
    scattered = [(frame(a), True) for a in (-2.5, -1.0, 0.0, 1.2, 2.6, 3.0)]
    assert utterance_bearing(scattered)['reason'] == 'low_concentration'


def test_utterance_mode_accepts_a_concentrated_phrase():
    rng = random.Random(2)
    est = utterance_bearing(noisy_window(1.0, math.radians(8), 15, rng))
    assert est['ok'] and est['quality'] >= 0.8
    assert abs(ang_diff(est['azimuth'], 1.0)) < math.radians(6)


def test_aggregation_beats_a_single_frame_on_average():
    """The point of rung A2.2: same frames, smaller bearing error."""
    rng = random.Random(3)
    single, utter = [], []
    for _ in range(200):
        window = noisy_window(0.3, math.radians(12), 15, rng)
        single.append(abs(ang_diff(single_frame_bearing(window)['azimuth'], 0.3)))
        est = utterance_bearing(window)
        if est['ok']:
            utter.append(abs(ang_diff(est['azimuth'], 0.3)))
    assert len(utter) > 150
    assert sum(utter) / len(utter) < 0.5 * sum(single) / len(single)


def test_unknown_mode_is_refused():
    assert estimate('psychic', [(frame(0.0), True)])['reason'] == 'unknown_mode'


# -- target estimators ---------------------------------------------------------

def test_nearest_return_on_ray_sees_the_first_thing_on_the_ray():
    scan = synth_scan([(2.0, 0.0, 0.1), (3.0, 0.0, 0.1)])
    hit = nearest_return_on_ray(scan, (0.0, 0.0, 0.0), (0.0, 0.0), 0.0)
    assert hit is not None and 1.85 <= hit[0] <= 1.95
    # Nothing within +/-3 deg of a ray pointing elsewhere.
    assert nearest_return_on_ray(scan, (0.0, 0.0, 0.0), (0.0, 0.0), math.pi / 2) is None


def test_dropped_beams_are_never_returns():
    scan = synth_scan([])
    assert nearest_return_on_ray(scan, (0.0, 0.0, 0.0), (0.0, 0.0), 0.0) is None


def test_naive_stops_a_standoff_before_the_hit_and_faces_it():
    scan = synth_scan(person_circles(2.0, 0.0, math.pi))
    res = ground_naive(scan, (0.0, 0.0, 0.0), (0.0, 0.0), 0.0)
    assert res['status'] == 'ok' and res['mode'] == 'naive'
    gx, gy, gyaw = res['goal'][:3]
    hx, _hy = res['person']
    assert math.isclose(math.hypot(gx, gy), hx - BASELINE_STANDOFF_M, abs_tol=0.05)
    assert abs(gyaw) < 1e-9


CHAIR = (1.2 * math.cos(math.radians(14)), 1.2 * math.sin(math.radians(14)), 0.15)
NOISY_BEARING = math.radians(11)   # a single frame pulled 11 deg toward the chair


def test_naive_commits_to_whatever_is_closer_on_the_ray():
    """The baseline's characteristic failure: a noisy bearing that grazes a chair."""
    circles = person_circles(2.5, 0.0, math.pi) + [CHAIR]
    res = ground_naive(synth_scan(circles), (0.0, 0.0, 0.0), (0.0, 0.0), NOISY_BEARING)
    assert res['status'] == 'ok'
    assert math.hypot(res['person'][0] - CHAIR[0], res['person'][1] - CHAIR[1]) < 0.3


def test_naive_falls_back_to_bearing_only_when_the_ray_is_empty():
    res = ground_naive(synth_scan([]), (0.0, 0.0, 0.0), (0.0, 0.0), 0.0)
    assert res['status'] == 'ok' and res['reason'] == 'no_return_fallback'
    assert math.isclose(res['goal'][0], BEARING_ONLY_RANGE_M - BASELINE_STANDOFF_M)


def test_bearing_only_assumes_a_typical_range():
    res = ground_bearing((1.0, 1.0), math.pi / 2)
    assert math.isclose(res['person'][1], 1.0 + BEARING_ONLY_RANGE_M)
    assert math.isclose(res['goal'][1], 1.0 + BEARING_ONLY_RANGE_M - BASELINE_STANDOFF_M)


def test_full_method_lands_on_the_body_centre():
    true = (2.0, 0.6)
    bearing = math.atan2(true[1], true[0])
    scan = synth_scan(person_circles(true[0], true[1], bearing + math.pi))
    res = ground_full([scan] * 3, (0.0, 0.0, 0.0), (0.0, 0.0), bearing + math.radians(5),
                      math.radians(10), None, None, (0.0, 0.0))
    assert res['status'] == 'ok', res['reason']
    assert math.hypot(res['person'][0] - true[0], res['person'][1] - true[1]) < 0.15
    gx, gy = res['goal'][:2]
    assert 0.4 <= math.hypot(gx - true[0], gy - true[1]) <= 0.75


def full_on_clutter(theta):
    scan = synth_scan(person_circles(2.5, 0.0, math.pi) + [CHAIR])
    return ground_full([scan] * 3, (0.0, 0.0, 0.0), (0.0, 0.0), theta,
                       math.radians(10), None, None, (0.0, 0.0))


def test_full_method_asks_where_the_naive_ray_parks_at_the_chair():
    assert full_on_clutter(0.0)['person'][0] > 2.0
    # The bearing that sends the naive baseline to the chair makes the full
    # method ask again: chair and legs score within the 1.5 ratio, < 25 deg apart.
    assert full_on_clutter(NOISY_BEARING)['status'] == 'ambiguous'


def test_known_limit_bearing_error_onto_clutter():
    """Recorded limitation, not a goal: a bearing that is wrong by exactly the
    chair's 14 deg offset lets the chair win by margin (0.61 vs 0.37). Kept as a
    test so any later change to the scoring shows up here and in the thesis."""
    res = full_on_clutter(math.radians(14))
    assert res['status'] == 'ok' and res['person'][0] < 1.5


def test_full_method_reports_no_cluster_on_an_empty_scene():
    res = ground_full([synth_scan([])] * 3, (0.0, 0.0, 0.0), (0.0, 0.0), 0.0,
                      math.radians(10), None, None, (0.0, 0.0))
    assert res['status'] == 'no_cluster' and res['goal'] is None


def test_oracle_uses_the_same_reachable_ring_as_the_full_method():
    res = ground_oracle((2.0, 0.0), (0.0, 0.0), (0.0, 0.0), None)
    assert res['status'] == 'ok'
    gx, gy, gyaw = res['goal'][:3]
    # pick_goal prefers the free ring pose nearest the robot: on open floor
    # that is the widest standoff, straight between robot and person.
    assert 0.5 - 1e-6 <= math.hypot(gx - 2.0, gy) <= 0.7 + 1e-6
    assert gx < 2.0 and abs(gy) < 1e-6 and abs(gyaw) < 1e-6
