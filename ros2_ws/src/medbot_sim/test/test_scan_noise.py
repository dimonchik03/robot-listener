"""X3 sensor model.

The critical property under test is the dropped-beam encoding. A dropped beam
must be OUT OF BAND (> range_max), never inf: both slam_toolbox and the Nav2
obstacle layer discard out-of-band readings, so such a beam neither marks nor
clears. An inf can instead be read as a max-range return and raytraced, which
would clear cells along the beam and slowly erode the walls the robot
localizes against.
"""

import math
import random

from medbot_sim.scan_noise import (BASELINE_DROPOUT_P, DROPOUT_MAX_P,
                                   dark_dropout_probability, degrade,
                                   is_foreground)

RANGE_MIN, RANGE_MAX = 0.12, 8.0


def _wall(n=400, r=3.0):
    return [r] * n


def _wall_with_legs(n=400, wall_r=4.0, leg_r=2.0, at=100, width=3):
    ranges = [wall_r] * n
    for i in range(at, at + width):
        ranges[i] = leg_r
    return ranges


def test_no_beam_is_ever_encoded_as_inf():
    rng = random.Random(1)
    out = degrade(_wall_with_legs(), RANGE_MIN, RANGE_MAX, rng)
    assert all(math.isfinite(r) for r in out)


def test_dropped_beams_are_out_of_band():
    rng = random.Random(2)
    out = degrade(_wall_with_legs(), RANGE_MIN, RANGE_MAX, rng)
    for r in out:
        assert RANGE_MIN <= r < RANGE_MAX or r > RANGE_MAX


def test_noise_scales_with_range():
    rng = random.Random(3)
    near = [r for r in degrade([1.0] * 4000, RANGE_MIN, RANGE_MAX, rng) if r < RANGE_MAX]
    rng = random.Random(3)
    far = [r for r in degrade([6.0] * 4000, RANGE_MIN, RANGE_MAX, rng) if r < RANGE_MAX]

    def spread(vals, mean):
        return math.sqrt(sum((v - mean) ** 2 for v in vals) / len(vals))

    assert spread(far, 6.0) > 3.0 * spread(near, 1.0)


def test_walls_are_not_eroded_by_the_dark_target_curve():
    # A flat wall at 6 m must survive: applying the dark-clothing dropout to
    # every far beam would destroy SLAM, which is not what a real X3 does to a
    # white wall.
    rng = random.Random(4)
    out = degrade(_wall(r=6.0), RANGE_MIN, RANGE_MAX, rng)
    kept = sum(1 for r in out if r < RANGE_MAX)
    assert kept > 0.9 * len(out)


def test_legs_are_detected_as_foreground_but_walls_are_not():
    ranges = _wall_with_legs()
    assert is_foreground(ranges, 101, RANGE_MAX)
    assert not is_foreground(ranges, 300, RANGE_MAX)


def test_dropout_probability_rises_with_range():
    assert dark_dropout_probability(1.0) == BASELINE_DROPOUT_P
    assert dark_dropout_probability(3.0) > dark_dropout_probability(2.5)
    assert dark_dropout_probability(9.0) == DROPOUT_MAX_P


def test_same_seed_reproduces_the_same_scan():
    ranges = _wall_with_legs()
    a = degrade(ranges, RANGE_MIN, RANGE_MAX, random.Random(42))
    b = degrade(ranges, RANGE_MIN, RANGE_MAX, random.Random(42))
    assert a == b
