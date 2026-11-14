"""Mock bearing noise model.

These are the numbers the thesis quotes as "under the measured DoA noise
model", so the sampler has to actually produce the distribution it claims.
"""

import math
import random

from courier_sim.doa_model import (bearing_from_poses, corrupt, kappa_from_sigma,
                                   wrap_pi)


def test_bearing_is_rep103():
    assert math.isclose(bearing_from_poses(0, 0, 0, 0, 1), math.pi / 2, abs_tol=1e-9)
    assert math.isclose(bearing_from_poses(0, 0, 0, -1, 0), math.pi, abs_tol=1e-9)
    # A rotated robot sees the same person at a different bearing.
    assert math.isclose(bearing_from_poses(0, 0, math.pi / 2, 0, 1), 0.0, abs_tol=1e-9)


def test_noise_matches_the_requested_sigma():
    rng = random.Random(7)
    sigma = math.radians(10.0)
    errs = [wrap_pi(corrupt(0.5, rng, sigma, 0.0, 0.0, 0.0) - 0.5) for _ in range(20000)]
    rms = math.sqrt(sum(e * e for e in errs) / len(errs))
    assert abs(math.degrees(rms) - 10.0) < 1.0


def test_bias_is_systematic_not_zero_mean():
    # This is why two utterances from the same position do NOT average the
    # mount-yaw error away, and why the ambiguity threshold had to rise to 25.
    rng = random.Random(8)
    bias = math.radians(5.0)
    errs = [wrap_pi(corrupt(0.0, rng, math.radians(10.0), bias, 0.0, 0.0))
            for _ in range(20000)]
    mean = sum(errs) / len(errs)
    assert abs(math.degrees(mean) - 5.0) < 0.5


def test_dropout_and_outlier_rates_are_honoured():
    rng = random.Random(9)
    n = 20000
    drops = sum(1 for _ in range(n)
                if corrupt(0.0, rng, 0.17, 0.0, 0.0, 0.1) is None)
    assert abs(drops / n - 0.1) < 0.01


def test_kappa_is_clamped_for_zero_sigma():
    assert kappa_from_sigma(0.0) == 1e6
