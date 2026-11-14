"""Metric definitions and paired statistics used in the comparison tables."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_eval.metrics import (bootstrap_ci, come_here_success, mcnemar_exact,
                                median, path_length, percentile, spl_term,
                                wilcoxon_signed_rank, wilson)


def test_success_zone_needs_distance_and_heading():
    ok, d, h = come_here_success((0.0, 0.0), 0.0, (0.6, 0.0))
    assert ok and math.isclose(d, 0.6) and h < 1e-9
    assert not come_here_success((0.0, 0.0), 0.0, (0.2, 0.0))[0]       # too close
    assert not come_here_success((0.0, 0.0), 0.0, (1.2, 0.0))[0]       # too far
    assert not come_here_success((0.0, 0.0), math.pi / 2, (0.6, 0.0))[0]  # not facing


def test_path_length_ignores_standstill_jitter():
    jitter = [(0.0, 0.0), (0.001, 0.0), (0.0, 0.001), (0.0005, 0.0005)]
    assert path_length(jitter) == 0.0
    line = [(0.1 * i, 0.0) for i in range(11)]
    assert math.isclose(path_length(line), 1.0)


def test_spl_term_definition():
    assert spl_term(False, 2.0, 2.0) == 0.0
    assert spl_term(True, 2.0, 2.0) == 1.0
    assert math.isclose(spl_term(True, 2.0, 4.0), 0.5)
    # A path shorter than the reference (measurement noise) cannot exceed 1.
    assert spl_term(True, 2.0, 1.9) == 1.0
    assert spl_term(True, None, 1.0) is None and spl_term(True, 0.0, 1.0) is None


def test_wilson_interval_known_values():
    p, lo, hi = wilson(9, 10)
    assert math.isclose(p, 0.9)
    assert math.isclose(lo, 0.5958, abs_tol=1e-3) and math.isclose(hi, 0.9821, abs_tol=1e-3)
    p, lo, hi = wilson(0, 20)
    assert p == 0.0 and lo == 0.0 and hi < 0.17


def test_mcnemar_exact_known_values():
    assert math.isclose(mcnemar_exact(0, 6), 2 / 64)
    assert mcnemar_exact(3, 3) == 1.0
    assert mcnemar_exact(0, 0) == 1.0
    assert math.isclose(mcnemar_exact(1, 9), 2 * (1 + 10) / 1024)


def test_wilcoxon_exact_and_symmetry():
    n, w, p = wilcoxon_signed_rank([1, 2, 3, 4, 5, 6])
    assert n == 6 and w == 21 and math.isclose(p, 2 / 64)
    assert math.isclose(wilcoxon_signed_rank([-1, -2, -3, -4, -5, -6])[2], 2 / 64)
    # Zeros carry no information and are dropped.
    assert wilcoxon_signed_rank([0, 0, 1])[0] == 1
    # A balanced sample is not significant.
    assert wilcoxon_signed_rank([1, -1, 2, -2, 3, -3])[2] > 0.5


def test_wilcoxon_normal_approximation_with_ties():
    diffs = [0.1] * 20 + [-0.1] * 2
    n, _w, p = wilcoxon_signed_rank(diffs)
    assert n == 22 and p < 0.001


def test_percentiles_and_bootstrap_are_reproducible():
    xs = list(range(1, 101))
    assert median(xs) == 50.5
    assert math.isclose(percentile(xs, 95), 95.05)
    assert bootstrap_ci(xs) == bootstrap_ci(xs)
    m, lo, hi = bootstrap_ci(xs)
    assert lo < m < hi
