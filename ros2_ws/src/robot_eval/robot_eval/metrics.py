"""Episode metrics and paired statistics for the baseline comparison.

Definitions follow docs/baseline-comparison-plan.md (sections 4, 5 and 8).
Pure standard library on purpose: the same code scores a run inside the
container (no numpy/scipy there) and on the host.
"""

import math
import random

# "Come here" success zone: robot stops near the TRUE body centre, facing it.
COME_HERE_MIN_M = 0.30
COME_HERE_MAX_M = 0.90
COME_HERE_MAX_HEADING_RAD = math.radians(30.0)
# Robot centre closer than this to the person centre means the 0.40 x 0.24 m
# footprint touched a leg: counted as a collision, whatever the task outcome.
COLLISION_DISTANCE_M = 0.25


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def heading_error(robot_xy, robot_yaw, target_xy):
    want = math.atan2(target_xy[1] - robot_xy[1], target_xy[0] - robot_xy[0])
    return abs(wrap(want - robot_yaw))


def come_here_success(robot_xy, robot_yaw, person_xy,
                      d_min=COME_HERE_MIN_M, d_max=COME_HERE_MAX_M,
                      max_heading=COME_HERE_MAX_HEADING_RAD):
    """(ok, distance, heading_error). All in one frame (ground truth)."""
    d = math.hypot(person_xy[0] - robot_xy[0], person_xy[1] - robot_xy[1])
    h = heading_error(robot_xy, robot_yaw, person_xy)
    return (d_min <= d <= d_max and h <= max_heading), d, h


def path_length(points, deadband=0.005):
    """Travelled length of a polyline, ignoring sub-deadband jitter.

    Ground-truth poses at 15 Hz jitter by a fraction of a millimetre while the
    robot stands still; summing raw segments would bill that as motion.
    """
    total = 0.0
    anchor = None
    for x, y in points:
        if anchor is None:
            anchor = (x, y)
            continue
        step = math.hypot(x - anchor[0], y - anchor[1])
        if step >= deadband:
            total += step
            anchor = (x, y)
    return total


def min_distance(points, target_xy):
    if not points:
        return float('nan')
    return min(math.hypot(x - target_xy[0], y - target_xy[1]) for x, y in points)


def spl_term(success, reference_length, travelled):
    """One episode's contribution to SPL (Anderson et al., 2018).

    S * l / max(p, l): failures count 0; a success along the shortest feasible
    path counts 1; detours scale it down. None when no reference path exists -
    such episodes are reported separately, never silently dropped.
    """
    if reference_length is None or not math.isfinite(reference_length) or reference_length <= 0:
        return None
    if not success:
        return 0.0
    return reference_length / max(travelled, reference_length)


# -- descriptive statistics ----------------------------------------------------

def mean(xs):
    xs = [x for x in xs if x is not None]
    return sum(xs) / len(xs) if xs else float('nan')


def percentile(xs, q):
    """Linear-interpolated percentile, q in [0, 100]."""
    xs = sorted(x for x in xs if x is not None and math.isfinite(x))
    if not xs:
        return float('nan')
    if len(xs) == 1:
        return xs[0]
    pos = (len(xs) - 1) * q / 100.0
    lo = int(math.floor(pos))
    hi = min(lo + 1, len(xs) - 1)
    return xs[lo] + (xs[hi] - xs[lo]) * (pos - lo)


def median(xs):
    return percentile(xs, 50.0)


def wilson(k, n, z=1.959964):
    """Proportion with its Wilson score interval: (p, low, high)."""
    if n <= 0:
        return float('nan'), float('nan'), float('nan')
    p = k / n
    denom = 1.0 + z * z / n
    centre = (p + z * z / (2.0 * n)) / denom
    half = z * math.sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / denom
    return p, max(0.0, centre - half), min(1.0, centre + half)


def bootstrap_ci(values, stat=median, iterations=4000, alpha=0.05, seed=20261114):
    """Percentile bootstrap interval of `stat`; fixed seed for reproducible tables."""
    values = [v for v in values if v is not None and math.isfinite(v)]
    if not values:
        return float('nan'), float('nan'), float('nan')
    rng = random.Random(seed)
    n = len(values)
    draws = sorted(stat([values[rng.randrange(n)] for _ in range(n)])
                   for _ in range(iterations))
    lo = draws[int(alpha / 2.0 * (iterations - 1))]
    hi = draws[int((1.0 - alpha / 2.0) * (iterations - 1))]
    return stat(values), lo, hi


# -- paired tests --------------------------------------------------------------

def mcnemar_exact(only_a, only_b):
    """Two-sided exact McNemar p for paired binary outcomes.

    only_a: pairs where only variant A succeeded; only_b: only variant B.
    Concordant pairs carry no information about the difference.
    """
    n = only_a + only_b
    if n == 0:
        return 1.0
    k = min(only_a, only_b)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / (2.0 ** n)
    return min(1.0, 2.0 * tail)


def _ranks(abs_values):
    """Average ranks (1-based) with ties sharing the mean rank."""
    order = sorted(range(len(abs_values)), key=lambda i: abs_values[i])
    ranks = [0.0] * len(abs_values)
    i = 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and abs_values[order[j + 1]] == abs_values[order[i]]:
            j += 1
        rank = (i + j) / 2.0 + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = rank
        i = j + 1
    return ranks


def wilcoxon_signed_rank(differences, zero_tolerance=1e-12):
    """Two-sided Wilcoxon signed-rank test on paired differences.

    Returns (n_nonzero, w_plus, p). Zero differences are dropped (Wilcoxon's
    convention). Exact null distribution when there are no ties and n <= 30,
    otherwise the normal approximation with tie and continuity correction.
    """
    d = [x for x in differences if x is not None and math.isfinite(x)
         and abs(x) > zero_tolerance]
    n = len(d)
    if n == 0:
        return 0, 0.0, 1.0
    ranks = _ranks([abs(x) for x in d])
    w_plus = sum(r for r, x in zip(ranks, d) if x > 0)
    total = n * (n + 1) / 2.0
    ties = len(set(ranks)) != n

    if not ties and n <= 30:
        # counts[s] = number of sign assignments with W+ == s.
        counts = [1] + [0] * int(total)
        for r in range(1, n + 1):
            for s in range(int(total), r - 1, -1):
                counts[s] += counts[s - r]
        w = int(round(w_plus))
        lower = sum(counts[:min(w, int(total - w)) + 1])
        return n, w_plus, min(1.0, 2.0 * lower / 2.0 ** n)

    mu = total / 2.0
    tie_term = 0.0
    seen = {}
    for r in ranks:
        seen[r] = seen.get(r, 0) + 1
    for t in seen.values():
        tie_term += t ** 3 - t
    var = n * (n + 1) * (2 * n + 1) / 24.0 - tie_term / 48.0
    if var <= 0:
        return n, w_plus, 1.0
    z = (abs(w_plus - mu) - 0.5) / math.sqrt(var)
    p = math.erfc(max(0.0, z) / math.sqrt(2.0))
    return n, w_plus, min(1.0, p)
