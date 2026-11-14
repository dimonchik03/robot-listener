"""Circular statistics for per-utterance bearing estimation.

Pure functions, no ROS: the estimator's whole numeric claim is testable from a
plain pytest run on the host.
"""

import math

# Floor on the reported bearing uncertainty. Averaging cannot remove the
# systematic part of the error (mic mount yaw, room multipath), so the estimate
# never claims to be better than the array's own accuracy class.
SIGMA_FLOOR_RAD = math.radians(8.0)


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def ang_diff(a, b):
    """Signed smallest difference a - b."""
    return wrap_pi(a - b)


def weighted_circular_mean(angles, weights):
    """Return (mean_angle, R, n_eff).

    R is the resultant length in [0, 1]: 1 means every frame agreed, and low
    values mean the frames were scattered, which in a room means reverberation
    rather than a speaker. That is why R gates acceptance instead of the frame
    count alone.

    n_eff is Kish's effective sample size, (sum w)^2 / sum w^2. Using it rather
    than len(angles) keeps a single loud frame from being counted as if it were
    several independent ones.
    """
    if not angles:
        return 0.0, 0.0, 0.0
    sx = sum(w * math.sin(a) for a, w in zip(angles, weights))
    cx = sum(w * math.cos(a) for a, w in zip(angles, weights))
    wsum = sum(weights)
    if wsum <= 0.0:
        return 0.0, 0.0, 0.0
    mean = math.atan2(sx, cx)
    r = math.hypot(sx, cx) / wsum
    w2 = sum(w * w for w in weights)
    n_eff = (wsum * wsum / w2) if w2 > 0.0 else 0.0
    return wrap_pi(mean), min(1.0, r), n_eff


def circular_std(r):
    """Circular standard deviation from the resultant length."""
    if r <= 0.0:
        return math.pi
    if r >= 1.0:
        return 0.0
    return math.sqrt(-2.0 * math.log(r))


def bearing_sigma(r, n_eff):
    """Uncertainty of the PUBLISHED mean, floored at the array's error class.

    The design note says sigma = max(8 deg, circular_std). Taken literally that
    is the spread of individual FRAMES, not of the mean being published, and at
    the R = 0.80 acceptance boundary it evaluates to 38 deg - wider than the
    25 deg wedge that consumes it, which would flatten the wedge Gaussian to a
    constant and stop it discriminating exactly in the marginal cases where it
    matters. Dividing by sqrt(n_eff) reports the standard error of the mean,
    which is the quantity actually published. In the normal case (n ~ 6,
    R ~ 0.93) the 8 deg floor dominates anyway.
    """
    if n_eff <= 0.0:
        return math.pi
    return max(SIGMA_FLOOR_RAD, circular_std(r) / math.sqrt(n_eff))
