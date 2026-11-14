"""Noise model for the simulated microphone-array bearing.

Stands in for the XVF3800 front end. The distribution is deliberately explicit
and seedable: once the real array exists, sigma/bias/outlier rates get re-fitted
to turntable measurements and every sim result is restated as "under the
measured DoA noise model" rather than "under an invented one".

Defaults come from docs/design-details-raw.md:
  von Mises noise sigma configurable 5-20 deg (default 10),
  fixed mount-yaw bias +/-5 deg,
  outlier frames p = 0.05 drawn uniformly (reverberation),
  frame dropout p = 0.1.
"""

import math

DEFAULT_SIGMA_DEG = 10.0
DEFAULT_BIAS_DEG = 5.0
DEFAULT_OUTLIER_P = 0.05
DEFAULT_DROPOUT_P = 0.1


def wrap_pi(a):
    """Wrap an angle into (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def kappa_from_sigma(sigma_rad):
    """von Mises concentration matching a small-angle Gaussian sigma.

    For small sigma the von Mises distribution tends to a Gaussian with
    variance 1/kappa, so kappa = 1/sigma^2. Clamped because sigma -> 0 would
    overflow the sampler.
    """
    if sigma_rad <= 1e-6:
        return 1e6
    return min(1e6, 1.0 / (sigma_rad * sigma_rad))


def sample_vonmises(rng, mu, kappa):
    """One von Mises draw; random.vonmisesvariate returns [0, 2pi)."""
    return wrap_pi(rng.vonmisesvariate(mu, kappa))


def corrupt(true_azimuth, rng, sigma_rad, bias_rad, outlier_p, dropout_p):
    """Return a measured azimuth, or None when the frame is dropped.

    Bias is systematic (mount-yaw miscalibration), which is exactly why two
    consecutive utterances from the same speaker do NOT average it away - the
    reason the ambiguity threshold had to be raised to 20-25 deg.
    """
    if rng.random() < dropout_p:
        return None
    if rng.random() < outlier_p:
        return wrap_pi(rng.uniform(-math.pi, math.pi))
    return wrap_pi(sample_vonmises(rng, true_azimuth + bias_rad,
                                   kappa_from_sigma(sigma_rad)))


def bearing_from_poses(rx, ry, ryaw, px, py):
    """True bearing of a person at (px, py) as seen from a robot at (rx, ry, ryaw).

    Returned in the robot's own frame, REP-103 convention (CCW positive,
    0 = +x). The mic_array_frame -> base_link yaw offset is applied by the
    caller through TF, not here, so the real mount bias stays in one place.
    """
    return wrap_pi(math.atan2(py - ry, px - rx) - ryaw)
