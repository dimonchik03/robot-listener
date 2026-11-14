"""Stereo-camera depth degradation applied on top of Gazebo's ideal depth image.

Gazebo renders exact depth, but an active-stereo camera of the RealSense D435
class does not measure it exactly. Its depth RMS error grows with the square of
the distance (Intel, "Tuning depth cameras for best performance", RMS error =
z^2 * subpixel / (focal_px * baseline)): with subpixel 0.08, focal ~380 px and a
50 mm baseline that is ~0.0042 * z^2 m, i.e. 1.7 cm at 2 m and 6.7 cm at 4 m.
It also loses pixels (texture-less or dark surfaces, edges) and has a working
range of roughly 0.2-6 m (the sensor's <depth_camera><clip>).

Comparing RGB-D against RGB + lidar on PERFECT depth would credit the depth
camera with accuracy it does not have, so the experiments use this model.

Published like the RealSense driver does it: 16UC1 in millimetres, 0 = no
measurement (REP 118). Half the size of 32FC1, which matters here: a 480 x 270
float image (518 KB) exceeded the DDS shared-memory segment and fell back to
fragmented UDP, losing every other frame on the way to three subscribers.
"""

import numpy as np

SIGMA_COEFF = 0.0042     # m per m^2: sigma(z) = SIGMA_COEFF * z^2
SIGMA_FLOOR_M = 0.002    # quantisation floor near the camera
DROPOUT_P = 0.03         # random missing pixels on valid surfaces
MIN_RANGE_M = 0.20
MAX_RANGE_M = 6.0


def degrade(depth, rng, sigma_coeff=SIGMA_COEFF, dropout=DROPOUT_P,
            min_range=MIN_RANGE_M, max_range=MAX_RANGE_M):
    """Return a noisy copy of a float32 depth image in metres."""
    z = np.asarray(depth, dtype=np.float32)
    out = z.copy()
    valid = np.isfinite(z) & (z >= min_range) & (z <= max_range)
    sigma = SIGMA_FLOOR_M + sigma_coeff * np.square(z, where=valid, out=np.zeros_like(z))
    noise = rng.standard_normal(z.shape).astype(np.float32) * sigma.astype(np.float32)
    out[valid] += noise[valid]
    drop = rng.random(z.shape) < dropout
    out[~valid | drop] = np.nan
    return out


def to_millimetres(depth_m):
    """float metres (NaN = invalid) -> uint16 millimetres (0 = invalid)."""
    z = np.asarray(depth_m, dtype=np.float32)
    out = np.zeros(z.shape, dtype=np.uint16)
    ok = np.isfinite(z) & (z > 0.0)
    out[ok] = np.clip(np.rint(z[ok] * 1000.0), 1, 65535).astype(np.uint16)
    return out
