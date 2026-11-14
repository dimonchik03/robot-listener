"""X3-like range degradation applied on top of an ideal gpu_lidar scan.

Gazebo's <noise> block only supports a flat Gaussian, but the YDLidar X3 is a
triangulation lidar with two properties the flat model misses:

  1. range noise scales with range (~1-2% of r), not a constant 2-3 cm;
  2. returns on low-reflectivity targets (dark trousers - the most common
     garment in a defense audience) drop out entirely beyond ~2.5-3 m.

Certifying leg grounding on the flat model would promise 3-4 m performance the
real sensor cannot deliver and break the "transfer unchanged" claim at exactly
the demo distances. See the adversarial verification in
docs/design-details-raw.md.

Reflectivity is not available in a LaserScan, so low-reflectivity foreground
targets are approximated by range discontinuity: a beam whose range is well
short of its local neighbourhood median is treated as a small foreground object
(legs, a box) and gets the dark-target dropout curve, while wall-like beams keep
a small baseline dropout. This is an approximation, and it is the one place
where the sim deliberately does not model physics directly. Applying the dark
curve to every beam instead would erode the walls and destroy SLAM, which is
not what a real X3 does to a white wall.

A dropped beam is encoded as `range_max + 1.0`, NOT as inf. Both slam_toolbox
and the Nav2 obstacle layer discard readings outside [range_min, range_max], so
an out-of-band value neither marks nor clears - the correct semantics for "no
return". An inf can instead be interpreted as a maximum-range reading and
RAYTRACED, which would clear map cells along the beam and slowly erode the very
walls the robot localizes against.
"""

import math

NOISE_FRACTION = 0.015     # 1.5% of range, mid-band of the measured 1-2%
NOISE_FLOOR_M = 0.008      # near-field noise does not vanish as r -> 0
DROPOUT_START_M = 2.0      # dark targets start thinning out here
DROPOUT_FULL_M = 4.0       # ... and are essentially gone here
DROPOUT_MAX_P = 0.9        # never 1.0: even dark cloth returns occasionally
BASELINE_DROPOUT_P = 0.01  # bright surfaces (walls) still miss a beam sometimes
FOREGROUND_MARGIN_M = 0.30 # how far short of the local median counts as foreground
FOREGROUND_WINDOW = 9      # beams either side used for the local median
# Only NARROW foreground objects get the dark-target curve. The physical claim
# is about dark clothing on a person's legs, not about furniture: applying it to
# every foreground beam punches holes in sofas, boxes and wall corners, and the
# resulting flicker fills the Nav2 costmap with spurious lethal cells until the
# planner cannot find a path anywhere. Measured: 3 of 4 navigation goals aborted
# with the width test absent, 0 of 4 with it in place.
DARK_TARGET_MAX_WIDTH_M = 0.25


def _local_median(ranges, index, window, range_max):
    """Median of the finite ranges around `index`, wrapping around the scan."""
    n = len(ranges)
    vals = []
    for k in range(index - window, index + window + 1):
        r = ranges[k % n]
        if math.isfinite(r) and r < range_max:
            vals.append(r)
    if not vals:
        return range_max
    vals.sort()
    return vals[len(vals) // 2]


def dark_dropout_probability(r):
    """Dropout probability for a low-reflectivity target at range r."""
    if r <= DROPOUT_START_M:
        return BASELINE_DROPOUT_P
    if r >= DROPOUT_FULL_M:
        return DROPOUT_MAX_P
    t = (r - DROPOUT_START_M) / (DROPOUT_FULL_M - DROPOUT_START_M)
    return BASELINE_DROPOUT_P + t * (DROPOUT_MAX_P - BASELINE_DROPOUT_P)


def is_foreground(ranges, index, range_max):
    """True when beam `index` sits well in front of its neighbourhood.

    Legs and small props satisfy this; a flat wall does not.
    """
    r = ranges[index]
    if not math.isfinite(r) or r >= range_max:
        return False
    return r < _local_median(ranges, index, FOREGROUND_WINDOW, range_max) - FOREGROUND_MARGIN_M


def dark_target_mask(ranges, range_max, angle_increment):
    """Which beams belong to a narrow foreground object (a leg, not a sofa).

    Contiguous foreground beams are grouped into runs and the run's physical
    chord is measured; only runs narrower than a leg pair get the dark-clothing
    dropout curve.
    """
    n = len(ranges)
    fg = [is_foreground(ranges, i, range_max) for i in range(n)]
    mask = [False] * n
    i = 0
    while i < n:
        if not fg[i]:
            i += 1
            continue
        j = i
        while j < n and fg[j]:
            j += 1
        run = list(range(i, j))
        mid = ranges[run[len(run) // 2]]
        width = len(run) * mid * angle_increment
        if width <= DARK_TARGET_MAX_WIDTH_M:
            for k in run:
                mask[k] = True
        i = j
    return mask


def degrade(ranges, range_min, range_max, rng, angle_increment=0.0157):
    """Return a new range list with X3-like noise and dropout applied.

    `rng` is a random.Random so the evaluation harness can seed it and replay a
    trial exactly. See the module docstring for why dropped beams are encoded as
    `range_max + 1.0` rather than inf.
    """
    no_return = range_max + 1.0
    dark = dark_target_mask(ranges, range_max, angle_increment)
    out = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r >= range_max:
            out.append(no_return)
            continue

        p_drop = dark_dropout_probability(r) if dark[i] else BASELINE_DROPOUT_P
        if rng.random() < p_drop:
            out.append(no_return)
            continue

        sigma = max(NOISE_FLOOR_M, NOISE_FRACTION * r)
        noisy = r + rng.gauss(0.0, sigma)
        if noisy < range_min or noisy >= range_max:
            out.append(no_return)
        else:
            out.append(noisy)
    return out
