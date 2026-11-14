"""Score lidar candidates against the acoustic bearing, and decide.

This is where the thesis' central idea becomes arithmetic: a 15-degree-class
bearing on its own puts the speaker anywhere along a metre-wide arc at 4 m, but
intersecting that arc with lidar clusters collapses the error to the lidar's
own ~10 cm - whenever a cluster is found at all.
"""

import math

from robot_approach.angles import ang_diff
from robot_approach.clustering import PAIR_MAX_SEP_M

# Hard wedge. The design note says 20 deg; the adversarial review widened it to
# 25 until the mic mount yaw is calibrated on site, because an uncalibrated
# mount bias is systematic and does not average away. Both live here so the
# thesis can quote the pair.
WEDGE_HARD_REJECT_RAD = math.radians(25.0)
WEDGE_HARD_REJECT_CALIBRATED_RAD = math.radians(20.0)

# The published per-utterance sigma drives the Gaussian, but it is clamped: an
# unclamped large sigma flattens the angular term to a constant and lets legness
# alone pick the winner, exactly in the marginal cases the wedge exists to
# arbitrate.
SIGMA_WEDGE_MIN_RAD = math.radians(8.0)
SIGMA_WEDGE_MAX_RAD = math.radians(15.0)

# "The speaker is usually the closest person on the bearing."
RANGE_PRIOR_M = 6.0

WIDTH_BAND_MIN_M = 0.05
WIDTH_BAND_MAX_M = 0.20
WIDTH_TAPER_MAX_M = 0.40
WIDTH_TAPER_FLOOR = 0.2

# 2*sigma^2*ln(1.5) at sigma = 15 deg means a leg pair outscores an unpaired
# cluster that is up to 13.5 deg better in bearing: strong enough to beat a wall
# return sitting on the ray, too weak to beat a 20 deg disagreement.
PAIR_BONUS = 1.5

# A genuine leg at range may only appear in 2 of 5 revolutions once triangulation
# dropout bites, so low consistency halves the score instead of rejecting.
K_CONSISTENCY_FLOOR = 0.5

MAP_VETO_FACTOR = 0.2

# Raised from the design note's 0.15 after measurement. The calibration table
# below scores genuine people at 0.27-1.02 and clutter at 0.04-0.19, and 0.15
# was letting a wall fragment 0.5 m from the robot (k=2/5, unpaired, score
# 0.188) win over an absent person - the robot then reported OK, drove nowhere,
# and the recovery ladder never fired because nothing had "failed".
SCORE_MIN = 0.25
SCORE_RATIO_MIN = 1.5
# The thesis states as a non-claim that two people closer than ~20-25 deg are
# not distinguishable. Auto-resolving at 15 deg would contradict it from the
# stage, and since this is an OR clause the larger value is the conservative one.
CANDIDATE_SEPARATION_RAD = math.radians(25.0)

# The lidar sees the front face of the legs; push the estimate to body centre.
PERSON_DEPTH_OFFSET_M = 0.12


def width_score(width):
    """1.0 across the true single-leg band, tapering rather than cliffing.

    A cliff would be brittle: 2-3 cm of range noise sits right on the boundary.
    """
    if WIDTH_BAND_MIN_M <= width <= WIDTH_BAND_MAX_M:
        return 1.0
    if width > WIDTH_BAND_MAX_M:
        if width >= WIDTH_TAPER_MAX_M:
            return WIDTH_TAPER_FLOOR
        t = (width - WIDTH_BAND_MAX_M) / (WIDTH_TAPER_MAX_M - WIDTH_BAND_MAX_M)
        return 1.0 - t * (1.0 - WIDTH_TAPER_FLOOR)
    return WIDTH_TAPER_FLOOR


def legness(candidate, n_scans, map_overlap):
    score = width_score(candidate['width'])
    if candidate.get('paired'):
        score *= PAIR_BONUS
    k = candidate.get('k_scans', 1)
    consistency = K_CONSISTENCY_FLOOR + (1.0 - K_CONSISTENCY_FLOOR) * min(1.0, k / max(1, n_scans))
    score *= consistency
    if map_overlap:
        score *= MAP_VETO_FACTOR
    return score


# With the robot standing still and the scene static, a cluster that appears in
# only one of the associated scans is noise by construction - a real object is
# there in every revolution that does not drop it. This is the k-of-N
# consistency count doing the job it exists for.
MIN_K_SCANS = 2


def score_candidates(candidates, theta_map, sigma_rad, n_scans, map_overlaps,
                     hard_reject=WEDGE_HARD_REJECT_RAD):
    """Score each candidate; those outside the hard wedge are dropped."""
    sigma = min(SIGMA_WEDGE_MAX_RAD, max(SIGMA_WEDGE_MIN_RAD, sigma_rad))
    scored = []
    for cand, overlap in zip(candidates, map_overlaps):
        if n_scans >= MIN_K_SCANS and cand.get('k_scans', 1) < MIN_K_SCANS:
            continue
        delta = abs(ang_diff(cand['bearing'], theta_map))
        if delta > hard_reject:
            continue
        angular = math.exp(-(delta * delta) / (2.0 * sigma * sigma))
        near = math.exp(-cand['range'] / RANGE_PRIOR_M)
        leg = legness(cand, n_scans, overlap)
        out = dict(cand)
        out['delta'] = delta
        out['legness'] = leg
        out['map_overlap'] = overlap
        out['score'] = angular * near * leg
        scored.append(out)
    scored.sort(key=lambda c: c['score'], reverse=True)
    return scored


def collapse_same_person(scored, radius=None):
    """Merge candidates that belong to one person before deciding.

    AMBIGUOUS is supposed to mean "two people". Two legs of ONE person sit about
    0.18 m apart, i.e. a few degrees at any useful range, so as separate
    candidates they always fail both the score-ratio and the angular-separation
    test and report ambiguity for a scene that contains exactly one speaker.
    Measured case: legs scoring 0.536 and 0.451, ratio 1.19, separated 5.2 deg.

    Walking the scored list from the top and absorbing anything within a leg
    pair's separation also fixes the position: when both members are leg-sized
    the keeper moves to their midpoint, which is the body centre rather than one
    shin.
    """
    if radius is None:
        radius = PAIR_MAX_SEP_M
    kept = []
    for cand in scored:
        owner = None
        for k in kept:
            d = math.hypot(cand['centroid'][0] - k['centroid'][0],
                           cand['centroid'][1] - k['centroid'][1])
            if d <= radius:
                owner = k
                break
        if owner is None:
            kept.append(dict(cand))
            continue
        both_legs = (WIDTH_BAND_MIN_M <= cand['width'] <= WIDTH_BAND_MAX_M
                     and WIDTH_BAND_MIN_M <= owner['width'] <= WIDTH_BAND_MAX_M)
        if both_legs and not owner.get('paired'):
            owner['centroid'] = ((owner['centroid'][0] + cand['centroid'][0]) / 2.0,
                                 (owner['centroid'][1] + cand['centroid'][1]) / 2.0)
            owner['paired'] = True
        owner['k_scans'] = max(owner.get('k_scans', 1), cand.get('k_scans', 1))
        owner['absorbed'] = owner.get('absorbed', 0) + 1
    return kept


def decide(scored):
    """Return (index, reason). index is -1 when nothing is accepted."""
    if not scored:
        return -1, 'no_candidate'
    best = scored[0]
    if best['score'] <= SCORE_MIN:
        return -1, 'below_score_min'
    if len(scored) == 1:
        return 0, 'single'
    second = scored[1]
    if second['score'] <= 0.0 or best['score'] / second['score'] > SCORE_RATIO_MIN:
        return 0, 'margin'
    if abs(ang_diff(best['bearing'], second['bearing'])) > CANDIDATE_SEPARATION_RAD:
        return 0, 'separated'
    return -1, 'ambiguous'


def person_position(candidate, ray_origin):
    """Push the cluster centroid away from the sensor to the body centre."""
    cx, cy = candidate['centroid']
    dx, dy = cx - ray_origin[0], cy - ray_origin[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return cx, cy
    return cx + PERSON_DEPTH_OFFSET_M * dx / d, cy + PERSON_DEPTH_OFFSET_M * dy / d
