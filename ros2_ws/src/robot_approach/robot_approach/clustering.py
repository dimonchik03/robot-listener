"""Leg clustering on 2D scans, and association across a few consecutive scans.

The raw design clustered an aggregated multi-scan point cloud with an
ordered-gap rule. That is internally inconsistent: aggregation destroys beam
ordering, so "break when the gap to the next beam exceeds ..." is undefined.
The corrected form, and the one the thesis claims as its contribution, is to
cluster each scan on its own - where beam order and range still exist - and
then associate cluster centroids across 3-5 scans taken RETROSPECTIVELY from a
ring buffer. The robot was already standing still while the person spoke, so
those scans exist by the time the intent arrives and nothing has to wait.

Association also yields a free consistency count (seen in k of N scans), which
is exactly the evidence needed against triangulation dropout: a real leg that
vanishes in two revolutions out of five is still a leg.
"""

import math

GAP_MIN_M = 0.08          # absolute floor on the break threshold
GAP_BEAM_FACTOR = 2.5     # ... plus 2.5 beam widths at that range
MIN_POINTS = 3
MIN_POINTS_FAR = 2
# A 0.12 m leg subtends 3 beams only out to 2.38 m at 0.9 deg/beam, so a flat
# ">=3 points until 3.0 m" rule (as the design note has it) would drop EVERY leg
# between 2.4 and 3.0 m - a hole sitting inside the claimed 3 m envelope. The
# relaxation boundary is therefore 2.2 m, not 3.0 m.
MIN_POINTS_RELAX_RANGE_M = 2.2
CLUSTER_W_MIN_M = 0.05
CLUSTER_W_MAX_M = 0.40
RANGE_MIN_M = 0.30
RANGE_MAX_M = 5.00

# Above the range noise, below the 0.18 m leg separation: noise never splits a
# track and the two legs never merge into one.
ASSOC_RADIUS_M = 0.10

LEG_W_MIN_M = 0.05
LEG_W_MAX_M = 0.20
PAIR_MAX_SEP_M = 0.45


def cluster_scan(ranges, angle_min, angle_increment, range_min, range_max):
    """Ordered adaptive-gap clustering of one scan, in the sensor frame.

    Returns a list of dicts: centroid (x, y), range, bearing, width, n_points.
    """
    n = len(ranges)
    valid = []
    for i, r in enumerate(ranges):
        ok = (math.isfinite(r) and range_min <= r <= range_max
              and RANGE_MIN_M <= r <= RANGE_MAX_M)
        valid.append(r if ok else None)

    def gap_ok(i, j):
        a, b = valid[i], valid[j]
        if a is None or b is None:
            return False
        r = min(a, b)
        limit = max(GAP_MIN_M, GAP_BEAM_FACTOR * r * angle_increment)
        ax, ay = a * math.cos(angle_min + i * angle_increment), a * math.sin(angle_min + i * angle_increment)
        bx, by = b * math.cos(angle_min + j * angle_increment), b * math.sin(angle_min + j * angle_increment)
        return math.hypot(bx - ax, by - ay) <= limit

    runs = []
    current = []
    for i in range(n):
        if valid[i] is None:
            if current:
                runs.append(current)
                current = []
            continue
        if current and gap_ok(current[-1], i):
            current.append(i)
        else:
            if current:
                runs.append(current)
            current = [i]
    if current:
        runs.append(current)

    # A person standing directly behind the robot straddles index 0 / n-1. The
    # scan spans -pi..+pi, so without this merge such a person is split into two
    # half-clusters that both fail the point-count and width tests - and
    # "directly behind" is the single most likely place for someone calling the
    # robot to be.
    if len(runs) > 1 and runs[0][0] == 0 and runs[-1][-1] == n - 1:
        if gap_ok(runs[-1][-1], runs[0][0]):
            runs[0] = runs[-1] + runs[0]
            runs.pop()

    clusters = []
    for run in runs:
        pts = []
        for i in run:
            r = valid[i]
            a = angle_min + i * angle_increment
            pts.append((r * math.cos(a), r * math.sin(a)))
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        rng = math.hypot(cx, cy)
        width = math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1])
        need = MIN_POINTS_FAR if rng > MIN_POINTS_RELAX_RANGE_M else MIN_POINTS
        if len(pts) < need:
            continue
        if not (CLUSTER_W_MIN_M <= width <= CLUSTER_W_MAX_M):
            continue
        clusters.append({
            'centroid': (cx, cy),
            'range': rng,
            'bearing': math.atan2(cy, cx),
            'width': width,
            'n_points': len(pts),
        })
    return clusters


def associate(scan_clusters):
    """Merge per-scan clusters into tracks by nearest centroid.

    `scan_clusters` is a list (one entry per scan) of cluster lists, already in
    a common frame. Returns tracks with an averaged centroid and k_scans.
    """
    tracks = []
    for clusters in scan_clusters:
        for c in clusters:
            best, best_d = None, ASSOC_RADIUS_M
            for t in tracks:
                d = math.hypot(c['centroid'][0] - t['centroid'][0],
                               c['centroid'][1] - t['centroid'][1])
                if d < best_d:
                    best, best_d = t, d
            if best is None:
                tracks.append({
                    'centroid': c['centroid'],
                    'width': c['width'],
                    'n_points': c['n_points'],
                    'k_scans': 1,
                    '_members': [c],
                })
            else:
                best['_members'].append(c)
                k = len(best['_members'])
                best['centroid'] = (
                    sum(m['centroid'][0] for m in best['_members']) / k,
                    sum(m['centroid'][1] for m in best['_members']) / k)
                best['width'] = sum(m['width'] for m in best['_members']) / k
                best['n_points'] = max(m['n_points'] for m in best['_members'])
                best['k_scans'] = k
    for t in tracks:
        cx, cy = t['centroid']
        t['range'] = math.hypot(cx, cy)
        t['bearing'] = math.atan2(cy, cx)
        del t['_members']
    return tracks


def pair_legs(tracks):
    """Merge leg-sized track pairs into one person candidate at their midpoint.

    Beyond about 4.3 m the 2.5-beam-width gap threshold exceeds the 0.18 m leg
    separation, so the two legs merge into a single cluster upstream and no pair
    is available. That is a computed limit of leg-pair evidence, independent of
    the reflectivity argument, and it is why pairing is a score bonus rather
    than a requirement.
    """
    legs = [t for t in tracks if LEG_W_MIN_M <= t['width'] <= LEG_W_MAX_M]
    used = set()
    candidates = []
    for i, a in enumerate(legs):
        if i in used:
            continue
        for j in range(i + 1, len(legs)):
            if j in used:
                continue
            b = legs[j]
            d = math.hypot(a['centroid'][0] - b['centroid'][0],
                           a['centroid'][1] - b['centroid'][1])
            if d <= PAIR_MAX_SEP_M:
                mx = (a['centroid'][0] + b['centroid'][0]) / 2.0
                my = (a['centroid'][1] + b['centroid'][1]) / 2.0
                candidates.append({
                    'centroid': (mx, my),
                    'range': math.hypot(mx, my),
                    'bearing': math.atan2(my, mx),
                    'width': (a['width'] + b['width']) / 2.0,
                    'n_points': a['n_points'] + b['n_points'],
                    'k_scans': max(a['k_scans'], b['k_scans']),
                    'paired': True,
                })
                used.add(i)
                used.add(j)
                break
    for i, t in enumerate(legs):
        if i not in used:
            c = dict(t)
            c['paired'] = False
            candidates.append(c)
    for t in tracks:
        if not (LEG_W_MIN_M <= t['width'] <= LEG_W_MAX_M):
            c = dict(t)
            c['paired'] = False
            candidates.append(c)
    return candidates
