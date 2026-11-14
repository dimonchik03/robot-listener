"""From a detector box to the object's points on the floor plane.

Two ways, the two arms of the A3 comparison, fed by the SAME detection:

  rgbd_estimate       depth pixels inside the box -> 3-D points in the map ->
                      floor and walls removed -> the connected blob the box
                      centre votes for. Gives position, footprint and size.
  rgb_lidar_estimate  the box only gives a bearing interval; the range comes
                      from the 2-D scan in that interval (nearest compact group
                      of returns). The scan plane at 0.22 m cuts a table or a
                      chair through its legs, so position is rough and there is
                      no usable size - the classic RGB + 2-D lidar fusion.

Both reject points on the static map's structure (walls): the SLAM map is
built without furniture (medbot_sim people/furniture mask), so anything that
coincides with a mapped wall is background, not the object.

Pure numpy; the node supplies images, intrinsics and transforms.
"""

import math

import numpy as np

MIN_DEPTH_M = 0.20
MAX_DEPTH_M = 6.0
BOX_SHRINK = 0.10           # the outer 10 % of a box is mostly background
CENTRE_SHARE = 0.40         # inner part of the box whose points vote for the blob
PIXEL_STRIDE = 2
FLOOR_CUT_M = 0.04          # below: floor (plane z = 0 in the map)
TOP_CUT_M = 2.0             # above: wall only, furniture is lower
CELL_M = 0.08               # connected-component grid on the floor plane
STRUCTURE_MARGIN_M = 0.10   # this close to a mapped wall counts as the wall
MIN_POINTS = 30
LIDAR_GAP_M = 0.25          # range gap that splits returns into groups
LIDAR_MIN_POINTS = 2
LIDAR_BEARING_SHRINK = 0.20


def quaternion_matrix(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform(translation, quaternion):
    """4x4 homogeneous transform from a TF translation + (x, y, z, w)."""
    out = np.eye(4)
    out[:3, :3] = quaternion_matrix(quaternion)
    out[:3, 3] = translation
    return out


class StaticGrid:
    """Occupied cells of the SLAM map, dilated by `margin`, for point tests."""

    def __init__(self, occupancy, resolution, origin_xy, margin=STRUCTURE_MARGIN_M,
                 occupied_threshold=65):
        occ = np.asarray(occupancy).reshape(-1)
        self.resolution = float(resolution)
        self.origin = (float(origin_xy[0]), float(origin_xy[1]))
        self.shape = np.asarray(occupancy).shape
        grid = (occ >= occupied_threshold).reshape(self.shape)
        k = int(math.ceil(margin / self.resolution))
        if k > 0:
            padded = np.pad(grid, k)
            dilated = np.zeros_like(grid)
            for dy in range(-k, k + 1):
                for dx in range(-k, k + 1):
                    if dx * dx + dy * dy <= k * k:
                        dilated |= padded[k + dy:k + dy + grid.shape[0],
                                          k + dx:k + dx + grid.shape[1]]
            grid = dilated
        self.blocked = grid

    @classmethod
    def from_msg(cls, msg, margin=STRUCTURE_MARGIN_M):
        info = msg.info
        occ = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        return cls(occ, info.resolution, (info.origin.position.x, info.origin.position.y),
                   margin)

    def is_structure(self, xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        col = np.floor((xy[:, 0] - self.origin[0]) / self.resolution).astype(int)
        row = np.floor((xy[:, 1] - self.origin[1]) / self.resolution).astype(int)
        inside = (row >= 0) & (row < self.shape[0]) & (col >= 0) & (col < self.shape[1])
        out = np.zeros(len(xy), dtype=bool)
        out[inside] = self.blocked[row[inside], col[inside]]
        return out


def shrink_box(box, share):
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) * share, (y2 - y1) * share
    return x1 + dx, y1 + dy, x2 - dx, y2 - dy


def backproject(depth, box, K, T_map_cam, shrink=BOX_SHRINK, stride=PIXEL_STRIDE):
    """Valid depth pixels of the shrunken box -> (map points (N, 3), pixels (N, 2))."""
    h, w = depth.shape
    x1, y1, x2, y2 = shrink_box(box, shrink)
    u0, u1 = max(0, int(math.floor(x1))), min(w - 1, int(math.ceil(x2)))
    v0, v1 = max(0, int(math.floor(y1))), min(h - 1, int(math.ceil(y2)))
    if u1 <= u0 or v1 <= v0:
        return np.zeros((0, 3)), np.zeros((0, 2))
    vs, us = np.mgrid[v0:v1 + 1:stride, u0:u1 + 1:stride]
    z = depth[vs, us].astype(float)
    valid = np.isfinite(z) & (z >= MIN_DEPTH_M) & (z <= MAX_DEPTH_M)
    us, vs, z = us[valid].astype(float), vs[valid].astype(float), z[valid]
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    cam = np.stack(((us - cx) * z / fx, (vs - cy) * z / fy, z, np.ones_like(z)), 1)
    points = (cam @ np.asarray(T_map_cam).T)[:, :3]
    return points, np.stack((us, vs), 1)


def components(xy, cell=CELL_M):
    """Connected components (8-neighbour) of points on a floor grid -> labels."""
    if len(xy) == 0:
        return np.zeros(0, dtype=int)
    keys = np.floor(np.asarray(xy) / cell).astype(int)
    cells = {}
    for i, key in enumerate(map(tuple, keys)):
        cells.setdefault(key, []).append(i)
    labels = np.full(len(xy), -1, dtype=int)
    seen = {}
    current = 0
    for start in cells:
        if start in seen:
            continue
        stack = [start]
        seen[start] = current
        while stack:
            cx, cy = stack.pop()
            for idx in cells[(cx, cy)]:
                labels[idx] = current
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (cx + dx, cy + dy)
                    if nb in cells and nb not in seen:
                        seen[nb] = current
                        stack.append(nb)
        current += 1
    return labels


def convex_hull(xy):
    """Monotone chain; counter-clockwise, no repeated first point."""
    pts = sorted(set(map(tuple, np.round(np.asarray(xy, dtype=float), 4))))
    if len(pts) <= 2:
        return np.array(pts, dtype=float).reshape(-1, 2)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], dtype=float)


def min_area_rect(hull):
    """(long_side, short_side, centre_xy) of the minimum-area enclosing box."""
    hull = np.asarray(hull, dtype=float)
    if len(hull) == 0:
        return 0.0, 0.0, (float('nan'), float('nan'))
    if len(hull) < 3:
        span = np.ptp(hull, axis=0) if len(hull) > 1 else np.zeros(2)
        centre = hull.mean(0)
        return float(np.hypot(*span)), 0.0, (float(centre[0]), float(centre[1]))
    best = None
    for i in range(len(hull)):
        edge = hull[(i + 1) % len(hull)] - hull[i]
        norm = np.hypot(*edge)
        if norm < 1e-9:
            continue
        u = edge / norm
        v = np.array((-u[1], u[0]))
        a, b = hull @ u, hull @ v
        area = np.ptp(a) * np.ptp(b)
        if best is None or area < best[0]:
            ca, cb = (a.min() + a.max()) / 2.0, (b.min() + b.max()) / 2.0
            best = (area, np.ptp(a), np.ptp(b), ca * u + cb * v)
    _, la, lb, centre = best
    return float(max(la, lb)), float(min(la, lb)), (float(centre[0]), float(centre[1]))


def rgbd_estimate(depth, box, K, T_map_cam, grid=None):
    """(estimate, reason). estimate: points_xy, hull, centre, extent, height, n."""
    points, pixels = backproject(depth, box, K, T_map_cam)
    if len(points) == 0:
        return None, 'no_depth'
    keep = (points[:, 2] > FLOOR_CUT_M) & (points[:, 2] < TOP_CUT_M)
    if grid is not None:
        keep &= ~grid.is_structure(points[:, :2])
    points, pixels = points[keep], pixels[keep]
    if len(points) < MIN_POINTS:
        return None, 'too_few_points'
    labels = components(points[:, :2])
    cx1, cy1, cx2, cy2 = shrink_box(box, (1.0 - CENTRE_SHARE) / 2.0)
    central = ((pixels[:, 0] >= cx1) & (pixels[:, 0] <= cx2)
               & (pixels[:, 1] >= cy1) & (pixels[:, 1] <= cy2))
    votes = np.bincount(labels[central], minlength=labels.max() + 1) if central.any() \
        else np.zeros(labels.max() + 1, dtype=int)
    sizes = np.bincount(labels)
    # Most central votes wins; size breaks ties (and decides when no centre
    # pixel survived, e.g. the gap between a chair's back slats).
    chosen = int(np.lexsort((sizes, votes))[-1])
    blob = points[labels == chosen]
    if len(blob) < MIN_POINTS:
        return None, 'too_few_points'
    xy = blob[:, :2]
    hull = convex_hull(xy)
    long_side, short_side, centre = min_area_rect(hull)
    return {
        'points_xy': xy, 'hull': hull, 'centre': centre,
        'extent': (long_side, short_side),
        'height': float(np.percentile(blob[:, 2], 95)), 'n': int(len(blob)),
    }, 'ok'


def box_azimuths(box, K, T_map_cam, shrink=LIDAR_BEARING_SHRINK):
    """Map-frame azimuths of the box's left and right edges, seen from the camera."""
    x1, _, x2, _ = shrink_box(box, shrink)
    vc = (box[1] + box[3]) / 2.0
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    R = np.asarray(T_map_cam)[:3, :3]
    out = []
    for u in (x1, x2):
        ray = R @ np.array(((u - cx) / fx, (vc - cy) / fy, 1.0))
        out.append(math.atan2(ray[1], ray[0]))
    return out[0], out[1]


def rgb_lidar_estimate(scan_xy, box, K, T_map_cam, grid=None):
    """(estimate, reason) from the box bearing interval and map-frame scan points."""
    scan_xy = np.asarray(scan_xy, dtype=float).reshape(-1, 2)
    if len(scan_xy) == 0:
        return None, 'no_scan'
    T = np.asarray(T_map_cam)
    origin = T[:2, 3]
    left, right = box_azimuths(box, K, T)
    # Image x grows to the right, i.e. clockwise: the interval runs from the
    # right edge counter-clockwise to the left edge.
    rel = scan_xy - origin
    az = np.arctan2(rel[:, 1], rel[:, 0])
    span = (left - right) % (2.0 * math.pi)
    inside = ((az - right) % (2.0 * math.pi)) <= span
    rng = np.hypot(rel[:, 0], rel[:, 1])
    inside &= rng <= MAX_DEPTH_M
    if grid is not None:
        inside &= ~grid.is_structure(scan_xy)
    if not inside.any():
        return None, 'no_return_in_box'
    idx = np.flatnonzero(inside)
    idx = idx[np.argsort(rng[idx])]
    group = [idx[0]]
    for j in idx[1:]:
        if rng[j] - rng[group[-1]] > LIDAR_GAP_M:
            if len(group) >= LIDAR_MIN_POINTS:
                break
            group = [j]
        else:
            group.append(j)
    if len(group) < LIDAR_MIN_POINTS:
        return None, 'no_compact_group'
    xy = scan_xy[group]
    hull = convex_hull(xy)
    centre = xy.mean(0)
    return {
        'points_xy': xy, 'hull': hull, 'centre': (float(centre[0]), float(centre[1])),
        'extent': None, 'height': None, 'n': int(len(xy)),
    }, 'ok'
