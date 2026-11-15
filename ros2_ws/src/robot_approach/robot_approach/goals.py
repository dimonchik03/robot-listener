"""Turn a person estimate into a Nav2 goal the robot can actually reach.

Validation runs against the GLOBAL costmap, not the local one. The local
costmap here is a 3x3 m rolling window (nav2.yaml), i.e. +/-1.5 m around the
robot, so a goal in front of a person 2.5 m away falls outside it entirely and
the lookup would be meaningless.
"""

import math

STANDOFF_M = 0.5
STANDOFF_ALTERNATES_M = (0.5, 0.6, 0.7)
APPROACH_ANGLES_RAD = (0.0,
                       math.radians(30.0), math.radians(-30.0),
                       math.radians(60.0), math.radians(-60.0),
                       math.radians(90.0), math.radians(-90.0))

# nav2 publishes /global_costmap/costmap as an OccupancyGrid, which is the RAW
# 0-255 costmap rescaled: FREE 0 -> 0, INSCRIBED 253 -> 99, LETHAL 254 -> 100,
# NO_INFORMATION 255 -> -1, everything else linearly into 1..98. Comparing this
# topic against the raw thresholds silently never rejects anything, so every
# goal - including ones inside an obstacle - reaches Nav2 and the planner aborts
# with "Failed to create plan". Raw values are on /global_costmap/costmap_raw
# (nav2_msgs/Costmap) if they are ever needed; the rescaled ones are enough here
# because they preserve exactly the three distinctions that matter.
COST_INSCRIBED = 99
COST_LETHAL = 100
COST_UNKNOWN = -1

RAY_STEP_M = 0.05          # equals the map resolution
RAY_MAX_M = 5.0
RAY_BLOCKED_DIST_M = 0.5


class Grid:
    """Minimal accessor over an occupancy-style grid (map or costmap)."""

    def __init__(self, data, width, height, resolution, origin_x, origin_y):
        self.data = data
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y

    def index(self, x, y):
        col = int((x - self.origin_x) / self.resolution)
        row = int((y - self.origin_y) / self.resolution)
        if col < 0 or row < 0 or col >= self.width or row >= self.height:
            return None
        return row * self.width + col

    def at(self, x, y):
        i = self.index(x, y)
        if i is None:
            return None
        return self.data[i]


def disc_occupied(grid, x, y, radius, occ_threshold=65, min_cells=2):
    """True when a disc around (x, y) overlaps mapped structure.

    Requiring two cells rather than one avoids vetoing on a single blurred map
    edge while still catching real structure. A hit only downweights - people
    do stand next to walls.
    """
    if grid is None:
        return False
    hits = 0
    steps = int(radius / grid.resolution) + 1
    for dr in range(-steps, steps + 1):
        for dc in range(-steps, steps + 1):
            px = x + dc * grid.resolution
            py = y + dr * grid.resolution
            if math.hypot(px - x, py - y) > radius:
                continue
            v = grid.at(px, py)
            if v is not None and v >= occ_threshold:
                hits += 1
                if hits >= min_cells:
                    return True
    return False


def raycast_free_distance(grid, ox, oy, theta, max_range=RAY_MAX_M,
                          occ_threshold=65):
    """Distance along theta to the first mapped obstacle, or max_range."""
    if grid is None:
        return max_range
    d = 0.0
    while d < max_range:
        d += RAY_STEP_M
        v = grid.at(ox + d * math.cos(theta), oy + d * math.sin(theta))
        if v is not None and v >= occ_threshold:
            return d
    return max_range


def goal_candidates(person, ray_origin):
    """Poses on a ring around the person, direct approach first.

    The 0.5 m standoff sits 0.62 m from the leg returns, comfortably outside the
    0.35 m inflation radius, so the person's own legs - which ARE marked in the
    costmap - cannot block their own approach goal. A 0.3 m standoff would have.
    """
    px, py = person
    base = math.atan2(ray_origin[1] - py, ray_origin[0] - px)
    out = []
    for standoff in STANDOFF_ALTERNATES_M:
        for da in APPROACH_ANGLES_RAD:
            a = base + da
            gx = px + standoff * math.cos(a)
            gy = py + standoff * math.sin(a)
            yaw = math.atan2(py - gy, px - gx)
            out.append((gx, gy, yaw, standoff, da))
    return out


def pick_goal(person, ray_origin, robot_xy, costmap):
    """Lowest-cost reachable pose nearest the robot, or None if the ring is blocked."""
    best = None
    for gx, gy, yaw, standoff, da in goal_candidates(person, ray_origin):
        cost = costmap.at(gx, gy) if costmap is not None else 0
        if cost is None:
            continue
        if cost >= COST_INSCRIBED:
            continue
        # NO_INFORMATION is allowed but sorted last: planner_server runs with
        # allow_unknown, so treating unknown as blocked would report
        # GOAL_BLOCKED in any corner the robot has not explored yet.
        rank = (1 if cost == COST_UNKNOWN else 0,
                math.hypot(gx - robot_xy[0], gy - robot_xy[1]))
        if best is None or rank < best[0]:
            best = (rank, (gx, gy, yaw, standoff, da))
    return best[1] if best else None


# --- objects -------------------------------------------------------------------
#
# T3 counts a robot as "at the table" when its centre is 0.10-0.60 m from the
# table's edge. Nav2 stops on entering its 0.12 m goal tolerance, so the
# preferred 0.35 m standoff ends at 0.23-0.47 m. Larger standoffs are
# fallbacks for crowded spots; 0.30 m is the closest a 0.40 x 0.24 m footprint
# parks without its nose touching the edge.
OBJECT_STANDOFFS_M = (0.35, 0.45, 0.30)
OBJECT_ANGLE_STEP_RAD = math.radians(10.0)
OBJECT_STEP_M = 0.02
OBJECT_MAX_REACH_M = 3.0
ROBOT_CLEARANCE_M = 0.10
# A goal must see the object: no lethal cell between them. The standoff ring
# reaches through walls - the kitchen chair stands 0.12 m from the kitchen
# wall, so free ring points lie in the next room (t3_full2: in t3_full1 the
# baseline's point was taught there). The segment is checked up to this far
# before the object's edge, where the object's own cells begin.
OBJECT_LOS_MARGIN_M = 0.10


def _segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    norm = dx * dx + dy * dy
    t = 0.0 if norm < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / norm))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def polygon_distance(px, py, polygon):
    """Distance from a point to a convex polygon (0 inside); points/segments too."""
    pts = list(polygon)
    if not pts:
        return float('inf')
    if len(pts) == 1:
        return math.hypot(px - pts[0][0], py - pts[0][1])
    if len(pts) >= 3:
        inside = True
        for i in range(len(pts)):
            ax, ay = pts[i]
            bx, by = pts[(i + 1) % len(pts)]
            if (bx - ax) * (py - ay) - (by - ay) * (px - ax) < 0:
                inside = False
                break
        if inside:
            return 0.0
    edges = len(pts) if len(pts) >= 3 else 1
    return min(_segment_distance(px, py, *pts[i], *pts[(i + 1) % len(pts)])
               for i in range(edges))


def disc_free(costmap, x, y, radius=ROBOT_CLEARANCE_M):
    """Worst cost under a small disc: (ok, any_unknown)."""
    if costmap is None:
        return True, False
    unknown = False
    steps = int(radius / costmap.resolution) + 1
    for dr in range(-steps, steps + 1):
        for dc in range(-steps, steps + 1):
            px = x + dc * costmap.resolution
            py = y + dr * costmap.resolution
            if math.hypot(px - x, py - y) > radius:
                continue
            v = costmap.at(px, py)
            if v is None or v >= COST_INSCRIBED:
                return False, unknown
            unknown |= v == COST_UNKNOWN
    return True, unknown


def sees_object(costmap, gx, gy, nx, ny, margin=OBJECT_LOS_MARGIN_M):
    """No lethal cell on the segment from (gx, gy) to `margin` short of (nx, ny)."""
    if costmap is None:
        return True
    dx, dy = nx - gx, ny - gy
    length = math.hypot(dx, dy)
    reach = length - margin
    if reach <= 0.0:
        return True
    step = costmap.resolution * 0.5
    k = 0
    while True:
        s = min(reach, k * step)
        v = costmap.at(gx + dx * s / length, gy + dy * s / length)
        if v is not None and v >= COST_LETHAL:
            return False
        if s >= reach:
            return True
        k += 1


def object_goal_candidates(polygon, standoff):
    """Poses `standoff` from the polygon edge, on rays from its centre:
    [(x, y, yaw, nx, ny)] with (nx, ny) the point of the object it faces.

    Along a ray from an interior point the distance to a convex polygon only
    grows, so the standoff point is found by bisection (the manager computes
    this while the task is LOCATING; a stepped search over a 40-vertex RGB-D
    hull took a noticeable fraction of a second).
    """
    pts = list(polygon)
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    out = []
    n = int(round(2.0 * math.pi / OBJECT_ANGLE_STEP_RAD))
    for k in range(n):
        a = k * OBJECT_ANGLE_STEP_RAD
        ca, sa = math.cos(a), math.sin(a)
        if polygon_distance(cx + OBJECT_MAX_REACH_M * ca, cy + OBJECT_MAX_REACH_M * sa,
                            pts) < standoff:
            continue
        lo, hi = 0.0, OBJECT_MAX_REACH_M
        while hi - lo > OBJECT_STEP_M / 4.0:
            mid = (lo + hi) / 2.0
            if polygon_distance(cx + mid * ca, cy + mid * sa, pts) >= standoff:
                hi = mid
            else:
                lo = mid
        gx, gy = cx + hi * ca, cy + hi * sa
        # Face the nearest point of the object, not its centre: from the side
        # of a long table the centre can be 40 deg off the edge in front.
        edges = len(pts) if len(pts) >= 3 else max(1, len(pts) - 1)
        i = min(range(edges), key=lambda e: _segment_distance(
            gx, gy, *pts[e], *pts[(e + 1) % len(pts)]))
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % len(pts)]
        dx, dy = bx - ax, by - ay
        norm = dx * dx + dy * dy
        s = 0.0 if norm < 1e-12 else max(0.0, min(1.0, ((gx - ax) * dx + (gy - ay) * dy) / norm))
        nx, ny = ax + s * dx, ay + s * dy
        out.append((gx, gy, math.atan2(ny - gy, nx - gx), nx, ny))
    return out


def pick_object_goal(polygon, robot_xy, costmap):
    """(x, y, yaw, standoff) next to an object footprint, or None if boxed in.

    The first standoff with any free candidate that sees the object wins;
    within it the candidate nearest the robot, known space before unknown.
    """
    if not polygon:
        return None
    for standoff in OBJECT_STANDOFFS_M:
        best = None
        for gx, gy, yaw, nx, ny in object_goal_candidates(polygon, standoff):
            ok, unknown = disc_free(costmap, gx, gy)
            if not ok or not sees_object(costmap, gx, gy, nx, ny):
                continue
            rank = (1 if unknown else 0, math.hypot(gx - robot_xy[0], gy - robot_xy[1]))
            if best is None or rank < best[0]:
                best = (rank, (gx, gy, yaw, standoff))
        if best is not None:
            return best[1]
    return None
