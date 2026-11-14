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
