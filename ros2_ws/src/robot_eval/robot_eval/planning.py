"""Reference shortest feasible path (L_ref) for SPL and K_route.

L_ref is the length of the shortest path the platform could have driven from
its start to the success zone around the TRUE target, on the same map and with
the same notion of "feasible" for every variant. It is deliberately computed
independently of Nav2: the planner under test must not define its own
yardstick (docs/baseline-comparison-plan.md, section 5).

Method: 8-connected A* on the occupancy grid with obstacles inflated by the
robot radius, the goal being a REGION (every free cell of the success zone),
then line-of-sight shortcutting so the length approaches the Euclidean
shortest path rather than the octile length of grid moves.
"""

import heapq
import math

OCCUPIED = 50            # occupancy value at and above which a cell is an obstacle
DEFAULT_INFLATE_M = 0.20  # between the inscribed (0.12) and circumscribed (0.23) radius
PERSON_DISC_M = 0.20      # legs plus margin: the person is an obstacle too


class OccGrid:
    """Row-major occupancy grid in a metric frame (OccupancyGrid layout)."""

    def __init__(self, data, width, height, resolution, origin_x, origin_y):
        self.data = list(data)
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)

    @classmethod
    def from_dict(cls, d):
        return cls(d['data'], d['width'], d['height'], d['resolution'],
                   d['origin_x'], d['origin_y'])

    def to_dict(self):
        return {'width': self.width, 'height': self.height, 'resolution': self.resolution,
                'origin_x': self.origin_x, 'origin_y': self.origin_y, 'data': self.data}

    def cell(self, x, y):
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        if 0 <= col < self.width and 0 <= row < self.height:
            return col, row
        return None

    def center(self, col, row):
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def value(self, col, row):
        return self.data[row * self.width + col]

    def value_at(self, x, y):
        c = self.cell(x, y)
        return None if c is None else self.value(*c)


def blocked_mask(grid, inflate_m=DEFAULT_INFLATE_M, discs=(), unknown_is_free=True):
    """Set of blocked (col, row): obstacles grown by inflate_m, plus extra discs.

    Unknown cells count as free, like Nav2's planner with allow_unknown: the
    arena is closed by mapped walls, so unknown space cannot open a shortcut.
    """
    r_cells = int(math.ceil(inflate_m / grid.resolution))
    offsets = [(dc, dr) for dc in range(-r_cells, r_cells + 1)
               for dr in range(-r_cells, r_cells + 1)
               if math.hypot(dc, dr) * grid.resolution <= inflate_m + 1e-9]
    blocked = set()
    for row in range(grid.height):
        base = row * grid.width
        for col in range(grid.width):
            v = grid.data[base + col]
            if v >= OCCUPIED or (v < 0 and not unknown_is_free):
                for dc, dr in offsets:
                    c, r = col + dc, row + dr
                    if 0 <= c < grid.width and 0 <= r < grid.height:
                        blocked.add((c, r))
    for (cx, cy, radius) in discs:
        reach = radius + inflate_m
        center = grid.cell(cx, cy)
        if center is None:
            continue
        span = int(math.ceil(reach / grid.resolution))
        for dc in range(-span, span + 1):
            for dr in range(-span, span + 1):
                c, r = center[0] + dc, center[1] + dr
                if not (0 <= c < grid.width and 0 <= r < grid.height):
                    continue
                x, y = grid.center(c, r)
                if math.hypot(x - cx, y - cy) <= reach:
                    blocked.add((c, r))
    return blocked


def line_free(grid, blocked, a, b):
    """True when the segment a->b crosses no blocked cell (half-cell sampling)."""
    (ax, ay), (bx, by) = a, b
    length = math.hypot(bx - ax, by - ay)
    steps = max(1, int(math.ceil(length / (grid.resolution * 0.5))))
    for i in range(steps + 1):
        t = i / steps
        c = grid.cell(ax + (bx - ax) * t, ay + (by - ay) * t)
        if c is None or c in blocked:
            return False
    return True


def shortcut(grid, blocked, points):
    """Greedy line-of-sight smoothing: keep only the anchors that must turn."""
    if len(points) <= 2:
        return list(points)
    out = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not line_free(grid, blocked, points[i], points[j]):
            j -= 1
        out.append(points[j])
        i = j
    return out


def polyline_length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def _nearest_free(grid, blocked, cell, max_cells=40):
    """Closest unblocked cell by BFS ring search, with its metric distance."""
    if cell not in blocked:
        return cell, 0.0
    best = None
    for radius in range(1, max_cells + 1):
        for dc in range(-radius, radius + 1):
            for dr in (-radius, radius) if abs(dc) != radius else range(-radius, radius + 1):
                c, r = cell[0] + dc, cell[1] + dr
                if 0 <= c < grid.width and 0 <= r < grid.height and (c, r) not in blocked:
                    d = math.hypot(dc, dr) * grid.resolution
                    if best is None or d < best[1]:
                        best = ((c, r), d)
        if best is not None:
            return best
    return None, None


def shortest_to_region(grid, start_xy, in_region, heuristic, blocked):
    """A* from start to the nearest free cell where in_region(x, y) holds.

    Returns (length_m, polyline) or (None, None) when the region is unreachable.
    A start inside the inflated zone (the robot often stands next to furniture)
    is first moved to the nearest free cell, and that hop is added to the length.
    """
    start_cell = grid.cell(*start_xy)
    if start_cell is None:
        return None, None
    start_cell, hop = _nearest_free(grid, blocked, start_cell)
    if start_cell is None:
        return None, None

    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
             (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0))]
    res = grid.resolution
    g = {start_cell: 0.0}
    parent = {start_cell: None}
    queue = [(heuristic(*grid.center(*start_cell)), 0.0, start_cell)]
    goal = None
    while queue:
        _f, cost, cell = heapq.heappop(queue)
        if cost > g.get(cell, float('inf')):
            continue
        if in_region(*grid.center(*cell)):
            goal = cell
            break
        for dc, dr, step in moves:
            nxt = (cell[0] + dc, cell[1] + dr)
            if not (0 <= nxt[0] < grid.width and 0 <= nxt[1] < grid.height):
                continue
            if nxt in blocked:
                continue
            # No corner cutting between two blocked orthogonal neighbours.
            if dc and dr and ((cell[0] + dc, cell[1]) in blocked
                              or (cell[0], cell[1] + dr) in blocked):
                continue
            new = cost + step * res
            if new < g.get(nxt, float('inf')):
                g[nxt] = new
                parent[nxt] = cell
                heapq.heappush(queue, (new + heuristic(*grid.center(*nxt)), new, nxt))
    if goal is None:
        return None, None

    cells = []
    cell = goal
    while cell is not None:
        cells.append(cell)
        cell = parent[cell]
    cells.reverse()
    points = [tuple(start_xy)] + [grid.center(*c) for c in cells[1:]]
    if hop > 0:
        points.insert(1, grid.center(*start_cell))
    smooth = shortcut(grid, blocked, points)
    return polyline_length(smooth), smooth


def come_here_reference(grid, start_xy, person_xy, d_min, d_max,
                        inflate_m=DEFAULT_INFLATE_M, person_disc_m=PERSON_DISC_M):
    """L_ref for "come here": start -> any free cell d_min..d_max from the person."""
    blocked = blocked_mask(grid, inflate_m,
                           discs=[(person_xy[0], person_xy[1], person_disc_m)])
    px, py = person_xy

    def in_region(x, y):
        return d_min <= math.hypot(x - px, y - py) <= d_max

    def heuristic(x, y):
        return max(0.0, math.hypot(x - px, y - py) - d_max)

    if math.hypot(start_xy[0] - px, start_xy[1] - py) <= d_max and \
            in_region(*start_xy):
        return 0.0, [tuple(start_xy)]
    return shortest_to_region(grid, start_xy, in_region, heuristic, blocked)
