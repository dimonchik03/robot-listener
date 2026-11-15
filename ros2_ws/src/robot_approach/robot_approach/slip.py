"""Wheel-slip detector: do the lidar scans agree that the robot moved? (pure)

Against an obstacle no sensor sees (glass, a step below the scan plane) the
robot keeps pushing; its wheels slip and wheel odometry keeps counting metres.
Everything downstream believes it: the monitor's progress check, Nav2's
controller and SLAM, which drags the whole map along. A4 pilot 2026-11-15:
7.7 m of slip, the map turned by 40 deg, and both the stock Nav2 tree and our
monitor reported "arrived" 1.5-1.8 m short of the goal, behind the pane.

The detector weighs two explanations of two lidar scans WINDOW_S apart: the
robot moved as odometry says, or it did not move at all. Each scan becomes a
point set in the robot frame; the later set is carried into the earlier frame
under each hypothesis, and the median distance to the nearest earlier point
says how well that hypothesis explains the pair. A check says "slip" when
odometry claims a clear motion, explains the scans worse than the lidar noise
allows, and standing still explains them at least 1 / RATIO times better.
CONFIRM such checks in a row raise the alarm.

The thresholds come from the X3 model (medbot_sim/scan_noise.py: sigma = 1.5 %
of range, so a few cm at 2-4 m), not from the glass episodes: NOISE_M keeps a
robot driving along a wall - whose points slide along the same line and so fit
"standing still" well too - from ever being called stuck while odometry fits.
"""

import math

WINDOW_S = 1.5
CHECK_EVERY_S = 0.5
MIN_MOTION_M = 0.15          # odometry must claim at least this much travel ...
MIN_TURN_RAD = 0.25          # ... or this much turning within the window
MIN_RANGE_M = 0.20           # nearer beams hit the robot itself
MAX_RANGE_M = 4.0            # farther: dark-target dropouts and 6 cm noise
MAX_POINTS = 120
MIN_POINTS = 20
CLIP_M = 1.0                 # a nearest-neighbour distance counts at most this
NOISE_M = 0.06               # odometry explains the pair within lidar noise: no slip
RATIO = 0.5                  # standing still must fit at least twice as well
CONFIRM = 2


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def scan_points(ranges, angle_min, angle_increment, range_max=MAX_RANGE_M,
                max_points=MAX_POINTS, offset=(0.0, 0.0, 0.0)):
    """Valid beams as (x, y) in the robot frame, thinned to at most max_points.

    offset: the scanner's pose in the robot frame (x, y, yaw), so that the
    points share the frame odometry moves (a lever arm matters when turning).
    """
    limit = min(MAX_RANGE_M, range_max)
    ox, oy, oa = offset
    pts = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or not (MIN_RANGE_M < r < limit):
            continue
        a = angle_min + i * angle_increment + oa
        pts.append((ox + r * math.cos(a), oy + r * math.sin(a)))
    if len(pts) > max_points:
        step = len(pts) / float(max_points)
        pts = [pts[int(k * step)] for k in range(max_points)]
    return pts


def relative_motion(p0, p1):
    """Pose p1 (x, y, yaw) seen from pose p0: (dx, dy, dyaw) in p0's frame."""
    x0, y0, a0 = p0
    x1, y1, a1 = p1
    c, s = math.cos(a0), math.sin(a0)
    dx, dy = x1 - x0, y1 - y0
    return c * dx + s * dy, -s * dx + c * dy, wrap(a1 - a0)


def fit_residual(earlier, later, motion):
    """Median distance from `later` points, carried by `motion` into the earlier
    frame, to their nearest `earlier` point (each distance clipped at CLIP_M)."""
    dx, dy, da = motion
    c, s = math.cos(da), math.sin(da)
    clip2 = CLIP_M * CLIP_M
    dists = []
    for x, y in later:
        X, Y = c * x - s * y + dx, s * x + c * y + dy
        best = clip2
        for ex, ey in earlier:
            d = (X - ex) * (X - ex) + (Y - ey) * (Y - ey)
            if d < best:
                best = d
        dists.append(math.sqrt(best))
    if not dists:
        return float('nan')
    dists.sort()
    return dists[len(dists) // 2]


def judge(earlier, later, motion):
    """One check: dict with the verdict and the two residuals."""
    travel = math.hypot(motion[0], motion[1])
    out = {'travel_m': travel, 'turn_rad': abs(motion[2]), 'odom_fit_m': None,
           'still_fit_m': None, 'slip': False, 'reason': ''}
    if travel < MIN_MOTION_M and abs(motion[2]) < MIN_TURN_RAD:
        out['reason'] = 'no_claimed_motion'
        return out
    if len(earlier) < MIN_POINTS or len(later) < MIN_POINTS:
        out['reason'] = 'too_few_points'
        return out
    odom_fit = fit_residual(earlier, later, motion)
    still_fit = fit_residual(earlier, later, (0.0, 0.0, 0.0))
    out.update(odom_fit_m=odom_fit, still_fit_m=still_fit)
    out['slip'] = odom_fit > NOISE_M and still_fit < RATIO * odom_fit
    out['reason'] = 'scans_say_still' if out['slip'] else 'scans_agree'
    return out


class SlipDetector:
    """Feed (time, odometry pose, scan points); add() is True once slip is confirmed."""

    def __init__(self, window_s=WINDOW_S, every_s=CHECK_EVERY_S, confirm=CONFIRM):
        self.window_s = float(window_s)
        self.every_s = float(every_s)
        self.confirm = int(confirm)
        self.reset()

    def reset(self):
        self.history = []
        self.streak = 0
        self.last_check_t = None
        self.last = None

    def add(self, t, odom_pose, points):
        self.history.append((t, odom_pose, points))
        while self.history and t - self.history[0][0] > 2.0 * self.window_s:
            self.history.pop(0)
        if self.last_check_t is not None and t - self.last_check_t < self.every_s:
            return False
        old = None
        for item in self.history:
            if t - item[0] >= self.window_s:
                old = item
            else:
                break
        if old is None:
            return False
        self.last_check_t = t
        self.last = judge(old[2], points, relative_motion(old[1], odom_pose))
        self.streak = self.streak + 1 if self.last['slip'] else 0
        return self.streak >= self.confirm
