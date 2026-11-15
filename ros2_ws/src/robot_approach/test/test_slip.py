"""Wheel-slip detector (robot_approach/slip.py) on a synthetic X3-like lidar."""
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_approach import slip  # noqa: E402
from robot_approach.task_monitor import TaskMonitor  # noqa: E402

BEAMS = 400
RANGE_MAX = 8.0
ROOM = [(-3.0, -2.5, 3.0, -2.5), (3.0, -2.5, 3.0, 2.5), (3.0, 2.5, -3.0, 2.5),
        (-3.0, 2.5, -3.0, -2.5),
        # a box and a wall stub, so the room is not a featureless rectangle
        (0.0, -0.8, 0.4, -0.8), (0.4, -0.8, 0.4, -0.4), (0.4, -0.4, 0.0, -0.4),
        (0.0, -0.4, 0.0, -0.8), (1.2, -0.9, 1.2, 2.5)]
# 12 m corridor, 1.2 m wide: everything parallel to the motion but its ends.
CORRIDOR = [(-6.0, -0.6, 6.0, -0.6), (-6.0, 0.6, 6.0, 0.6),
            (-6.0, -0.6, -6.0, 0.6), (6.0, -0.6, 6.0, 0.6)]


def cast(px, py, a, walls):
    dx, dy = math.cos(a), math.sin(a)
    best = float('inf')
    for x1, y1, x2, y2 in walls:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((x1 - px) * ey - (y1 - py) * ex) / den
        u = ((x1 - px) * dy - (y1 - py) * dx) / den
        if t > 1e-6 and -1e-9 <= u <= 1.0 + 1e-9:
            best = min(best, t)
    return best


def scan(pose, walls, rng):
    """X3-like scan from pose: sigma = max(0.008, 1.5 % r), 1 % dropouts."""
    x, y, yaw = pose
    inc = 2.0 * math.pi / BEAMS
    ranges = []
    for i in range(BEAMS):
        r = cast(x, y, yaw - math.pi + i * inc, walls)
        if r >= RANGE_MAX or rng.random() < 0.01:
            ranges.append(RANGE_MAX + 1.0)
            continue
        ranges.append(r + rng.gauss(0.0, max(0.008, 0.015 * r)))
    return slip.scan_points(ranges, -math.pi, inc, RANGE_MAX)


def drive(true_poses, odom_poses, walls, dt=0.1, seed=7):
    """Feed a run to a detector; time of the first alarm, or None."""
    rng = random.Random(seed)
    det = slip.SlipDetector()
    for k, (truth, odom) in enumerate(zip(true_poses, odom_poses)):
        if det.add(k * dt, odom, scan(truth, walls, rng)):
            return k * dt, det
    return None, det


def line(start, v, w, n, dt=0.1):
    x, y, a = start
    out = []
    for _ in range(n):
        out.append((x, y, a))
        x += v * dt * math.cos(a)
        y += v * dt * math.sin(a)
        a = slip.wrap(a + w * dt)
    return out


def test_relative_motion_is_in_the_earlier_frame():
    dx, dy, da = slip.relative_motion((1.0, 1.0, math.pi / 2), (1.0, 2.0, math.pi))
    assert abs(dx - 1.0) < 1e-9 and abs(dy) < 1e-9 and abs(da - math.pi / 2) < 1e-9


def test_scan_points_drops_self_hits_far_and_invalid_beams_and_applies_offset():
    pts = slip.scan_points([0.1, 1.0, float('nan'), 5.0, 9.0], 0.0, math.pi / 2, 8.0,
                           offset=(0.1, 0.0, 0.0))
    assert len(pts) == 1
    x, y = pts[0]
    assert abs(x - 0.1) < 1e-9 and abs(y - 1.0) < 1e-9


def test_normal_driving_never_alarms():
    poses = line((-2.0, -1.8, 0.0), 0.25, 0.0, 120)          # along the south wall
    assert drive(poses, poses, ROOM)[0] is None
    poses = line((-2.0, 1.5, -0.6), 0.25, 0.15, 120)         # a curve across the room
    assert drive(poses, poses, ROOM, seed=8)[0] is None


def test_driving_down_a_featureless_corridor_never_alarms():
    poses = line((-4.0, 0.0, 0.0), 0.25, 0.0, 150)
    assert drive(poses, poses, CORRIDOR, seed=9)[0] is None


def test_turning_on_the_spot_never_alarms():
    poses = line((-1.0, 1.0, 0.0), 0.0, 0.45, 100)
    assert drive(poses, poses, ROOM, seed=10)[0] is None


def test_standing_still_is_never_checked():
    poses = [(-1.0, 1.0, 0.3)] * 60
    t, det = drive(poses, poses, ROOM, seed=11)
    assert t is None and det.last['reason'] == 'no_claimed_motion'


def test_pushing_against_an_invisible_pane_alarms_within_three_seconds():
    # The robot drives 1 s, hits the pane and stays; the wheels go on at 0.25 m/s.
    moving = line((-2.0, -1.6, 0.0), 0.25, 0.0, 10)
    stuck = [moving[-1]] * 60
    odom = line((-2.0, -1.6, 0.0), 0.25, 0.0, 70)
    t, det = drive(moving + stuck, odom, ROOM, seed=12)
    assert t is not None and 1.0 + 1.5 <= t <= 1.0 + 3.0, t
    assert det.last['still_fit_m'] < slip.RATIO * det.last['odom_fit_m']


def test_rotational_slip_alarms():
    # The wheels claim a turn on the spot the body does not make.
    still = [(-1.0, 1.0, 0.0)] * 60
    odom = line((-1.0, 1.0, 0.0), 0.0, 0.45, 60)
    t, _det = drive(still, odom, ROOM, seed=13)
    assert t is not None and t <= 3.0


def test_monitor_hands_over_on_slip_only_while_driving():
    now = [0.0]
    m = TaskMonitor(lambda: now[0], lambda: now[0])
    assert not m.slipping('idle')
    m.begin_intent(object())
    m.target(m.task_id, m.attempt_id, (1.0, 0.0, 0.0))
    serial = m.nav_serial
    m.goal_response(serial, True)
    m.arm_response(serial, True)
    assert m.state == 'NAVIGATING'
    m.take_effects()
    assert m.slipping('odometry 0.38 m')
    assert m.state == 'STOPPING' and m.stop_reason == 'wheels_slipping'
    assert m.stop_destination == 'WAITING_USER'
    assert any(e['kind'] == 'cancel_goal' for e in m.take_effects())
