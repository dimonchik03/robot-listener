"""Remove simulated people from the scan that SLAM maps with.

Why: slam_toolbox in mapping mode integrates whatever stands still long enough,
so a person model placed for an evaluation trial becomes a permanent "ghost"
obstacle in /map. A ghost then changes later trials (the map veto, the planner,
placement checks) depending on trial order, which would break the paired
comparison. Pausing SLAM instead is not an option: wheel odometry of this
skid-prone model drifts by tens of degrees per session, and localization then
collapses while mapping is paused (measured 2026-11-14, see
docs/baseline-comparison-plan.md).

So SLAM gets /scan_static: the same scan with beams that end on a person
removed, using simulator ground truth. This is the simulation stand-in for a
map built in advance without people. Everything that perceives people - the
grounder, the Nav2 obstacle layers, the evaluation - keeps the full /scan.

A removed beam is encoded as range_max + 1.0, the X3 model's out-of-band "no
return": it neither marks nor clears in SLAM, exactly like a real dropout.
"""

import math

MASK_RADIUS_M = 0.35   # legs reach 0.15 m from the body centre; the rest is timing margin


def mask_people(ranges, angle_min, angle_increment, range_max, lidar_pose, people,
                radius=MASK_RADIUS_M):
    """Return (new_ranges, n_masked).

    lidar_pose is (x, y, yaw) of the lidar in the same frame as `people`, a
    sequence of (x, y) body centres.
    """
    if not people:
        return list(ranges), 0
    lx, ly, lyaw = lidar_pose
    out = list(ranges)
    masked = 0
    r2 = radius * radius
    # Cheap rejection: only beams within the angular shadow of a person can hit it.
    shadows = []
    for px, py in people:
        dx, dy = px - lx, py - ly
        d = math.hypot(dx, dy)
        if d <= radius:
            shadows.append((None, None, px, py))
            continue
        half = math.asin(min(1.0, radius / d))
        shadows.append((math.atan2(dy, dx), half, px, py))
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r > range_max:
            continue
        a = lyaw + angle_min + i * angle_increment
        ex, ey = lx + r * math.cos(a), ly + r * math.sin(a)
        for centre, half, px, py in shadows:
            if centre is not None:
                diff = math.atan2(math.sin(a - centre), math.cos(a - centre))
                if abs(diff) > half:
                    continue
            if (ex - px) ** 2 + (ey - py) ** 2 <= r2:
                out[i] = range_max + 1.0
                masked += 1
                break
    return out, masked


# Furniture is semi-static: it stays put for a trial but the evaluation moves it
# between trials (the "object was moved after teaching" scene). For the same
# reason as people it is kept out of the SLAM map; the Nav2 obstacle layers and
# the robot's perception still see it in the full /scan.
FURNITURE_MARGIN_M = 0.05


def mask_footprints(ranges, angle_min, angle_increment, range_max, lidar_pose, boxes,
                    margin=FURNITURE_MARGIN_M):
    """Return (new_ranges, n_masked) with beams that end on a footprint removed.

    boxes is a sequence of (footprint, pose) in the lidar_pose frame, footprint
    [xmin, ymin, xmax, ymax] in the model frame (see furniture.py).
    """
    from medbot_sim.furniture import bounding_radius, signed_distance

    if not boxes:
        return list(ranges), 0
    lx, ly, lyaw = lidar_pose
    shadows = []
    for footprint, pose in boxes:
        reach = bounding_radius(footprint) + margin
        dx, dy = pose[0] - lx, pose[1] - ly
        d = math.hypot(dx, dy)
        half = None if d <= reach else math.asin(min(1.0, reach / d))
        shadows.append((math.atan2(dy, dx), half, footprint, pose))
    out = list(ranges)
    masked = 0
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r > range_max:
            continue
        a = lyaw + angle_min + i * angle_increment
        ex, ey = lx + r * math.cos(a), ly + r * math.sin(a)
        for centre, half, footprint, pose in shadows:
            if half is not None:
                diff = math.atan2(math.sin(a - centre), math.cos(a - centre))
                if abs(diff) > half:
                    continue
            if signed_distance(ex, ey, footprint, pose) <= margin:
                out[i] = range_max + 1.0
                masked += 1
                break
    return out, masked
