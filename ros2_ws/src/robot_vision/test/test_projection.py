"""Box -> object points, on synthetic depth images and scans."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_vision.projection import (StaticGrid, box_azimuths, components, convex_hull,
                                     min_area_rect, rgb_lidar_estimate, rgbd_estimate)

W, H = 480, 270
FX = FY = 400.0
K = np.array([[FX, 0, W / 2], [0, FY, H / 2], [0, 0, 1.0]])
CAM_Z = 1.0


def camera_at_origin_looking_along_x():
    """Optical frame (z fwd, x right, y down) at (0, 0, CAM_Z), level."""
    T = np.eye(4)
    T[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
    T[:3, 3] = (0.0, 0.0, CAM_Z)
    return T


def render(boxes, wall_x=None):
    """Ray-cast axis-aligned boxes (xmin, xmax, ymin, ymax, zmax) and a floor."""
    T = camera_at_origin_looking_along_x()
    vs, us = np.mgrid[0:H, 0:W]
    d_cam = np.stack(((us - W / 2) / FX, (vs - H / 2) / FY, np.ones_like(us, dtype=float)), -1)
    d = d_cam @ T[:3, :3].T
    depth = np.full((H, W), np.inf)
    o = T[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        t_floor = np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf)
    depth = np.minimum(depth, t_floor)
    if wall_x is not None:
        t_wall = np.where(d[..., 0] > 0, (wall_x - o[0]) / d[..., 0], np.inf)
        depth = np.minimum(depth, t_wall)
    for x0, x1, y0, y1, z1 in boxes:
        with np.errstate(divide='ignore', invalid='ignore'):
            tmin = np.full((H, W), -np.inf)
            tmax = np.full((H, W), np.inf)
            for k, (lo, hi) in enumerate(((x0, x1), (y0, y1), (0.0, z1))):
                a = (lo - o[k]) / d[..., k]
                b = (hi - o[k]) / d[..., k]
                tmin = np.maximum(tmin, np.minimum(a, b))
                tmax = np.minimum(tmax, np.maximum(a, b))
        hit = (tmax >= tmin) & (tmin > 0)
        depth = np.where(hit, np.minimum(depth, tmin), depth)
    # Depth along the optical axis (what a depth camera reports), not the ray.
    return (depth * d_cam[..., 2]).astype(np.float32), T


def project(T, x, y, z):
    pc = np.linalg.inv(T) @ np.array((x, y, z, 1.0))
    return FX * pc[0] / pc[2] + W / 2, FY * pc[1] / pc[2] + H / 2


def box_of(T, x0, x1, y0, y1, z1):
    corners = [project(T, x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (0.0, z1)]
    us, vs = zip(*corners)
    return (max(0, min(us)), max(0, min(vs)), min(W - 1, max(us)), min(H - 1, max(vs)))


def test_rgbd_finds_a_block_and_its_size():
    block = (2.0, 2.8, -0.35, 0.35, 0.75)
    depth, T = render([block])
    est, why = rgbd_estimate(depth, box_of(T, *block), K, T)
    assert why == 'ok'
    cx, cy = est['centre']
    # Only the near face and the top are visible: the centre sits between the
    # front face and the true centre, laterally exact.
    assert 2.0 <= cx <= 2.45 and abs(cy) < 0.05
    assert 0.55 <= est["extent"][0] <= 0.85
    assert 0.6 <= est['height'] <= 0.8


def test_rgbd_drops_floor_and_mapped_walls():
    block = (2.0, 2.4, -0.2, 0.2, 0.5)
    depth, T = render([block], wall_x=3.0)
    occ = np.zeros((100, 100), dtype=int)
    occ[:, 79:81] = 100           # wall at x = 3.0 (origin -1, -2.5; 0.05 m cells)
    grid = StaticGrid(occ, 0.05, (-1.0, -2.5))
    est, why = rgbd_estimate(depth, box_of(T, *block), K, T, grid)
    assert why == 'ok'
    assert np.all(est['points_xy'][:, 0] < 2.5)


def test_rgbd_reports_too_few_points_for_an_empty_box():
    depth, T = render([])
    est, why = rgbd_estimate(depth, (200, 200, 260, 260), K, T)
    assert est is None and why == 'too_few_points'


def test_box_azimuths_left_is_counter_clockwise():
    T = camera_at_origin_looking_along_x()
    left, right = box_azimuths((100, 100, 380, 170), K, T, shrink=0.0)
    assert left > 0 > right
    assert math.isclose(left, math.atan2(140, FX), abs_tol=1e-6)


def test_rgb_lidar_takes_the_nearest_compact_group_in_the_box():
    T = camera_at_origin_looking_along_x()
    scan = np.array([(2.0, 0.05), (2.02, -0.05), (2.01, 0.0),     # object at 2 m
                     (4.0, 0.1), (4.0, -0.1),                      # wall behind
                     (1.0, 1.5)])                                  # outside the box
    est, why = rgb_lidar_estimate(scan, (200, 100, 280, 170), K, T)
    assert why == 'ok' and est['n'] == 3
    assert abs(est['centre'][0] - 2.01) < 0.02 and est['extent'] is None


def test_rgb_lidar_single_stray_return_is_not_an_object():
    T = camera_at_origin_looking_along_x()
    est, why = rgb_lidar_estimate(np.array([(2.0, 0.0), (4.0, 0.0)]),
                                  (200, 100, 280, 170), K, T)
    assert est is None and why == 'no_compact_group'


def test_components_split_far_blobs():
    xy = np.array([(0, 0), (0.05, 0), (1, 1), (1.05, 1.02)])
    labels = components(xy)
    assert labels[0] == labels[1] != labels[2] == labels[3]


def test_hull_and_min_area_rect_of_a_rotated_rectangle():
    a = math.radians(30)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    rect = np.array([(x, y) for x in np.linspace(-0.7, 0.7, 15)
                     for y in np.linspace(-0.4, 0.4, 9)]) @ R.T + (2.0, 1.0)
    long_side, short_side, centre = min_area_rect(convex_hull(rect))
    # The hull rounds coordinates to 0.1 mm.
    assert math.isclose(long_side, 1.4, abs_tol=1e-3)
    assert math.isclose(short_side, 0.8, abs_tol=1e-3)
    assert np.allclose(centre, (2.0, 1.0), atol=1e-3)
