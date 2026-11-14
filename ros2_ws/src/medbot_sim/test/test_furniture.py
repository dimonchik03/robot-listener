"""Furniture layout, footprint geometry, depth noise and the SLAM furniture mask."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from medbot_sim import furniture
from medbot_sim.depth_noise import degrade, to_millimetres
from medbot_sim.people_mask import mask_footprints

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'furniture.yaml'
TEMPLATES = Path(__file__).resolve().parents[1] / 'models' / 'furniture'
# Interior faces of the walls in apartment.sdf: (xmin, xmax, ymin, ymax) boxes.
WALLS = [(-3.05, 3.05, 2.45, 2.55), (-3.05, 3.05, -2.55, -2.45),
         (2.95, 3.05, -2.55, 2.55), (-3.05, -2.95, -2.55, 2.55),
         (1.15, 1.25, -0.9, 2.5), (-3.0, -0.4, 0.55, 0.65), ]


def layout():
    return furniture.load(str(CONFIG))


def test_every_instance_has_a_template_and_an_asset():
    data = layout()
    for name, inst in data['instances'].items():
        spec = data['types'][inst['type']]
        assert (TEMPLATES / spec['template']).is_file(), name
        assert spec['asset'] in data['assets'], name
        assert spec['category'] in ('table', 'chair', 'sofa', 'armchair')
    for spec in data['types'].values():
        text = (TEMPLATES / spec['template']).read_text()
        assert '__INSTANCE__' in text and 'model://%s/' % spec['asset'] in text


def test_signed_distance_and_corners():
    fp, pose = [-0.5, -0.25, 0.5, 0.25], (1.0, 2.0, math.pi / 2)
    assert math.isclose(furniture.signed_distance(1.0, 2.0, fp, pose), -0.25)
    # Turned 90 deg: the long side now runs along y.
    assert math.isclose(furniture.signed_distance(1.0, 2.8, fp, pose), 0.3, abs_tol=1e-9)
    assert math.isclose(furniture.signed_distance(1.5, 2.0, fp, pose), 0.25, abs_tol=1e-9)
    xs, ys = zip(*furniture.corners(fp, pose))
    assert math.isclose(max(xs) - min(xs), 0.5) and math.isclose(max(ys) - min(ys), 1.0)


def test_default_layout_clears_walls_and_other_furniture():
    data = layout()
    boxes = {}
    for name, inst in data['instances'].items():
        fp = furniture.instance_footprint(data, name)
        boxes[name] = (fp, tuple(inst['pose']))
    for name, (fp, pose) in boxes.items():
        for x0, x1, y0, y1 in WALLS:
            for cx, cy in furniture.corners(fp, pose):
                inside = x0 <= cx <= x1 and y0 <= cy <= y1
                assert not inside, '%s corner inside a wall' % name
    names = sorted(boxes)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            for cx, cy in furniture.corners(*boxes[a]):
                assert furniture.signed_distance(cx, cy, *boxes[b]) > 0.0, (a, b)


def test_mask_footprints_removes_beams_on_furniture_only():
    # Lidar at the origin looking along +x; a table 2 m ahead, a wall at 4 m.
    n = 361
    angle_min, inc = -math.pi / 2, math.pi / (n - 1)
    ranges = []
    for i in range(n):
        a = angle_min + i * inc
        ranges.append(1.6 / math.cos(a) if abs(math.tan(a)) * 1.6 <= 0.4 else 4.0)
    box = ([-0.4, -0.4, 0.4, 0.4], (2.0, 0.0, 0.0))
    out, masked = mask_footprints(ranges, angle_min, inc, 8.0, (0.0, 0.0, 0.0), [box])
    assert masked > 0
    assert all(r == 9.0 for r, r0 in zip(out, ranges) if r0 < 3.0)
    assert all(r == r0 for r, r0 in zip(out, ranges) if r0 == 4.0)


def test_depth_noise_grows_with_distance_and_drops_pixels():
    rng = np.random.default_rng(1)
    near = degrade(np.full((200, 200), 1.0, np.float32), rng)
    far = degrade(np.full((200, 200), 4.0, np.float32), rng)
    assert 0.003 < np.nanstd(near) < 0.010
    assert 0.05 < np.nanstd(far) < 0.09
    assert 0.01 < np.isnan(near).mean() < 0.06
    beyond = degrade(np.full((10, 10), 7.0, np.float32), rng)
    assert np.isnan(beyond).all()


def test_depth_goes_out_as_millimetres_with_zero_for_missing():
    mm = to_millimetres(np.array([[1.2345, np.nan], [0.0, 70.0]], np.float32))
    assert mm.dtype == np.uint16
    assert mm.tolist() == [[1234, 0], [0, 65535]] or mm.tolist() == [[1235, 0], [0, 65535]]


def test_fault_props_are_separate_from_furniture():
    data = layout()
    props = furniture.prop_names(data)
    assert set(props) == {'barrier_1', 'glass_1'}
    assert not set(props) & set(data['instances'])
    assert furniture.entity_names(data)[:len(data['instances'])] == tuple(data['instances'])
    for name in props:
        inst, spec = furniture.entity(data, name)
        text = (TEMPLATES / spec['template']).read_text()
        assert '__INSTANCE__' in text and 'model://' not in text, name
        assert '<static>true</static>' in text and 'static_publisher' in text, name
        assert furniture.entity_footprint(data, name) == furniture.prop_footprint(data, name)
        # Parked outside the walls, so they never meet the robot by accident.
        x, y, _yaw = inst['pose']
        assert abs(x) > 3.6 or abs(y) > 3.1, name
    # The glass pane is invisible to rendering sensors: collision, no visual.
    glass = (TEMPLATES / 'glass.sdf').read_text()
    assert '<collision' in glass and '<visual' not in glass
    barrier = (TEMPLATES / 'barrier.sdf').read_text()
    assert '<collision' in barrier and '<visual' in barrier


def test_unknown_prop_type_is_rejected(tmp_path):
    text = CONFIG.read_text(encoding='utf-8').replace(
        'glass_1:   {type: glass,', 'glass_1:   {type: window,')
    broken = tmp_path / 'furniture.yaml'
    broken.write_text(text, encoding='utf-8')
    try:
        furniture.load(str(broken))
    except ValueError as exc:
        assert 'glass_1' in str(exc)
    else:
        raise AssertionError('unknown prop type accepted')
