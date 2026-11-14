"""Object memory: association, evidence, forgetting moved objects."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_vision.object_map import MAX_MISSES, ObjectMap


def est(x, y, size=0.4, extent=True):
    xs, ys = np.meshgrid(np.linspace(x - size / 2, x + size / 2, 5),
                         np.linspace(y - size / 2, y + size / 2, 5))
    pts = np.stack((xs.ravel(), ys.ravel()), 1)
    return {'points_xy': pts, 'centre': (x, y), 'hull': pts,
            'extent': (size, size) if extent else None, 'height': 0.9 if extent else None,
            'n': len(pts)}


def test_needs_two_observations_before_it_is_reported():
    m = ObjectMap('rgbd')
    m.update([('chair', 0.5, est(1.0, 0.0))], 1.0)
    assert m.query('chair') == []
    m.update([('chair', 0.45, est(1.05, 0.02))], 1.5)
    found = m.query('chair')
    assert len(found) == 1 and found[0][1].observations == 2


def test_one_clear_detection_is_enough():
    m = ObjectMap('rgbd')
    m.update([('dining table', 0.65, est(2.0, 1.0, size=1.2))], 1.0)
    assert len(m.query('table')) == 1


def test_two_chairs_stay_two_tracks():
    m = ObjectMap('rgbd')
    for t in (1.0, 1.5):
        m.update([('chair', 0.8, est(1.0, 0.0)), ('chair', 0.8, est(2.5, 0.0))], t)
    assert len(m.query('chair')) == 2


def test_label_flicker_on_one_object_is_one_track():
    # The detector may call the same table "dining table" and then "bench".
    m = ObjectMap('rgbd')
    m.update([('dining table', 0.6, est(2.0, 1.0, size=1.2))], 1.0)
    m.update([('bench', 0.5, est(2.1, 1.0, size=1.2))], 1.5)
    m.update([('dining table', 0.3, est(2.0, 1.05, size=1.2))], 2.0)
    assert len(m.tracks) == 1
    found = m.query('table')
    assert len(found) == 1 and abs(found[0][0] - 0.9) < 1e-9


def test_size_turns_a_chair_label_into_an_armchair():
    m = ObjectMap('rgbd')
    for t in (1.0, 1.5):
        m.update([('chair', 0.7, est(1.0, 0.0, size=0.75))], t)
    assert m.query('armchair') and not m.query('chair')


def test_without_size_an_armchair_query_takes_chairs_too():
    m = ObjectMap('rgb_lidar')
    for t in (1.0, 1.5):
        m.update([('chair', 0.8, est(1.0, 0.0, extent=False))], t)
    assert m.query('chair') and m.query('armchair')
    assert m.query('chair')[0][0] > m.query('armchair')[0][0]


def test_a_moved_object_is_forgotten_after_misses_in_view():
    m = ObjectMap('rgbd')
    for t in (1.0, 1.5):
        m.update([('dining table', 0.7, est(2.0, 1.0, size=1.0))], t)
    for k in range(MAX_MISSES - 1):
        m.update([], 2.0 + k, visible=lambda track: True)
    assert len(m.tracks) == 1
    m.update([], 9.0, visible=lambda track: True)
    assert m.tracks == []


def test_out_of_view_objects_are_kept():
    m = ObjectMap('rgbd')
    m.update([('couch', 0.9, est(-2.0, 2.0, size=1.8))], 1.0)
    for k in range(10):
        m.update([], 2.0 + k, visible=lambda track: False)
    assert len(m.tracks) == 1


def test_a_hit_resets_the_miss_count():
    m = ObjectMap('rgbd')
    m.update([('chair', 0.8, est(1.0, 0.0))], 1.0)
    for k in range(MAX_MISSES - 1):
        m.update([], 2.0 + k, visible=lambda track: True)
    m.update([('chair', 0.8, est(1.0, 0.0))], 5.0)
    for k in range(MAX_MISSES - 1):
        m.update([], 6.0 + k, visible=lambda track: True)
    assert len(m.tracks) == 1
