"""Map binding and atomic persistence."""

import os

from courier_memory.store import BOUND, STALE, VOLATILE, LocationStore

POSE = (2.2, 0.9, 0.0)
QUAT = (0.0, 0.0, 0.7071, 0.7071)


def _make_map(root, payload=b'MAPDATA-v1'):
    os.makedirs(os.path.join(root, 'apartment'), exist_ok=True)
    with open(os.path.join(root, 'apartment', 'apartment.posegraph'), 'wb') as f:
        f.write(payload)
    with open(os.path.join(root, 'active_map'), 'w', encoding='utf-8') as f:
        f.write('apartment\n')


def test_teaching_before_any_map_is_volatile(tmp_path):
    store = LocationStore(str(tmp_path))
    assert store.state == VOLATILE
    assert store.remember('кухня', POSE, QUAT) == 'saved'


def test_rebind_anchors_volatile_locations(tmp_path):
    store = LocationStore(str(tmp_path))
    store.remember('кухня', POSE, QUAT)
    _make_map(str(tmp_path))
    assert store.rebind() == 1
    assert store.state == BOUND
    assert LocationStore(str(tmp_path)).locations.keys() == {'кухня'}


def test_locations_survive_a_restart(tmp_path):
    _make_map(str(tmp_path))
    LocationStore(str(tmp_path)).remember('кухня', POSE, QUAT, 'це кухня')
    reloaded = LocationStore(str(tmp_path))
    assert reloaded.state == BOUND
    assert reloaded.locations['кухня']['pose']['x'] == POSE[0]
    # The taught yaw must survive too: the robot faces the same way at handoff.
    assert reloaded.locations['кухня']['quaternion']['z'] == QUAT[2]


def test_changed_map_makes_every_location_stale(tmp_path):
    _make_map(str(tmp_path))
    LocationStore(str(tmp_path)).remember('кухня', POSE, QUAT)
    _make_map(str(tmp_path), b'MAPDATA-v2-DIFFERENT')
    reloaded = LocationStore(str(tmp_path))
    assert reloaded.state == STALE
    # Entries are still listed so the robot can name what must be re-taught.
    assert 'кухня' in reloaded.locations


def test_duplicate_teach_is_a_dialogue_branch(tmp_path):
    _make_map(str(tmp_path))
    store = LocationStore(str(tmp_path))
    assert store.remember('кухня', POSE, QUAT) == 'saved'
    assert store.remember('кухня', POSE, QUAT) == 'exists'
    assert store.remember('кухня', POSE, QUAT, overwrite=True) == 'updated'


def test_inflected_duplicate_collides_instead_of_adding(tmp_path):
    _make_map(str(tmp_path))
    store = LocationStore(str(tmp_path))
    store.remember('кухня', POSE, QUAT)
    assert store.remember('кухні', POSE, QUAT) == 'exists'
    assert len(store.locations) == 1


def test_no_partial_file_is_left_behind(tmp_path):
    _make_map(str(tmp_path))
    store = LocationStore(str(tmp_path))
    store.remember('кухня', POSE, QUAT)
    leftovers = [p for p in os.listdir(os.path.join(str(tmp_path), 'apartment'))
                 if p.startswith('.locations-')]
    assert leftovers == []
