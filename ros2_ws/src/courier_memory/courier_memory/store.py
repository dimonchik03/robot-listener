"""Persistence for voice-taught locations, bound to the map they were taught on.

A taught pose is only meaningful in the map frame it was captured in, so the
file records the hash of the serialized map and refuses to hand out poses when
that hash no longer matches. Three binding states:

  BOUND     hash matches the map on disk  -> poses are usable
  STALE     hash differs, or was never recorded -> poses are withheld and the
            robot asks to be taught again («Моя карта змінилася...»)
  VOLATILE  no map has been saved yet -> teaching still works (useful while
            mapping) but nothing survives a restart, because there is no frame
            to anchor to. Honest, and it keeps the demo workflow
            "drive -> teach -> save map" possible via rebind().

The docs assume a saved map exists. This repo has none and slam runs in mapping
mode, so the VOLATILE state and the `active_map` pointer are what make `map_id`
and `map_sha256` defined before the first save.
"""

import hashlib
import os
import tempfile
from datetime import datetime, timezone

import yaml

from courier_memory.uk_text import stem_key

SCHEMA_VERSION = 1
ACTIVE_MAP_POINTER = 'active_map'
LOCATIONS_FILE = 'locations.yaml'

# Hash the serialized posegraph when it exists, else the occupancy image. Which
# one was used is recorded, so a slam_toolbox format change is diagnosable
# instead of silently invalidating every taught location.
HASH_CANDIDATES = ('.posegraph', '.pgm')

BOUND = 'bound'
STALE = 'stale'
VOLATILE = 'volatile'


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(65536), b''):
            h.update(chunk)
    return h.hexdigest()


def resolve_map(maps_root):
    """Return (map_id, hash_source_basename, sha256) for the active map.

    Any of the three may be '' when no map has been saved yet.
    """
    pointer = os.path.join(maps_root, ACTIVE_MAP_POINTER)
    if not os.path.isfile(pointer):
        return '', '', ''
    with open(pointer, encoding='utf-8') as f:
        map_id = f.read().strip()
    if not map_id:
        return '', '', ''
    for ext in HASH_CANDIDATES:
        candidate = os.path.join(maps_root, map_id, map_id + ext)
        if os.path.isfile(candidate):
            return map_id, os.path.basename(candidate), sha256_of(candidate)
    return map_id, '', ''


def atomic_write_yaml(path, payload):
    """Write YAML so the file is never observed half-written.

    Temp file in the SAME directory (os.replace is only atomic within a
    filesystem), fsync the file, then rename. The directory fsync that would
    normally follow is attempted but tolerated to fail: /maps is a Docker
    Desktop bind mount on macOS (VirtioFS), where fsync on a directory handle
    can return EINVAL.
    """
    directory = os.path.dirname(path) or '.'
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=directory, prefix='.locations-', suffix='.tmp')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            yaml.safe_dump(payload, f, allow_unicode=True, sort_keys=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise
    try:
        dir_fd = os.open(directory, os.O_RDONLY)
        try:
            os.fsync(dir_fd)
        finally:
            os.close(dir_fd)
    except OSError:
        pass  # VirtioFS bind mount; the rename itself is still atomic


class LocationStore:
    """Taught locations for one map, with their binding state."""

    def __init__(self, maps_root):
        self.maps_root = maps_root
        self.map_id = ''
        self.hash_source = ''
        self.map_sha256 = ''
        self.state = VOLATILE
        self.locations = {}   # name -> entry dict
        self.load()

    # -- paths ---------------------------------------------------------------

    def path(self):
        if not self.map_id:
            return ''
        return os.path.join(self.maps_root, self.map_id, LOCATIONS_FILE)

    # -- lifecycle -----------------------------------------------------------

    def load(self):
        self.map_id, self.hash_source, self.map_sha256 = resolve_map(self.maps_root)
        self.locations = {}
        if not self.map_id:
            self.state = VOLATILE
            return
        path = self.path()
        if not os.path.isfile(path):
            self.state = BOUND if self.map_sha256 else VOLATILE
            return
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        stored_hash = data.get('map_sha256', '')
        for entry in data.get('locations', []):
            self.locations[entry['name']] = entry
        # An empty stored hash means the locations were taught while volatile;
        # they can never be trusted after a restart.
        if stored_hash and self.map_sha256 and stored_hash == self.map_sha256:
            self.state = BOUND
        else:
            self.state = STALE

    def save(self):
        if not self.map_id:
            return False  # volatile: nowhere coherent to write
        payload = {
            'schema_version': SCHEMA_VERSION,
            'map_id': self.map_id,
            'map_hash_source': self.hash_source,
            'map_sha256': self.map_sha256,
            'locations': list(self.locations.values()),
        }
        atomic_write_yaml(self.path(), payload)
        return True

    # -- operations ----------------------------------------------------------

    def entries(self):
        """(name, stem_key) pairs for the matcher."""
        return [(n, e.get('stem_key', stem_key(n))) for n, e in self.locations.items()]

    def remember(self, name, pose_xyz, quat_xyzw, raw_utterance='', overwrite=False):
        """Store a pose. Returns 'saved' | 'updated' | 'exists'."""
        key = stem_key(name)
        existing = None
        for stored_name, entry in self.locations.items():
            if entry.get('stem_key') == key:
                existing = stored_name
                break
        if existing is not None and not overwrite:
            return 'exists'
        if existing is not None:
            del self.locations[existing]
        self.locations[name] = {
            'name': name,
            'stem_key': key,
            'pose': {'x': float(pose_xyz[0]), 'y': float(pose_xyz[1]), 'z': float(pose_xyz[2])},
            # The taught yaw matters: the robot must face the same way at
            # handoff as it did when it was taught.
            'quaternion': {'x': float(quat_xyzw[0]), 'y': float(quat_xyzw[1]),
                           'z': float(quat_xyzw[2]), 'w': float(quat_xyzw[3])},
            'taught_at': datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
            'raw_utterance': raw_utterance,
            'aliases': [],
        }
        self.save()
        return 'updated' if existing is not None else 'saved'

    def forget(self, name):
        if name in self.locations:
            del self.locations[name]
            self.save()
            return True
        return False

    def rebind(self):
        """Re-anchor volatile locations onto a map that has just been saved.

        Without this the very first teaching session is always discarded, which
        makes the natural workflow (drive around, teach, then save the map)
        impossible.
        """
        self.map_id, self.hash_source, self.map_sha256 = resolve_map(self.maps_root)
        if not self.map_sha256:
            return 0
        self.state = BOUND
        self.save()
        return len(self.locations)
