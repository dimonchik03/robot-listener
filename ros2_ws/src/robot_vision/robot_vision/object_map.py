"""Object memory: detections fused into tracks in the map frame.

One ObjectMap per estimation mode (rgbd, rgb_lidar), fed with the same
detections, so the two arms of A3 differ only in how a box becomes a position.

- Association: a detection joins the nearest track within ASSOCIATE_M whose
  dominant detector label agrees, or within MERGE_M regardless of label (the
  detector may call one table a "dining table" from one side and a "bench"
  from another; it is still one object at one place).
- Evidence: per COCO label, summed over frames; the category comes from
  classes.category_evidence with the track's measured extent (rgbd only).
- Negative evidence (objects that were moved): when a track's position is in
  the camera's view, not hidden behind something nearer, and no detection
  matched it, it collects a miss; MAX_MISSES misses in a row delete it.
- A track is reported after MIN_OBSERVATIONS detections, or after one that
  scored at least STRONG_SCORE (a table seen once, clearly, while turning).
"""

import itertools
import math

import numpy as np

from robot_vision.classes import category_evidence
from robot_vision.projection import convex_hull, min_area_rect

ASSOCIATE_M = 0.50
MERGE_M = 0.25
MAX_POINTS = 600
MIN_OBSERVATIONS = 2
STRONG_SCORE = 0.60
MAX_MISSES = 3
MIN_EVIDENCE = 0.30


class Track:
    _ids = itertools.count(1)

    def __init__(self, label, score, estimate, stamp):
        self.id = 'obj%d' % next(Track._ids)
        self.labels = {}
        self.best_score = 0.0
        self.points = np.zeros((0, 2))
        self.heights = []
        self.observations = 0
        self.misses = 0
        self.first_seen = stamp
        self.last_seen = stamp
        self.has_extent = estimate.get('extent') is not None
        self.add(label, score, estimate, stamp)

    def add(self, label, score, estimate, stamp):
        self.labels[label] = self.labels.get(label, 0.0) + float(score)
        self.best_score = max(self.best_score, float(score))
        pts = np.asarray(estimate['points_xy'], dtype=float).reshape(-1, 2)
        self.points = np.vstack((self.points, pts))
        if len(self.points) > MAX_POINTS:
            # Keep a uniform subsample: old views stay represented.
            keep = np.linspace(0, len(self.points) - 1, MAX_POINTS).astype(int)
            self.points = self.points[keep]
        if estimate.get('height') is not None:
            self.heights.append(float(estimate['height']))
        self.observations += 1
        self.misses = 0
        self.last_seen = stamp

    @property
    def dominant_label(self):
        return max(self.labels.items(), key=lambda kv: kv[1])[0]

    @property
    def centre(self):
        if len(self.points) == 0:
            return (float('nan'), float('nan'))
        if not self.has_extent:
            c = self.points.mean(0)
            return (float(c[0]), float(c[1]))
        return min_area_rect(self.hull)[2]

    @property
    def hull(self):
        return convex_hull(self.points)

    @property
    def extent(self):
        if not self.has_extent or len(self.points) < 3:
            return None
        return min_area_rect(self.hull)[0]

    @property
    def height(self):
        return float(np.median(self.heights)) if self.heights else float('nan')

    def evidence(self):
        return category_evidence(self.labels, self.extent)

    def distance_to(self, xy):
        """Distance from a point to the track's points (its nearest point)."""
        if len(self.points) == 0:
            return float('inf')
        d = np.hypot(self.points[:, 0] - xy[0], self.points[:, 1] - xy[1])
        return float(d.min())


class ObjectMap:
    def __init__(self, source):
        self.source = source
        self.tracks = []

    def reset(self):
        self.tracks = []

    def update(self, detections, stamp, visible=None):
        """Fuse one frame.

        detections: [(label, score, estimate)] with estimate from projection.py.
        visible(track) -> bool: whether the track was in view and unoccluded in
        this frame (None: no negative evidence, e.g. the camera pose unknown).
        Returns the track ids that were updated.
        """
        matched = set()
        updated = []
        for label, score, est in detections:
            centre = est['centre']
            best, best_d = None, float('inf')
            for track in self.tracks:
                if track.id in matched and track.dominant_label == label:
                    continue
                d = min(math.hypot(track.centre[0] - centre[0], track.centre[1] - centre[1]),
                        track.distance_to(centre))
                same = track.dominant_label == label
                if (d <= MERGE_M or (same and d <= ASSOCIATE_M)) and d < best_d:
                    best, best_d = track, d
            if best is None:
                best = Track(label, score, est, stamp)
                self.tracks.append(best)
            else:
                best.add(label, score, est, stamp)
            matched.add(best.id)
            updated.append(best.id)
        if visible is not None:
            for track in list(self.tracks):
                if track.id in matched:
                    continue
                if visible(track):
                    track.misses += 1
                    if track.misses >= MAX_MISSES:
                        self.tracks.remove(track)
        return updated

    def query(self, category):
        """Confirmed tracks supporting `category`, strongest evidence first."""
        out = []
        for track in self.tracks:
            if track.observations < MIN_OBSERVATIONS and track.best_score < STRONG_SCORE:
                continue
            ev = track.evidence().get(category, 0.0)
            if ev >= MIN_EVIDENCE:
                out.append((ev, track))
        out.sort(key=lambda item: -item[0])
        return out
