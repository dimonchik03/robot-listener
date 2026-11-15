"""T3 success and reference path that respect walls: re-scoring of recorded episodes.

Found during t3_full2 (2026-11-15): the success zone «robot centre 0.10-0.60 m
from the edge of the right instance» (objects.object_success) was a plain
distance, so it reached through walls. The kitchen chair stands 0.12 m from the
kitchen wall:
- in t3_full1 the baseline's point for it was taught on the far side of that
  wall, in the next room, and V0 stopping there 0.58 m from the chair counted
  as a success;
- the reference path L_ref (A* to the nearest cell of the zone) stopped behind
  the same wall: 0.3-0.5 m from the north start instead of ~7 m through the
  door, so every variant that drove round through the door got SPL ~0.06.

The zone now also needs a clear line of sight from the robot to the nearest
point of the instance: no wall of apartment.sdf in between (the plan's
«вільна зона біля правильного екземпляра»). L_ref is recomputed for every
episode on a ground-truth grid (walls of apartment.sdf and the episode's own
furniture, inflated as before), so every run is scored the same way; the
recorded values stay in the records as *_recorded.
"""

import math

from medbot_sim import furniture
from robot_eval.metrics import spl_term
from robot_eval.objects import (OBJECT_SUCCESS_M, STRUCTURE, WALLS, chosen_instance,  # noqa: F401
                                line_of_sight, nearest_point, object_success,
                                segment_hits_box)
from robot_eval.planning import DEFAULT_INFLATE_M, OCCUPIED, OccGrid, blocked_mask, \
    shortest_to_region

GRID_RESOLUTION_M = 0.05
GRID_BOUNDS = (-3.2, 3.2, -2.7, 2.7)


def in_success_zone(px, py, footprint, pose):
    """(in the zone, distance to the edge): objects.object_success, walls respected."""
    return object_success((px, py), footprint, pose)


def gt_grid(boxes, structure=STRUCTURE, resolution=GRID_RESOLUTION_M, bounds=GRID_BOUNDS):
    """Ground-truth occupancy of the apartment: structure plus furniture boxes (world)."""
    bx0, bx1, by0, by1 = bounds
    width = int(math.ceil((bx1 - bx0) / resolution))
    height = int(math.ceil((by1 - by0) / resolution))
    data = [0] * (width * height)
    half = resolution * 0.5
    for row in range(height):
        y = by0 + (row + 0.5) * resolution
        for col in range(width):
            x = bx0 + (col + 0.5) * resolution
            hit = any(x0 - half <= x <= x1 + half and y0 - half <= y <= y1 + half
                      for x0, x1, y0, y1 in structure)
            if not hit:
                hit = any(furniture.signed_distance(x, y, fp, pose) <= half
                          for fp, pose in boxes)
            if hit:
                data[row * width + col] = OCCUPIED
    return OccGrid(data, width, height, resolution, bx0, by0)


def reference_length(start_xy, target_box, other_boxes, inflate_m=DEFAULT_INFLATE_M):
    """L_ref on the ground-truth grid to the nearest cell of the walled-in success zone."""
    fp, pose = target_box
    grid = gt_grid([target_box] + list(other_boxes))
    blocked = blocked_mask(grid, inflate_m)
    cx, cy = furniture.centre(fp, pose)
    reach = furniture.bounding_radius(fp)

    def in_region(x, y):
        return in_success_zone(x, y, fp, pose)[0]

    def heuristic(x, y):
        return max(0.0, math.hypot(x - cx, y - cy) - reach - OBJECT_SUCCESS_M)

    if in_region(*start_xy):
        return 0.0
    length, _path = shortest_to_region(grid, start_xy, in_region, heuristic, blocked)
    return length


def episode_boxes(layout, record):
    return {name: (furniture.instance_footprint(layout, name), tuple(pose))
            for name, pose in record['furniture_gt'].items()}


def rescore(record, layout, reference_cache=None):
    """Corrected T3 metrics of one recorded episode (dict of the fields to replace).

    reference_cache: optional dict; L_ref depends only on the start, the layout
    and the target, which every variant of a block shares.
    """
    boxes = episode_boxes(layout, record)
    target = record['target']
    fp, pose = boxes[target]
    end = record['robot_end_gt'][:2]
    zone, edge = in_success_zone(end[0], end[1], fp, pose)
    collision = bool(record.get('collision'))
    success = zone and not collision
    nearest, _d = chosen_instance(end, boxes)
    start = tuple(round(v, 2) for v in record['robot_start_gt'][:2])
    key = (start, target, tuple(sorted((n, tuple(round(v, 3) for v in p))
                                       for n, p in record['furniture_gt'].items())))
    if reference_cache is not None and key in reference_cache:
        l_ref = reference_cache[key]
    else:
        l_ref = reference_length(start, boxes[target],
                                 [b for n, b in boxes.items() if n != target])
        if reference_cache is not None:
            reference_cache[key] = l_ref
    return {
        'success': success,
        'success_at_1': success and record.get('n_utterances') == 1,
        'false_arrival': record.get('final_state') == 'ARRIVED' and not success,
        'correct_instance': (nearest == target and edge <= 1.0
                             and line_of_sight(end[0], end[1], fp, pose)),
        'reference_length_m': l_ref,
        'spl': spl_term(success, l_ref, record.get('path_length_m') or 0.0),
        'line_of_sight': line_of_sight(end[0], end[1], fp, pose),
    }


RESCORED_FIELDS = ('success', 'success_at_1', 'false_arrival', 'correct_instance',
                   'reference_length_m', 'spl')


def rescore_all(episodes, layout):
    """Episodes with the corrected fields; the recorded ones kept as <field>_recorded.

    Returns (episodes, changes): changes lists the episodes whose success or
    correct instance changed, for the report.
    """
    cache = {}
    out, changes = [], []
    for e in episodes:
        if e.get('task') != 'T3' or e.get('skipped'):
            out.append(e)
            continue
        new = rescore(e, layout, cache)
        e2 = dict(e)
        for k in RESCORED_FIELDS:
            e2[k + '_recorded'] = e.get(k)
            e2[k] = new[k]
        e2['line_of_sight'] = new['line_of_sight']
        if new['success'] != bool(e.get('success')):
            changes.append((e['trial_id'], bool(e.get('success')), new['success']))
        out.append(e2)
    return out, changes


def rescore_markdown(episodes, changes):
    """A short note for the report: what the walls changed."""
    rows = [e for e in episodes if e.get('task') == 'T3' and not e.get('skipped')]
    if not rows:
        return ''
    deltas = [e['reference_length_m'] - e['reference_length_m_recorded'] for e in rows
              if e.get('reference_length_m') is not None
              and e.get('reference_length_m_recorded') is not None]
    big = sorted({e['scene_id'] + '|' + e['start_id'] for e in rows
                  if e.get('reference_length_m') is not None
                  and e.get('reference_length_m_recorded') is not None
                  and abs(e['reference_length_m'] - e['reference_length_m_recorded']) > 1.0})
    out = ['## Перерахунок з урахуванням стін\n',
           'Зона успіху вимагає ще й прямої видимості: між роботом і найближчою точкою '
           'правильного екземпляра немає стіни apartment.sdf. L_ref перераховано на сітці '
           'з ground truth (стіни й меблі епізоду). Записані значення — у полях *_recorded.\n']
    if changes:
        out.append('Змінився успіх: ' + ', '.join(
            '%s (%s → %s)' % (t, 'так' if a else 'ні', 'так' if b else 'ні')
            for t, a, b in changes) + '.')
    else:
        out.append('Успіх не змінився в жодному епізоді.')
    if deltas:
        ds = sorted(deltas)
        out.append('L_ref, новий мінус записаний: медіана %.2f м, від %.2f до %.2f м; '
                   'більше ніж на 1 м — %s.' % (ds[len(ds) // 2], ds[0], ds[-1],
                                                ', '.join(big) if big else 'ніде'))
    return '\n'.join(out) + '\n'
