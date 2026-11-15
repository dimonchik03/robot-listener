"""T3 "find the object": scenes, scoring and tables for the A3 comparison.

Variants (docs/baseline-comparison-plan.md, A3), all with the same detector,
the same search policy and the same navigation:
  V0      memory      objects only as taught points (the baseline B0);
  V1      rgb_lidar   detector box bearing + 2-D lidar range;
  V2      rgbd        detector box + depth (S*);
  ORACLE  oracle      ground-truth object poses (upper bound).

Success (fixed before the runs): the robot's centre ends within 0.6 m of the
edge of the CORRECT instance's footprint, never closer than 0.10 m to any
furniture footprint during the episode (the camera mast would hit a table
top), judged by Gazebo ground truth.
"""

import math

from medbot_sim import furniture
from robot_eval.metrics import bootstrap_ci, mean, median, percentile, wilson
from robot_eval.planning import (DEFAULT_INFLATE_M, OccGrid, blocked_mask,
                                 shortest_to_region)

OBJECT_SUCCESS_M = 0.60
OBJECT_COLLISION_M = 0.10
CORRECT_GOAL_M = 0.60

VARIANTS = {'V0': 'memory', 'V1': 'rgb_lidar', 'V2': 'rgbd', 'ORACLE': 'oracle'}
VARIANT_ORDER = ('V0', 'V1', 'V2', 'ORACLE')
VARIANT_LABELS = {
    'V0': 'V0 = B0 — збережена точка',
    'V1': 'V1 — RGB + лідар',
    'V2': 'V2 = S* — RGB-D',
    'ORACLE': 'Еталон (істинна поза)',
}
PAIRS = (('V0', 'V2'), ('V1', 'V2'), ('V2', 'ORACLE'))

# Gazebo world frame (gt_world): x, y, yaw in degrees.
STARTS = {
    'home': (-0.5, -1.8, 0.0),      # the spawn pose, living room
    'north': (0.35, 1.55, -90.0),   # in front of the bedroom, facing the living room
}
# Taught once per run on the default layout. Rooms are search viewpoints for
# every variant; object points are what the baseline drives to, taught where
# the oracle would park ("the baseline's points are taught correctly").
ROOMS = {
    'кухня': (2.05, -0.45, 90.0),
    'вітальня': (-0.6, -1.2, 180.0),
    'спальня': (-0.15, 1.35, 180.0),
}
OBJECT_POINTS = {
    'стіл': 'table_1',
    'диван': 'sofa_1',
    'крісло': 'armchair_1',
    'стілець на кухні': 'chair_1',
    'стілець у вітальні': 'chair_2',
}
# id, target instance, phrase, moved instances {name: (x, y, yaw_deg)}.
# "Moved" = after the places were taught: the baseline's point is stale.
SCENES = (
    ('table_in_place', 'table_1', 'Знайди стіл', {}),
    ('table_moved', 'table_1', 'Знайди стіл', {'table_1': (-1.4, -0.4, 0.0)}),
    ('sofa_in_place', 'sofa_1', 'Знайди диван', {}),
    ('armchair_in_place', 'armchair_1', 'Знайди крісло', {}),
    ('armchair_moved', 'armchair_1', 'Знайди крісло', {'armchair_1': (2.5, -1.75, 180.0)}),
    # Two identical chairs: only the room in the phrase tells them apart.
    ('chair_kitchen', 'chair_1', 'Знайди стілець на кухні', {}),
    ('chair_living', 'chair_2', 'Знайди стілець у вітальні', {}),
    ('chair_living_moved', 'chair_2', 'Знайди стілець у вітальні',
     {'chair_2': (-1.3, -0.7, 90.0)}),
)
# A person standing just inside the kitchen door, facing the living room: part
# of every T3 scene. It narrows the door to ~0.7 m, the same for every variant.
# In the first full series (t3_full1, 2026-11-15) the person model left by
# `make smoke` stood exactly here for the whole run; the runner now places it
# explicitly at every episode start and parks it while the harness drives.
BYSTANDER = ('person', 1.537, -1.800, math.pi)
BYSTANDER_PARK = (50.0, 50.0)
# Fixed structure of apartment.sdf (x0, x1, y0, y1), for layout checks.
STRUCTURE = (
    (-3.05, 3.05, 2.45, 2.55), (-3.05, 3.05, -2.55, -2.45),
    (2.95, 3.05, -2.55, 2.55), (-3.05, -2.95, -2.55, 2.55),
    (1.15, 1.25, -0.9, 2.55), (-3.0, -0.4, 0.55, 0.65),
    (-0.08, 0.48, -0.88, -0.32),   # mid_obstacle, 0.4 m box turned 0.3 rad (bounds)
)


def add_session(doc, plan, taught=None):
    """The run's scenarios.json after one more runner session: (doc, stack id).

    A series runs in sessions on fresh stacks (scripts/t3_series.sh). Every
    teaching opens a "stack" - its own SLAM map and taught places; a session
    with --skip-teach (taught=None) goes on with the last one. Earlier stacks
    are kept, and the runner tags every episode with its stack. doc: the run's
    scenarios.json so far ({} for a new run; t3_full1 had one top-level
    'taught' and its stacks written by hand); plan: this session's plan.
    """
    doc = dict(doc)
    stacks = {k: dict(v) for k, v in (doc.get('stacks') or {}).items()}
    if not stacks and doc.get('taught'):
        stacks['1'] = {k: doc[k] for k in ('taught', 'code_sha256', 'created_utc') if k in doc}
    if taught is None:
        stack_id = max(stacks, key=int) if stacks else '1'
        stacks.setdefault(stack_id, {'taught': None, 'code_sha256': plan.get('code_sha256'),
                                     'created_utc': plan.get('created_utc'),
                                     'note': 'places taught before this run'})
    else:
        stack_id = str(max((int(k) for k in stacks), default=0) + 1)
        stacks[stack_id] = {'taught': taught, 'code_sha256': plan.get('code_sha256'),
                            'created_utc': plan.get('created_utc')}
    if not doc:
        doc = dict(plan, taught=stacks[stack_id]['taught'])
    doc['stacks'] = stacks
    doc['sessions'] = list(doc.get('sessions') or []) + [{
        'stack': int(stack_id), 'created_utc': plan.get('created_utc'),
        'args': plan.get('args'), 'code_sha256': plan.get('code_sha256')}]
    return doc, stack_id


def scene_poses(layout, scene):
    """{instance: (x, y, yaw_rad)} of the furniture in a scene, world frame."""
    _sid, _target, _phrase, moved = scene
    out = {}
    for name, inst in layout['instances'].items():
        x, y, yaw = inst['pose']
        out[name] = (x, y, yaw)
    for name, (x, y, yaw_deg) in moved.items():
        out[name] = (x, y, math.radians(yaw_deg))
    return out


def layout_problems(layout, poses, clearance=0.05):
    """Overlaps of furniture with structure or with each other (empty = valid)."""
    problems = []
    boxes = {n: (furniture.instance_footprint(layout, n), p) for n, p in poses.items()}
    for name, (fp, pose) in boxes.items():
        for cx, cy in furniture.corners(fp, pose):
            for x0, x1, y0, y1 in STRUCTURE:
                if x0 - clearance <= cx <= x1 + clearance and y0 - clearance <= cy <= y1 + clearance:
                    problems.append('%s touches structure' % name)
    names = sorted(boxes)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            for cx, cy in furniture.corners(*boxes[a]):
                if furniture.signed_distance(cx, cy, *boxes[b]) < clearance:
                    problems.append('%s overlaps %s' % (a, b))
            for cx, cy in furniture.corners(*boxes[b]):
                if furniture.signed_distance(cx, cy, *boxes[a]) < clearance:
                    problems.append('%s overlaps %s' % (b, a))
    return sorted(set(problems))


# The walls of apartment.sdf: STRUCTURE without the 0.4 m mid_obstacle, which
# one sees over.
WALLS = tuple(STRUCTURE[:6])


def segment_hits_box(p, q, box):
    """Does the segment p-q touch the axis-aligned box (x0, x1, y0, y1)? (Liang-Barsky)"""
    x0, x1, y0, y1 = box
    t0, t1 = 0.0, 1.0
    dx, dy = q[0] - p[0], q[1] - p[1]
    for pp, qq in ((-dx, p[0] - x0), (dx, x1 - p[0]), (-dy, p[1] - y0), (dy, y1 - p[1])):
        if abs(pp) < 1e-12:
            if qq < 0.0:
                return False
            continue
        t = qq / pp
        if pp < 0.0:
            t0 = max(t0, t)
        else:
            t1 = min(t1, t)
        if t0 > t1:
            return False
    return True


def nearest_point(px, py, footprint, pose):
    """The point of the footprint (model-frame box at pose) nearest to (px, py)."""
    lx, ly = furniture.to_local(px, py, pose)
    x0, y0, x1, y1 = footprint
    return furniture.to_world(min(max(lx, x0), x1), min(max(ly, y0), y1), pose)


def line_of_sight(px, py, footprint, pose, walls=WALLS):
    """No wall between (px, py) and the nearest point of the footprint."""
    q = nearest_point(px, py, footprint, pose)
    return not any(segment_hits_box((px, py), q, w) for w in walls)


def object_success(robot_xy, footprint, pose, walls=WALLS):
    """(success_zone, distance_to_edge) for the final robot position.

    The zone: 0.10-0.60 m from the edge of the instance and a clear line of
    sight to its nearest point - no wall of apartment.sdf in between (walls are
    Gazebo world coordinates). Until t3_full2 it was the plain distance, which
    reached through the kitchen wall (robot_eval/object_rescore.py re-scores
    the runs recorded before).
    """
    d = furniture.signed_distance(robot_xy[0], robot_xy[1], footprint, pose)
    ok = (OBJECT_COLLISION_M <= d <= OBJECT_SUCCESS_M
          and line_of_sight(robot_xy[0], robot_xy[1], footprint, pose, walls))
    return ok, d


def closest_to_furniture(points, boxes):
    """Smallest signed distance of the trajectory to any footprint, with its name."""
    best = (float('inf'), None)
    for name, (fp, pose) in boxes.items():
        for x, y in points:
            d = furniture.signed_distance(x, y, fp, pose)
            if d < best[0]:
                best = (d, name)
    return best


def grid_with_furniture(grid, boxes_map):
    """Copy of an OccGrid with furniture footprints (map frame) marked occupied.

    The SLAM map deliberately has no furniture (it is semi-static, see
    medbot_sim/people_mask.py); the reference path must still go around it.
    """
    data = list(grid.data)
    for fp, pose in boxes_map:
        corners = furniture.corners(fp, pose)
        xs, ys = zip(*corners)
        c0 = grid.cell(min(xs), min(ys))
        c1 = grid.cell(max(xs), max(ys))
        if c0 is None or c1 is None:
            continue
        for row in range(c0[1], c1[1] + 1):
            for col in range(c0[0], c1[0] + 1):
                x, y = grid.center(col, row)
                if furniture.signed_distance(x, y, fp, pose) <= grid.resolution * 0.5:
                    data[row * grid.width + col] = 100
    return OccGrid(data, grid.width, grid.height, grid.resolution, grid.origin_x, grid.origin_y)


def object_reference(grid, start_xy, target_box, other_boxes, inflate_m=DEFAULT_INFLATE_M):
    """L_ref: start -> nearest cell of the success zone around the target.

    All boxes in the map frame as (footprint, pose).
    """
    full = grid_with_furniture(grid, [target_box] + list(other_boxes))
    blocked = blocked_mask(full, inflate_m)
    fp, pose = target_box
    cx, cy = furniture.centre(fp, pose)
    reach = furniture.bounding_radius(fp)

    def in_region(x, y):
        d = furniture.signed_distance(x, y, fp, pose)
        return OBJECT_COLLISION_M <= d <= OBJECT_SUCCESS_M

    def heuristic(x, y):
        return max(0.0, math.hypot(x - cx, y - cy) - reach - OBJECT_SUCCESS_M)

    if in_region(*start_xy):
        return 0.0, [tuple(start_xy)]
    return shortest_to_region(full, start_xy, in_region, heuristic, blocked)


def chosen_instance(goal_xy, boxes):
    """Footprint the robot's goal was set next to (nearest edge), or None."""
    if goal_xy is None:
        return None, float('inf')
    best = (None, float('inf'))
    for name, (fp, pose) in boxes.items():
        d = furniture.signed_distance(goal_xy[0], goal_xy[1], fp, pose)
        if d < best[1]:
            best = (name, d)
    return best


# -- tables ---------------------------------------------------------------------


def fmt_pct(k, n):
    if n == 0:
        return '—'
    p, lo, hi = wilson(k, n)
    return '%.0f %% [%.0f–%.0f]' % (100 * p, 100 * lo, 100 * hi)


def fmt_num(x, digits=2):
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return '—'
    return ('%.' + str(digits) + 'f') % x


def scored(episodes):
    return [e for e in episodes if not e.get('skipped') and e.get('task') == 'T3']


def summarize(rows):
    n = len(rows)
    spl = [e['spl'] for e in rows if e.get('spl') is not None]
    times = [e['time_to_arrival_s'] for e in rows
             if e.get('success') and e.get('time_to_arrival_s') is not None]
    return {
        'n': n,
        'success': sum(1 for e in rows if e.get('success')),
        'success_at_1': sum(1 for e in rows if e.get('success_at_1')),
        'correct_instance': sum(1 for e in rows if e.get('correct_instance')),
        'spl_mean': mean(spl), 'spl_ci': bootstrap_ci(spl, stat=mean)[1:] if spl else None,
        'time_median': median(times), 'time_p95': percentile(times, 95),
        'false_arrival': sum(1 for e in rows if e.get('false_arrival')),
        'collision': sum(1 for e in rows if e.get('collision')),
        'utterances_mean': mean([e.get('n_utterances', 0) for e in rows]),
        'search_legs_mean': mean([e.get('search_legs', 0) for e in rows]),
    }


def paired(episodes, a, b):
    from robot_eval.metrics import mcnemar_exact, wilcoxon_signed_rank
    index = {}
    for e in scored(episodes):
        if e['variant'] in (a, b):
            index.setdefault(e['block'], {})[e['variant']] = e
    pairs = [(v[a], v[b]) for v in index.values() if a in v and b in v]
    if not pairs:
        return None
    only_a = sum(1 for x, y in pairs if x.get('success') and not y.get('success'))
    only_b = sum(1 for x, y in pairs if y.get('success') and not x.get('success'))
    diffs = [y['spl'] - x['spl'] for x, y in pairs
             if x.get('spl') is not None and y.get('spl') is not None]
    n, _w, p = wilcoxon_signed_rank(diffs)
    return {'pairs': len(pairs), 'only_a': only_a, 'only_b': only_b,
            'p_mcnemar': mcnemar_exact(only_a, only_b),
            'spl_diff': mean(diffs), 'spl_ci': bootstrap_ci(diffs, stat=mean)[1:] if diffs else None,
            'p_wilcoxon': p}


def object_markdown(episodes):
    rows = scored(episodes)
    present = [v for v in VARIANT_ORDER if any(e['variant'] == v for e in rows)]
    out = ['## Таблиця А — T3 «знайди предмет», онлайн-епізоди\n',
           'Успіх = центр робота ≤ 0,6 м від краю **правильного** екземпляра, ніде '
           'ближче 0,10 м до меблів; за ground truth Gazebo. У дужках — 95 % Wilson.\n',
           '| Варіант | N | SR@1 | SR@3 | Правильний екземпляр | SPL | Час, с (медіана / p95) '
           '| Хибне «прибув» | Зіткнення | Пошукових ділянок / епізод |',
           '|---|---|---|---|---|---|---|---|---|---|']
    for v in present:
        s = summarize([e for e in rows if e['variant'] == v])
        spl = fmt_num(s['spl_mean'])
        if s['spl_ci']:
            spl += ' [%s–%s]' % (fmt_num(s['spl_ci'][0]), fmt_num(s['spl_ci'][1]))
        out.append('| %s | %d | %s | %s | %s | %s | %s / %s | %d | %d | %s |' % (
            VARIANT_LABELS[v], s['n'], fmt_pct(s['success_at_1'], s['n']),
            fmt_pct(s['success'], s['n']), fmt_pct(s['correct_instance'], s['n']), spl,
            fmt_num(s['time_median'], 1), fmt_num(s['time_p95'], 1), s['false_arrival'],
            s['collision'], fmt_num(s['search_legs_mean'], 1)))

    scenes = [sid for sid, *_ in SCENES if any(e['scene_id'] == sid for e in rows)]
    if scenes:
        out += ['\n### SR@3 за сценою\n',
                '| Сцена | ' + ' | '.join(VARIANT_LABELS[v] for v in present) + ' |',
                '|---|' + '---|' * len(present)]
        for sid in scenes:
            cells = []
            for v in present:
                group = [e for e in rows if e['variant'] == v and e['scene_id'] == sid]
                cells.append(fmt_pct(sum(1 for e in group if e.get('success')), len(group)))
            out.append('| %s | %s |' % (sid, ' | '.join(cells)))

    out += ['\n### Парні порівняння\n',
            '| Пара | Пар | SR@3: краще лише A / лише B, p (Мак-Немар) | ΔSPL (B − A) [95 %], p (Вілкоксон) |',
            '|---|---|---|---|']
    for a, b in PAIRS:
        res = paired(episodes, a, b)
        if not res:
            continue
        spl = fmt_num(res['spl_diff'])
        if res['spl_ci']:
            spl += ' [%s–%s]' % (fmt_num(res['spl_ci'][0]), fmt_num(res['spl_ci'][1]))
        out.append('| %s → %s | %d | %d / %d, p = %s | %s, p = %s |' % (
            a, b, res['pairs'], res['only_a'], res['only_b'], fmt_num(res['p_mcnemar'], 3),
            spl, fmt_num(res['p_wilcoxon'], 3)))
    return '\n'.join(out) + '\n'


# -- offline accuracy of the object position (A3, same detections) ---------------


def vision_rows(records):
    """Detections whose box shows a ground-truth instance of a fitting category.

    Each row pairs the two estimates made from the SAME box: the A3 accuracy
    comparison is paired by construction.
    """
    out = []
    for rec in records:
        for det in rec.get('detections', ()):
            truth = det.get('truth')
            if not truth or not truth.get('label_fits'):
                continue
            row = {'label': det['label'], 'score': det['score'], 'instance': truth['instance']}
            for mode in ('rgbd', 'rgb_lidar'):
                est = det.get(mode) or {}
                row[mode + '_ok'] = bool(est.get('ok')) and 'edge_m' in est
                if row[mode + '_ok']:
                    # Signed: negative = the estimate lies inside the true footprint.
                    row[mode + '_edge'] = est['edge_m']
                    row[mode + '_centre_error'] = est['centre_error_m']
            out.append(row)
    return out


def vision_markdown(rows):
    out = ['## Таблиця Г — точність положення об\'єкта (однакові детекції)\n',
           'Кожен бокс детектора, що показує справжній екземпляр відповідного класу, '
           'переводиться в точку двома способами. Частки рахуються від усіх таких '
           'детекцій: відсутня оцінка — теж невдача. «На об\'єкті» — не далі 0,25 м '
           'від контуру істинного екземпляра.\n',
           '| Спосіб | Детекцій | Оцінка є | Усередині контуру | На об\'єкті '
           '| Похибка центру, м (медіана / p95) |',
           '|---|---|---|---|---|---|']
    for mode, label in (('rgb_lidar', 'V1 — RGB + лідар'), ('rgbd', 'V2 — RGB-D')):
        n = len(rows)
        ok = [r for r in rows if r.get(mode + '_ok')]
        edges = [r[mode + '_edge'] for r in ok]
        centres = [r[mode + '_centre_error'] for r in ok]
        inside = sum(1 for d in edges if d <= 0.0)
        on = sum(1 for d in edges if d <= 0.25)
        out.append('| %s | %d | %s | %s | %s | %s / %s |' % (
            label, n, fmt_pct(len(ok), n), fmt_pct(inside, n), fmt_pct(on, n),
            fmt_num(median(centres)), fmt_num(percentile(centres, 95))))
    labels = sorted({r['label'] for r in rows})
    if len(labels) > 1:
        out += ['\n### «На об\'єкті» за класом детектора\n',
                '| Клас | Детекцій | V1 — RGB + лідар | V2 — RGB-D |', '|---|---|---|---|']
        for lab in labels:
            group = [r for r in rows if r['label'] == lab]
            cells = []
            for mode in ('rgb_lidar', 'rgbd'):
                on = sum(1 for r in group if r.get(mode + '_ok') and r[mode + '_edge'] <= 0.25)
                cells.append(fmt_pct(on, len(group)))
            out.append('| %s | %d | %s | %s |' % (lab, len(group), cells[0], cells[1]))
    return '\n'.join(out) + '\n'
