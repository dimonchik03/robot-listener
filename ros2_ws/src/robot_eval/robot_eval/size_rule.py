"""Post-hoc check of the chair / armchair size rule on a T3 run (same detections, offline).

robot_vision.classes tells a chair from an armchair by the LONG side of the
observed footprint (up to CHAIR_MAX_M = 0.60 m: chair). In t3_full1 depth
inflated the long side of the chairs - the kitchen chair stands 9 cm from the
table and merges with its edge - so V2 took the kitchen chair for an armchair
and never found it. In the logs the SHORT side kept them apart (chairs 0.43 /
0.48 m, armchair 0.69 m). What would the short-side rule, with the same 0.60 m
and nothing fitted to the run, have done?

1. Per detection (exact): every logged RGB-D extent of a box that shows a real
   instance of a fitting class, categorised by both rules.
2. Per decision (approximate): the RGB-D object map of every V2 episode is
   replayed frame by frame from the vision log and queried the way the approach
   manager queries it; the first object each rule would have driven to is
   attributed to the nearest ground-truth footprint. The log keeps each
   detection's hull and point count, not its points: the replay spreads that
   many points over the hull and lets Track.add thin them as the node did. No
   negative evidence (the depth images are not logged; in T3 nothing moves
   during an episode). The check of the replay itself: under the long rule it
   must reproduce the live decisions.

Post-hoc and exploratory: S* keeps the long-side rule in every series, and a
different rule would have to be judged on new episodes.
"""

import math

import numpy as np

from medbot_sim import furniture
from robot_eval.metrics import median
from robot_eval.objects import chosen_instance, fmt_pct
from robot_vision import classes
from robot_vision import object_map as om
from robot_vision.projection import min_area_rect

RULES = ('long', 'short')
# The manager's choice among the found objects: QUALIFIER_RADIUS_M and
# EVIDENCE_SHARE of robot_approach/scripts/approach_manager.py (a test keeps them equal).
QUALIFIER_RADIUS_M = 2.5
EVIDENCE_SHARE = 0.5
TARGET_CATEGORY = {'стіл': 'table', 'диван': 'sofa', 'крісло': 'armchair', 'стілець': 'chair'}
# approach_manager.place_matching: «стілець на кухні» -> the taught room «кухня».
QUALIFIER_ROOM = {'на кухні': 'кухня', 'у вітальні': 'вітальня'}
SEED = 20261115


def weights_short(label, long_side, short_side):
    """classes.category_weights, but a chair-like object is an armchair when its
    SHORT side exceeds CHAIR_MAX_M (same constant; the sofa test stays on the long side)."""
    if long_side is None or short_side is None:
        return classes.category_weights(label, None)
    if label not in ('chair', 'couch') or long_side >= classes.SOFA_MIN_M:
        return classes.category_weights(label, long_side)
    if short_side > classes.CHAIR_MAX_M:
        return [('armchair', 1.0)]
    return [('chair', 1.0)] if label == 'chair' else [('armchair', classes.AMBIGUOUS_WEIGHT)]


def rule_weights(rule, label, long_side, short_side):
    if rule == 'long':
        return classes.category_weights(label, long_side)
    return weights_short(label, long_side, short_side)


def top_category(weights):
    return max(weights, key=lambda cw: cw[1])[0] if weights else None


def true_sides(layout, instance):
    """(long, short) of the instance's real footprint, metres."""
    x0, y0, x1, y1 = furniture.instance_footprint(layout, instance)
    return max(x1 - x0, y1 - y0), min(x1 - x0, y1 - y0)


# -- 1. per detection (exact) -------------------------------------------------------


def detection_rows(frames):
    """Boxes that show a real instance of a fitting class and carry an RGB-D extent."""
    out = []
    for frame in frames:
        for det in frame.get('detections', ()):
            truth = det.get('truth') or {}
            est = det.get('rgbd') or {}
            if not (truth.get('instance') and truth.get('label_fits') and est.get('extent')):
                continue
            long_side, short_side = est['extent']
            row = {'instance': truth['instance'], 'category': truth['category'],
                   'label': det['label'], 'long_m': long_side, 'short_m': short_side}
            for rule in RULES:
                row['ok_' + rule] = top_category(
                    rule_weights(rule, det['label'], long_side, short_side)) == truth['category']
            out.append(row)
    return out


def detection_markdown(rows, layout):
    out = ['## Правило розміру: окремі детекції (post-hoc)\n',
           'Кожен бокс детектора, що показує справжній екземпляр відповідного класу, з '
           'виміряним RGB-D розміром контуру; частка детекцій, яким правило дає правильну '
           'категорію. Чинне правило S* ділить стілець і крісло за довгою стороною, '
           'перевіряється коротка з тим самим порогом %.2f м.\n' % classes.CHAIR_MAX_M,
           '| Екземпляр | Клас детектора | Детекцій | Справжній розмір, м '
           '| Виміряно (медіана), м | Довга сторона (S*) | Коротка сторона |',
           '|---|---|---|---|---|---|---|']
    groups = {}
    for row in rows:
        groups.setdefault((row['instance'], row['label']), []).append(row)
    for (instance, label), group in sorted(groups.items()):
        true_long, true_short = true_sides(layout, instance)
        n = len(group)
        out.append('| %s | %s | %d | %.2f × %.2f | %.2f × %.2f | %s | %s |' % (
            instance, label, n, true_long, true_short,
            median([r['long_m'] for r in group]), median([r['short_m'] for r in group]),
            fmt_pct(sum(1 for r in group if r['ok_long']), n),
            fmt_pct(sum(1 for r in group if r['ok_short']), n)))
    return '\n'.join(out) + '\n'


# -- 2. per decision (approximate replay) ---------------------------------------------


def hull_points(hull, n, rng):
    """n points spread uniformly over a convex polygon, in random order."""
    hull = np.asarray(hull, dtype=float).reshape(-1, 2)
    if len(hull) < 3 or n < 3:
        return hull
    c = hull.mean(0)
    p, q = hull, np.roll(hull, -1, axis=0)
    area = np.abs((p[:, 0] - c[0]) * (q[:, 1] - c[1]) - (p[:, 1] - c[1]) * (q[:, 0] - c[0]))
    if area.sum() <= 0.0:
        return hull
    k = rng.choice(len(hull), size=n, p=area / area.sum())
    a, b = rng.random(n), rng.random(n)
    flip = a + b > 1.0
    a[flip], b[flip] = 1.0 - a[flip], 1.0 - b[flip]
    return c + a[:, None] * (p[k] - c) + b[:, None] * (q[k] - c)


def track_sides(track):
    if not track.has_extent or len(track.points) < 3:
        return None, None
    long_side, short_side, _centre = min_area_rect(track.hull)
    return long_side, short_side


def track_evidence(track, rule):
    long_side, short_side = track_sides(track)
    out = {}
    for label, score in track.labels.items():
        for category, weight in rule_weights(rule, label, long_side, short_side):
            out[category] = out.get(category, 0.0) + weight * score
    return out


def query(object_map, category, rule):
    """ObjectMap.query with the evidence of `rule`: [(evidence, track)], strongest first."""
    found = []
    for track in object_map.tracks:
        if track.observations < om.MIN_OBSERVATIONS and track.best_score < om.STRONG_SCORE:
            continue
        evidence = track_evidence(track, rule).get(category, 0.0)
        if evidence >= om.MIN_EVIDENCE:
            found.append((evidence, track))
    found.sort(key=lambda item: -item[0])
    return found


def choose(found, region_xy, robot_xy):
    """approach_manager.choose_object on (evidence, track) pairs; None = keep searching."""
    near = [(ev, t) for ev, t in found if region_xy is None or math.hypot(
        t.centre[0] - region_xy[0], t.centre[1] - region_xy[1]) <= QUALIFIER_RADIUS_M]
    if not near:
        return None
    best = max(ev for ev, _t in near)
    strong = [t for ev, t in near if ev >= EVIDENCE_SHARE * best]
    return min(strong, key=lambda t: math.hypot(t.centre[0] - robot_xy[0],
                                                t.centre[1] - robot_xy[1]))


def map_to_world(offset, x, y):
    """Map-frame point -> Gazebo world; offset (tx, ty, yaw): map = R(yaw) world + t."""
    tx, ty, a = offset
    c, s = math.cos(a), math.sin(a)
    dx, dy = x - tx, y - ty
    return c * dx + s * dy, -s * dx + c * dy


def episode_boxes(layout, record):
    return {name: (furniture.instance_footprint(layout, name), tuple(pose))
            for name, pose in record['furniture_gt'].items()}


def target_of(record, taught):
    """(category, region centre in the map or None) the manager searched for."""
    phrase = record['phrase']
    category = TARGET_CATEGORY[phrase.split()[1]]
    room = next((r for q, r in QUALIFIER_ROOM.items() if q in phrase), None)
    return category, (tuple(taught[room][:2]) if room else None)


def live_decision(record):
    """The live manager's first object goal: {'t', 'instance'} or None (never chose one)."""
    events = record.get('events') or []
    for event in events:
        if event['kind'] == 'navigating' and event['reason'] == 'goal_accepted':
            return {'t': event['sim'] - events[0]['sim'], 'instance': record.get('goal_instance')}
    return None


def replay_episode(frames, record, layout, taught, seed=SEED):
    """{rule: first object that rule would have driven to, or None}."""
    rng = np.random.default_rng(seed)
    category, region = target_of(record, taught)
    boxes = episode_boxes(layout, record)
    events = record.get('events') or []
    t0 = events[0]['sim'] if events else (frames[0]['t'] if frames else 0.0)
    object_map = om.ObjectMap('rgbd')
    first = {rule: None for rule in RULES}
    for frame in frames:
        if 'detections' not in frame:
            continue
        dets = []
        for det in frame['detections']:
            est = det.get('rgbd') or {}
            if not est.get('ok') or not est.get('hull'):
                continue
            dets.append((det['label'], det['score'], {
                'centre': est['centre'],
                'points_xy': hull_points(est['hull'], int(est.get('n') or 0), rng),
                'extent': est.get('extent'), 'height': est.get('height')}))
        object_map.update(dets, frame['t'])
        for rule in RULES:
            if first[rule] is not None:
                continue
            pick = choose(query(object_map, category, rule), region, frame['camera'][:2])
            if pick is None:
                continue
            instance, edge = chosen_instance(map_to_world(record['offset'], *pick.centre), boxes)
            long_side, short_side = track_sides(pick)
            first[rule] = {'t': frame['t'] - t0, 'instance': instance, 'edge_m': edge,
                           'long_m': long_side, 'short_m': short_side}
        if all(first.values()):
            break
    return first


def verdict(target, long_pick, short_pick):
    """What the short side changes in one episode, from the first decisions."""
    a = (long_pick or {}).get('instance')
    b = (short_pick or {}).get('instance')
    if a == b:
        return 'same'
    if b == target:
        return 'fixes'
    if a == target:
        return 'breaks'
    return 'avoids' if b is None else 'other'


VERDICT_TEXT = {'same': '—', 'fixes': 'виправляє', 'breaks': 'ламає',
                'avoids': 'знімає хибний вибір, далі невідомо', 'other': 'інший хибний вибір',
                'mismatch': 'відтворення розійшлося з живим — не рахується'}


def episode_verdict(result):
    """verdict() only where the long-rule replay reproduces the live decision.

    Elsewhere the replayed map already differs from what the robot had, and
    comparing the two rules there says nothing about the live robot.
    """
    live = (result['live'] or {}).get('instance')
    if live != (result['long'] or {}).get('instance'):
        return 'mismatch'
    return verdict(result['target'], result['long'], result['short'])


def replay_markdown(results):
    """results: [{'trial_id', 'target', 'success', 'live', 'long', 'short'}]."""
    def cell(pick):
        if pick is None:
            return 'нічого'
        text = '%s, %.0f с' % (pick['instance'], pick['t'])
        if pick.get('long_m') is not None:
            text += ' (%.2f × %.2f м)' % (pick['long_m'], pick['short_m'])
        return text

    agree = sum(1 for r in results
                if (r['live'] or {}).get('instance') == (r['long'] or {}).get('instance'))
    out = ['## Правило розміру: перші рішення V2, відтворені з журналу (post-hoc)\n',
           'Карта об\'єктів RGB-D кожного епізоду V2 відтворюється кадр за кадром із журналу '
           'детектора й опитується так, як її опитує менеджер (кімната з фрази, частка '
           'свідчень %.1f, найближчий до робота). Перше рішення кожного правила приписано '
           'найближчому справжньому контуру. Наближення: у журналі є лише контур і кількість '
           'точок кожної детекції, а не самі точки; негативних свідчень немає.\n' % EVIDENCE_SHARE,
           'Відтворення за чинним правилом повторює **%d з %d** живих рішень (той самий '
           'предмет або «нічого»).\n' % (agree, len(results)),
           '| Епізод V2 | Ціль | Успіх наживо | Наживо | Відтворення: довга сторона (S*) '
           '| Відтворення: коротка сторона | Що змінює коротка |',
           '|---|---|---|---|---|---|---|']
    for r in results:
        out.append('| %s | %s | %s | %s | %s | %s | %s |' % (
            r['trial_id'], r['target'], 'так' if r['success'] else 'ні', cell(r['live']),
            cell(r['long']), cell(r['short']), VERDICT_TEXT[episode_verdict(r)]))
    counts = {}
    for r in results:
        v = episode_verdict(r)
        counts[v] = counts.get(v, 0) + 1
    n = len(results) - counts.get('mismatch', 0)
    out.append('\nСеред %d епізодів, де відтворення повторює живе рішення, коротка сторона '
               'змінює перше рішення в %d: виправляє %d, ламає %d, знімає хибний вибір без '
               'відомого продовження %d, інший хибний вибір %d.' % (
                   n, n - counts.get('same', 0), counts.get('fixes', 0),
                   counts.get('breaks', 0), counts.get('avoids', 0), counts.get('other', 0)))
    return '\n'.join(out) + '\n'
