"""Tables for the thesis: system-level comparison and the offline ladder.

Every table states N and keeps failures in the denominator
(docs/baseline-comparison-plan.md, sections 7-9).
"""

import json
import math
from collections import OrderedDict

from robot_eval.metrics import (bootstrap_ci, mcnemar_exact, mean, median,
                                percentile, wilcoxon_signed_rank, wilson)
from robot_eval.replay import RUNGS, summarize_rows

VARIANT_ORDER = ('B0', 'A20', 'A22', 'S', 'ORACLE')
VARIANT_LABELS = {
    'B0': 'B0 — без покращень',
    'A20': 'A2.0 — лише пеленг',
    'A22': 'A2.2 — пеленг за фразу + 1 скан',
    'S': 'S* — наша система',
    'ORACLE': 'Еталон (істинна ціль)',
}
PAIRS = (('B0', 'S'), ('A22', 'S'), ('S', 'ORACLE'), ('B0', 'ORACLE'))


def load_jsonl(path):
    rows = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def scored(episodes):
    """Episodes that ran; placement skips are reported, never scored."""
    return [e for e in episodes if not e.get('skipped')]


def fmt_pct(k, n):
    if n == 0:
        return '—'
    p, lo, hi = wilson(k, n)
    return '%.0f %% [%.0f–%.0f]' % (100 * p, 100 * lo, 100 * hi)


def fmt_num(x, digits=2, unit=''):
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return '—'
    return ('%.' + str(digits) + 'f%s') % (x, unit)


def fmt_p(p):
    """'= 0.021' or '< 0.001', to follow a 'p'."""
    if p is None or (isinstance(p, float) and not math.isfinite(p)):
        return '—'
    return '< 0.001' if p < 0.001 else '= %.3f' % p


def variant_rows(episodes, variant):
    return [e for e in scored(episodes) if e['variant'] == variant]


def summarize_variant(rows):
    n = len(rows)
    s3 = sum(1 for e in rows if e.get('success'))
    s1 = sum(1 for e in rows if e.get('success_at_1'))
    spl = [e['spl'] for e in rows if e.get('spl') is not None]
    times = [e['time_to_arrival_s'] for e in rows
             if e.get('success') and e.get('time_to_arrival_s') is not None]
    return {
        'n': n, 'success': s3, 'success_at_1': s1,
        'spl_mean': mean(spl), 'spl_ci': bootstrap_ci(spl, stat=mean)[1:] if spl else None,
        'spl_n': len(spl),
        'time_median': median(times), 'time_p95': percentile(times, 95),
        'utterances_mean': mean([e.get('n_utterances', 0) for e in rows]),
        'false_arrival': sum(1 for e in rows if e.get('false_arrival')),
        # In the zone by ground truth, but the robot never said it arrived (e.g.
        # Nav2 gave up on the last centimetres and the user cancelled): a success
        # by the plan's criterion, counted apart as the mirror of false_arrival.
        'silent_success': sum(1 for e in rows
                              if e.get('success') and e.get('final_state') != 'ARRIVED'),
        'collision': sum(1 for e in rows if e.get('collision')),
        'path_mean': mean([e.get('path_length_m') for e in rows]),
    }


def paired(episodes, a, b):
    """Pairs by block (scenario, repeat, noise level): McNemar on success,
    Wilcoxon on SPL and on time-to-arrival of jointly successful pairs."""
    index = {}
    for e in scored(episodes):
        if e['variant'] in (a, b):
            key = e.get('block') or (e['scenario_id'], e['repeat'])
            index.setdefault(key, {})[e['variant']] = e
    pairs = [(v[a], v[b]) for v in index.values() if a in v and b in v]
    if not pairs:
        return None
    out = {'pairs': len(pairs)}
    for key, field in (('sr3', 'success'), ('sr1', 'success_at_1'),
                       ('false_arrival', 'false_arrival')):
        only_a = sum(1 for x, y in pairs if x.get(field) and not y.get(field))
        only_b = sum(1 for x, y in pairs if y.get(field) and not x.get(field))
        out[key] = {'only_' + a: only_a, 'only_' + b: only_b,
                    'p': mcnemar_exact(only_a, only_b)}
    diffs = [y['spl'] - x['spl'] for x, y in pairs
             if x.get('spl') is not None and y.get('spl') is not None]
    n, w, p = wilcoxon_signed_rank(diffs)
    out['spl'] = {'n': len(diffs), 'n_nonzero': n, 'mean_diff': mean(diffs),
                  'ci': bootstrap_ci(diffs, stat=mean)[1:] if diffs else None, 'p': p}
    tdiffs = [y['time_to_arrival_s'] - x['time_to_arrival_s'] for x, y in pairs
              if x.get('success') and y.get('success')
              and x.get('time_to_arrival_s') is not None
              and y.get('time_to_arrival_s') is not None]
    n, w, p = wilcoxon_signed_rank(tdiffs)
    out['time'] = {'n': len(tdiffs), 'median_diff': median(tdiffs),
                   'ci': bootstrap_ci(tdiffs)[1:] if tdiffs else None, 'p': p}
    return out


def system_markdown(episodes):
    present = [v for v in VARIANT_ORDER if variant_rows(episodes, v)]
    lines = []
    skipped = [e for e in episodes if e.get('skipped')]
    lines.append('## Таблиця А — «до мене», онлайн-епізоди\n')
    lines.append('Успіх = зупинка 0,3–0,9 м від істинного центру людини, обличчям ±30°, '
                 'без зіткнень; рахується за ground truth Gazebo, а не за звітом робота. '
                 'У квадратних дужках — 95 % інтервал Wilson. «Хибне «прибув»» — робот '
                 'заявив прибуття поза зоною успіху; «успіх без «прибув»» — навпаки, робот '
                 'у зоні, але прибуття не заявив (Nav2 не пройшов останні сантиметри, '
                 'користувач скасував задачу).\n')
    lines.append('| Варіант | N | SR@1 | SR@3 | SPL | Час, с (медіана / p95) | Фраз / епізод | Хибне «прибув» | Успіх без «прибув» | Зіткнення |')
    lines.append('|---|---|---|---|---|---|---|---|---|---|')
    for v in present:
        s = summarize_variant(variant_rows(episodes, v))
        spl = fmt_num(s['spl_mean'])
        if s['spl_ci']:
            spl += ' [%s–%s]' % (fmt_num(s['spl_ci'][0]), fmt_num(s['spl_ci'][1]))
        lines.append('| %s | %d | %s | %s | %s | %s / %s | %s | %d | %d | %d |' % (
            VARIANT_LABELS.get(v, v), s['n'], fmt_pct(s['success_at_1'], s['n']),
            fmt_pct(s['success'], s['n']), spl, fmt_num(s['time_median'], 1),
            fmt_num(s['time_p95'], 1), fmt_num(s['utterances_mean'], 2),
            s['false_arrival'], s['silent_success'], s['collision']))
    if skipped:
        reasons = {}
        for e in skipped:
            key = e.get('skip_reason') or 'unknown'
            reasons[key] = reasons.get(key, 0) + 1
        lines.append('\nНе відбулися й не входять у знаменник (немає результату, лише збій '
                     'обслуговування): %s.' % ', '.join(
                         '%s — %d' % (k, n) for k, n in sorted(reasons.items())))

    distances = sorted({e['distance'] for e in scored(episodes)})
    if len(distances) > 1:
        lines.append('\n### SR@3 і SPL за відстанню до людини\n')
        lines.append('Опорний шлях на 1 м — лише ~0,1 м до краю зони успіху, тож SPL там '
                     'здебільшого показує, де саме кожен метод зупиняється, а не обхід.\n')
        lines.append('| Варіант | ' + ' | '.join('SR@3, %.1f м' % d for d in distances)
                     + ' | ' + ' | '.join('SPL, %.1f м' % d for d in distances) + ' |')
        lines.append('|---|' + '---|' * (2 * len(distances)))
        for v in present:
            cells, spls = [], []
            for d in distances:
                rows = [e for e in variant_rows(episodes, v) if e['distance'] == d]
                cells.append(fmt_pct(sum(1 for e in rows if e.get('success')), len(rows)))
                spls.append(fmt_num(mean([e.get('spl') for e in rows])))
            lines.append('| %s | %s | %s |' % (VARIANT_LABELS.get(v, v), ' | '.join(cells),
                                               ' | '.join(spls)))

    lines.append('\n### Парні порівняння\n')
    lines.append('«Лише A / лише B» — у скількох парах результат мав лише один варіант '
                 '(для хибного «прибув» — менше означає краще). Час — лише пари, де обидва '
                 'дійшли.\n')
    lines.append('| Пара | Пар | SR@3: лише A / лише B, p (Мак-Немар) | SR@1: лише A / лише B, p | Хибне «прибув»: лише A / лише B, p | ΔSPL (B − A) [95 %], p (Вілкоксон) | ΔЧас (B − A), с, p |')
    lines.append('|---|---|---|---|---|---|---|')
    for a, b in PAIRS:
        res = paired(episodes, a, b)
        if not res:
            continue
        sr3, sr1, fa = res['sr3'], res['sr1'], res['false_arrival']
        spl, t = res['spl'], res['time']
        spl_txt = fmt_num(spl['mean_diff'])
        if spl['ci']:
            spl_txt += ' [%s–%s]' % (fmt_num(spl['ci'][0]), fmt_num(spl['ci'][1]))
        lines.append('| %s → %s | %d | %d / %d, p %s | %d / %d, p %s | %d / %d, p %s '
                     '| %s, p %s | %s, p %s |' % (
                         a, b, res['pairs'],
                         sr3['only_' + a], sr3['only_' + b], fmt_p(sr3['p']),
                         sr1['only_' + a], sr1['only_' + b], fmt_p(sr1['p']),
                         fa['only_' + a], fa['only_' + b], fmt_p(fa['p']),
                         spl_txt, fmt_p(spl['p']),
                         fmt_num(t['median_diff'], 1), fmt_p(t['p'])))
    return '\n'.join(lines) + '\n'


def ladder_markdown(rows):
    lines = ['## Драбина A2 — офлайн-повтор на однакових входах\n',
             'Кожна сходинка рахується на тих самих записаних кадрах DoA і сканах. '
             '«Правильна ціль» — оцінка ближче 0,5 м до істинного центру людини; '
             '«хибна» — робот поїхав би до іншого об\'єкта.\n',
             '| Сходинка | N | Рішення (їде) | Перепитує | Правильна ціль | Хибна ціль | Ціль у зоні успіху | Похибка пеленга, ° (медіана / p95) | Похибка позиції, м (медіана / p95) |',
             '|---|---|---|---|---|---|---|---|---|']
    for rung, _b, _g in RUNGS:
        group = [r for r in rows if r['rung'] == rung]
        if not group:
            continue
        s = summarize_rows(group)
        lines.append('| %s | %d | %s | %s | %s | %s | %s | %s / %s | %s / %s |' % (
            rung, s['n'], fmt_pct(s['commit'], s['n']), fmt_pct(s['ask'], s['n']),
            fmt_pct(s['correct_commit'], s['n']), fmt_pct(s['wrong_commit'], s['n']),
            fmt_pct(s['goal_in_zone'], s['n']),
            fmt_num(median(s['bearing_errors']), 1), fmt_num(percentile(s['bearing_errors'], 95), 1),
            fmt_num(median(s['person_errors'])), fmt_num(percentile(s['person_errors'], 95))))

    distances = sorted({r['distance'] for r in rows if r.get('distance') is not None})
    if len(distances) > 1:
        lines.append('\n### Правильна ціль за відстанню\n')
        lines.append('| Сходинка | ' + ' | '.join('%.1f м' % d for d in distances) + ' |')
        lines.append('|---|' + '---|' * len(distances))
        for rung, _b, _g in RUNGS:
            cells = []
            for d in distances:
                group = [r for r in rows if r['rung'] == rung and r.get('distance') == d]
                s = summarize_rows(group)
                cells.append(fmt_pct(s['correct_commit'], s['n']))
            lines.append('| %s | %s |' % (rung, ' | '.join(cells)))

    sigmas = sorted({(r.get('noise') or {}).get('sigma_deg') for r in rows} - {None})
    if len(sigmas) > 1:
        lines.append('\n### Правильна ціль за шумом пеленга σ\n')
        lines.append('| Сходинка | ' + ' | '.join('σ = %g°' % s for s in sigmas) + ' |')
        lines.append('|---|' + '---|' * len(sigmas))
        for rung, _b, _g in RUNGS:
            cells = []
            for sigma in sigmas:
                group = [r for r in rows if r['rung'] == rung
                         and (r.get('noise') or {}).get('sigma_deg') == sigma]
                s = summarize_rows(group)
                cells.append(fmt_pct(s['correct_commit'], s['n']))
            lines.append('| %s | %s |' % (rung, ' | '.join(cells)))
    return '\n'.join(lines) + '\n'


def summary_json(episodes):
    out = OrderedDict()
    for v in VARIANT_ORDER:
        rows = variant_rows(episodes, v)
        if rows:
            out[v] = summarize_variant(rows)
    out['paired'] = {'%s_vs_%s' % (a, b): paired(episodes, a, b) for a, b in PAIRS
                     if paired(episodes, a, b)}
    return out
