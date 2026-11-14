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
    for key, field in (('sr3', 'success'), ('sr1', 'success_at_1')):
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
                 'У квадратних дужках — 95 % інтервал Wilson.\n')
    lines.append('| Варіант | N | SR@1 | SR@3 | SPL | Час, с (медіана / p95) | Фраз / епізод | Хибне «прибув» | Зіткнення |')
    lines.append('|---|---|---|---|---|---|---|---|---|')
    for v in present:
        s = summarize_variant(variant_rows(episodes, v))
        spl = fmt_num(s['spl_mean'])
        if s['spl_ci']:
            spl += ' [%s–%s]' % (fmt_num(s['spl_ci'][0]), fmt_num(s['spl_ci'][1]))
        lines.append('| %s | %d | %s | %s | %s | %s / %s | %s | %d | %d |' % (
            VARIANT_LABELS.get(v, v), s['n'], fmt_pct(s['success_at_1'], s['n']),
            fmt_pct(s['success'], s['n']), spl, fmt_num(s['time_median'], 1),
            fmt_num(s['time_p95'], 1), fmt_num(s['utterances_mean'], 2),
            s['false_arrival'], s['collision']))
    if skipped:
        lines.append('\nПропущено через недопустиме розміщення людини: %d.' % len(skipped))

    distances = sorted({e['distance'] for e in scored(episodes)})
    if len(distances) > 1:
        lines.append('\n### SR@3 за відстанню до людини\n')
        lines.append('| Варіант | ' + ' | '.join('%.1f м' % d for d in distances) + ' |')
        lines.append('|---|' + '---|' * len(distances))
        for v in present:
            cells = []
            for d in distances:
                rows = [e for e in variant_rows(episodes, v) if e['distance'] == d]
                cells.append(fmt_pct(sum(1 for e in rows if e.get('success')), len(rows)))
            lines.append('| %s | %s |' % (VARIANT_LABELS.get(v, v), ' | '.join(cells)))

    lines.append('\n### Парні порівняння\n')
    lines.append('| Пара | Пар | SR@3: краще лише A / лише B, p (Мак-Немар) | SR@1: p | ΔSPL (B − A) [95 %], p (Вілкоксон) | ΔЧас (B − A), с, p |')
    lines.append('|---|---|---|---|---|---|')
    for a, b in PAIRS:
        res = paired(episodes, a, b)
        if not res:
            continue
        sr3, sr1, spl, t = res['sr3'], res['sr1'], res['spl'], res['time']
        spl_txt = fmt_num(spl['mean_diff'])
        if spl['ci']:
            spl_txt += ' [%s–%s]' % (fmt_num(spl['ci'][0]), fmt_num(spl['ci'][1]))
        lines.append('| %s → %s | %d | %d / %d, p = %s | p = %s | %s, p = %s | %s, p = %s |' % (
            a, b, res['pairs'], sr3['only_' + a], sr3['only_' + b], fmt_num(sr3['p'], 3),
            fmt_num(sr1['p'], 3), spl_txt, fmt_num(spl['p'], 3),
            fmt_num(t['median_diff'], 1), fmt_num(t['p'], 3)))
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
