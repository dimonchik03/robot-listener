#!/usr/bin/env python3
"""Tables, paired tests and plots for one or more trial runs.

    make analyze RUN=<run_id>
    python3 analyze_trials.py RUN_DIR [RUN_DIR ...]

Writes report.md, summary.json and (when matplotlib is available, i.e. on the
host) plots/*.png into the first run directory.
"""

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
for package in ('robot_eval', 'robot_approach', 'medbot_sim'):
    candidate = HERE.parents[2] / package
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from medbot_sim import furniture  # noqa: E402
from robot_eval.faults import fault_markdown, messages_markdown  # noqa: E402
from robot_eval.metrics import wilson  # noqa: E402
from robot_eval.object_rescore import rescore_all, rescore_markdown  # noqa: E402
from robot_eval.objects import object_markdown, vision_markdown, vision_rows  # noqa: E402
from robot_eval.report import (VARIANT_LABELS, VARIANT_ORDER, load_jsonl,  # noqa: E402
                               scored, summary_json, system_markdown)


def plots(episodes, out_dir):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    out_dir.mkdir(exist_ok=True)
    written = []
    rows = scored(episodes)
    variants = [v for v in VARIANT_ORDER if any(e['variant'] == v for e in rows)]
    distances = sorted({e['distance'] for e in rows})

    fig, ax = plt.subplots(figsize=(6.4, 4.0))
    for i, v in enumerate(variants):
        xs, ys, lo, hi = [], [], [], []
        for d in distances:
            group = [e for e in rows if e['variant'] == v and e['distance'] == d]
            if not group:
                continue
            p, a, b = wilson(sum(1 for e in group if e.get('success')), len(group))
            xs.append(d + (i - (len(variants) - 1) / 2.0) * 0.06)
            ys.append(100 * p)
            # Wilson bounds can sit a rounding error inside p at p = 0 or 1.
            lo.append(max(0.0, 100 * (p - a)))
            hi.append(max(0.0, 100 * (b - p)))
        ax.errorbar(xs, ys, yerr=[lo, hi], marker='o', capsize=3, label=VARIANT_LABELS.get(v, v))
    ax.set_xlabel('Відстань до людини, м')
    ax.set_ylabel('Успішність SR@3, %')
    ax.set_ylim(-5, 105)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    path = out_dir / 'success_vs_distance.png'
    fig.savefig(path, dpi=160)
    plt.close(fig)
    written.append(path)

    fig, ax = plt.subplots(figsize=(6.4, 4.0))
    data = [[e['spl'] for e in rows if e['variant'] == v and e.get('spl') is not None]
            for v in variants]
    if any(data):
        ax.boxplot(data, showmeans=True)
        ax.set_xticks(range(1, len(variants) + 1))
        ax.set_xticklabels([VARIANT_LABELS.get(v, v) for v in variants], fontsize=7)
        ax.set_ylabel('SPL')
        ax.set_ylim(-0.05, 1.05)
        ax.grid(alpha=0.3, axis='y')
        fig.tight_layout()
        path = out_dir / 'spl_by_variant.png'
        fig.savefig(path, dpi=160)
        written.append(path)
    plt.close(fig)
    return written


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--out', type=Path, default=None,
                        help='write the report here instead of the first run directory '
                             '(several runs analysed together)')
    args = parser.parse_args()
    if args.out is not None:
        args.out.mkdir(parents=True, exist_ok=True)
    episodes = []
    for run_dir in args.runs:
        episodes.extend(e for e in load_jsonl(run_dir / 'episodes.jsonl')
                        if e.get('variant') != 'capture')
    objects = [e for e in episodes if e.get('task') == 'T3']
    if objects:
        return analyze_objects(objects, args.runs, args.out or args.runs[0])
    fault_runs = [e for e in episodes if e.get('task') == 'A4']
    if fault_runs:
        text = fault_markdown(fault_runs)
        messages = messages_markdown(fault_runs)
        if messages:
            text += '\n' + messages
        ((args.out or args.runs[0]) / 'report.md').write_text(text, encoding='utf-8')
        print(text)
        return 0
    if not scored(episodes):
        print('no scored episodes (capture-only runs go to replay_ladder.py)', file=sys.stderr)
        return 1
    out_dir = args.out or args.runs[0]
    text = system_markdown(episodes)
    (out_dir / 'report.md').write_text(text, encoding='utf-8')

    def finite(o):
        if isinstance(o, float):
            return o if math.isfinite(o) else None
        if isinstance(o, dict):
            return {k: finite(v) for k, v in o.items()}
        if isinstance(o, (list, tuple)):
            return [finite(v) for v in o]
        return o

    (out_dir / 'summary.json').write_text(
        json.dumps(finite(summary_json(episodes)), ensure_ascii=False, indent=2))
    print(text)
    for path in plots(episodes, out_dir / 'plots'):
        print('plot: %s' % path)
    return 0


def analyze_objects(episodes, runs, out_dir):
    """T3 / A3: the online table plus the paired accuracy table from the logs.

    Success and SPL are re-scored with walls first (robot_eval/object_rescore.py):
    the recorded success zone reached through the kitchen wall.
    """
    layout = furniture.load(str(HERE.parents[2] / 'medbot_sim' / 'config' / 'furniture.yaml'))
    episodes, changes = rescore_all(episodes, layout)
    records = []
    for run_dir in runs:
        for path in sorted((run_dir / 'vision').glob('*.jsonl')):
            records.extend(r for r in load_jsonl(path) if 'detections' in r)
    text = object_markdown(episodes) + '\n' + rescore_markdown(episodes, changes)
    rows = vision_rows(records)
    if rows:
        text += '\n' + vision_markdown(rows)
    (out_dir / 'report.md').write_text(text, encoding='utf-8')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
