#!/usr/bin/env python3
"""Offline ladder A2.0-A2.3 + oracle on recorded snapshots of one or more runs.

    make replay RUN=<run_id>          # inside or outside the container
    python3 replay_ladder.py RUN_DIR [RUN_DIR ...] [--all-utterances]

By default one snapshot per (scenario, repeat, noise level) is used - phrase 1,
preferring the capture-only or S* trial - so near-identical inputs recorded by
several variants of one scenario are not counted as independent samples.
Writes ladder.jsonl and ladder.md next to the first run.
"""

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
for package in ('robot_eval', 'robot_approach'):
    candidate = HERE.parents[2] / package
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from robot_eval.replay import replay_snapshot  # noqa: E402
from robot_eval.report import ladder_markdown  # noqa: E402

PREFERENCE = ('capture', 'S', 'ORACLE', 'A22', 'B0', 'A20')


def load_snapshots(run_dirs, all_utterances):
    chosen = {}
    for run_dir in run_dirs:
        for path in sorted((run_dir / 'snapshots').glob('*.json')):
            snap = json.loads(path.read_text())
            snap['_run_dir'] = str(run_dir)
            if not snap.get('person_map') or not snap.get('doa_window'):
                continue
            if all_utterances:
                chosen[snap['snapshot_id']] = snap
                continue
            if snap.get('utterance') != 1:
                continue
            key = (snap.get('block') or snap['scenario_id'], str(run_dir))
            rank = PREFERENCE.index(snap['variant']) if snap.get('variant') in PREFERENCE else 99
            if key not in chosen or rank < chosen[key][0]:
                chosen[key] = (rank, snap)
    if all_utterances:
        return list(chosen.values())
    return [snap for _rank, snap in chosen.values()]


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--all-utterances', action='store_true')
    args = parser.parse_args()

    cache = {}

    def loader(run_dir):
        def load(sha):
            if not sha:
                return None
            key = (run_dir, sha)
            if key not in cache:
                cache[key] = json.loads((Path(run_dir) / 'grids' / (sha + '.json')).read_text())
            return cache[key]
        return load

    rows = []
    for snap in load_snapshots(args.runs, args.all_utterances):
        rows.extend(replay_snapshot(snap, loader(snap['_run_dir'])))
    if not rows:
        print('no usable snapshots found', file=sys.stderr)
        return 1
    out_dir = args.runs[0]
    with (out_dir / 'ladder.jsonl').open('w', encoding='utf-8') as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False) + '\n')
    text = ladder_markdown(rows)
    (out_dir / 'ladder.md').write_text(text, encoding='utf-8')
    print(text)
    print('%d snapshots x rungs -> %s' % (len(rows), out_dir / 'ladder.md'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
