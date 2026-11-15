#!/usr/bin/env python3
"""Post-hoc check of the chair / armchair size rule on a T3 run (robot_eval/size_rule.py).

    python3 ros2_ws/src/robot_eval/scripts/size_rule_check.py ros2_ws/logs/experiments/<run>

Host python with numpy and PyYAML, straight from the source tree. Writes
size_rule.md into the run directory. Exploratory: S* is not changed by it.
"""

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
for package in ('robot_eval', 'robot_vision', 'robot_approach', 'medbot_sim'):
    candidate = HERE.parents[2] / package
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from medbot_sim import furniture  # noqa: E402
from robot_eval.report import load_jsonl  # noqa: E402
from robot_eval.size_rule import (SEED, detection_markdown, detection_rows,  # noqa: E402
                                  episode_verdict, live_decision, replay_episode,
                                  replay_markdown)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('run_dir')
    parser.add_argument('--layout', default=str(HERE.parents[2] / 'medbot_sim' / 'config'
                                                / 'furniture.yaml'))
    parser.add_argument('--seeds', type=int, default=5,
                        help='replay draws for the robustness table')
    args = parser.parse_args()
    run = Path(args.run_dir)
    layout = furniture.load(args.layout)
    episodes = [e for e in load_jsonl(run / 'episodes.jsonl')
                if e.get('task') == 'T3' and not e.get('skipped')]
    scenarios = json.loads((run / 'scenarios.json').read_text(encoding='utf-8'))
    stacks = scenarios.get('stacks') or {}

    def taught_for(record):
        return (stacks.get(str(record.get('stack'))) or scenarios)['taught']

    def frames_of(record):
        path = run / 'vision' / ('%s.jsonl' % record['trial_id'])
        return load_jsonl(path) if path.exists() else []

    rows = []
    for record in episodes:
        rows += detection_rows(frames_of(record))
    v2 = [(record, frames_of(record)) for record in episodes if record['variant'] == 'V2']

    def replay_all(seed):
        out = []
        for record, frames in v2:
            first = replay_episode(frames, record, layout, taught_for(record), seed)
            out.append({'trial_id': record['trial_id'], 'target': record['target'],
                        'success': record['success'], 'live': live_decision(record), **first})
        return out

    results = replay_all(SEED)
    text = '# Post-hoc: правило розміру «стілець / крісло» — %s\n\n' % run.name
    text += detection_markdown(rows, layout) + '\n' + replay_markdown(results)
    # The replay spreads points over each logged hull at random: how much do
    # the counts depend on that draw?
    seeds = [SEED + k for k in range(args.seeds)]
    lines = []
    for seed in seeds:
        res = results if seed == SEED else replay_all(seed)
        agree = sum(1 for r in res
                    if (r['live'] or {}).get('instance') == (r['long'] or {}).get('instance'))
        counts = {}
        for r in res:
            v = episode_verdict(r)
            counts[v] = counts.get(v, 0) + 1
        lines.append('| %d | %d з %d | %d | %d | %d | %d |' % (
            seed, agree, len(res), counts.get('fixes', 0), counts.get('breaks', 0),
            counts.get('avoids', 0), counts.get('other', 0)))
    text += ('\n### Стійкість до випадкового заповнення контурів\n\n'
             '| Зерно | Повторює живі рішення | Виправляє | Ламає | Знімає хибний вибір '
             '| Інший хибний |\n|---|---|---|---|---|---|\n' + '\n'.join(lines) + '\n')
    (run / 'size_rule.md').write_text(text, encoding='utf-8')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
