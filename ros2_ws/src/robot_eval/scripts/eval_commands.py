#!/usr/bin/env python3
"""Comparison A1: frozen grammar (B0) vs LLM (S*) on the command test set.

    make eval-commands                    # text input; the LLM arm needs OPENAI_API_KEY
    make eval-commands ARGS='--audio'     # Piper voice -> WhisperX -> both arms, plus WER
    make eval-commands ARGS='--recordings /ws/logs/recordings/dmytro'
                                          # real voice (scripts/record_commands.py)

Every arm sees the same input strings; with --audio, the same WhisperX
transcripts (cached by audio hash). Scored on what the robot would DO: the
validated intent, except for the llm_raw arm, which skips the validator to
show what the validator contributes. Writes commands.jsonl and commands.md
into logs/experiments/<run_id>/.
"""

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve()
for package in ('robot_eval', 'robot_approach', 'robot_speech', 'courier_memory', 'courier_sim'):
    candidate = HERE.parents[2] / package
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import yaml  # noqa: E402

from robot_eval.commands import score, word_error_rate  # noqa: E402
from robot_eval.metrics import mcnemar_exact, median, percentile, wilson  # noqa: E402
from robot_speech.grammar import parse  # noqa: E402
from robot_speech.intents import from_grammar, validate  # noqa: E402
from robot_speech.llm_interpreter import DEFAULT_MODEL, LlmInterpreter  # noqa: E402

ARMS = ('grammar', 'llm', 'llm_raw')
ARM_LABELS = {'grammar': 'B0 — граматика', 'llm': 'S* — LLM + валідатор',
              'llm_raw': 'LLM без валідатора'}


def pct(k, n):
    if not n:
        return '—'
    p, lo, hi = wilson(k, n)
    return '%.0f %% [%.0f–%.0f]' % (100 * p, 100 * lo, 100 * hi)


def interpret(arm, text, item, known, llm):
    if arm == 'grammar':
        intent, problem = validate(from_grammar(parse(text)), known)
        return intent, problem, {'latency_s': 0.0, 'error': None, 'cached': False}
    intent, meta = llm.interpret(text, known, last_question=item.get('context'))
    if meta['error']:
        return intent, 'interpreter_error', meta
    if arm == 'llm_raw':
        return intent, None, meta
    intent, problem = validate(intent, known)
    return intent, problem, meta


def markdown(rows, data, arms, inputs, wers):
    lines = ['## A1 — розуміння команд: граматика (B0) проти LLM (S\\*)\n',
             'Набір: %d фраз, версія %s. Правильний «кадр» — намір і всі параметри '
             '(назва місця, клас предмета) після валідатора. «Хибний рух» — команда руху '
             'там, де правильно було нічого не робити. 95 %% інтервали Wilson.\n'
             % (len(data['items']), data.get('version'))]
    for source in inputs:
        lines.append('### Вхід: %s\n' % source_label(source))
        lines.append('| Варіант | N | Намір | Кадр | Хибний рух (де треба стояти) | Затримка, с (медіана / p95) | Помилки виклику |')
        lines.append('|---|---|---|---|---|---|---|')
        for arm in arms:
            group = [r for r in rows if r['arm'] == arm and r['input'] == source]
            if not group:
                continue
            n = len(group)
            stay = [r for r in group if r['expected_no_action']]
            lat = [r['latency_s'] for r in group if arm != 'grammar' and not r.get('cached')]
            lines.append('| %s | %d | %s | %s | %s | %s / %s | %d |' % (
                ARM_LABELS[arm], n, pct(sum(r['intent_ok'] for r in group), n),
                pct(sum(r['frame_ok'] for r in group), n),
                pct(sum(r['false_motion'] for r in stay), len(stay)),
                '%.2f' % median(lat) if lat else '—', '%.2f' % percentile(lat, 95) if lat else '—',
                sum(1 for r in group if r.get('error'))))
        categories = []
        for item in data['items']:
            if item['category'] not in categories:
                categories.append(item['category'])
        lines.append('\n| Категорія | N | ' + ' | '.join(ARM_LABELS[a] for a in arms
                                                       if any(r['arm'] == a for r in rows)) + ' |')
        present = [a for a in arms if any(r['arm'] == a for r in rows)]
        lines.append('|---|---|' + '---|' * len(present))
        for cat in categories:
            cells, n = [], 0
            for arm in present:
                group = [r for r in rows if r['arm'] == arm and r['input'] == source
                         and r['category'] == cat]
                n = len(group)
                cells.append(pct(sum(r['frame_ok'] for r in group), len(group)))
            lines.append('| %s | %d | %s |' % (cat, n, ' | '.join(cells)))
        if 'grammar' in present and 'llm' in present:
            index = {}
            for r in rows:
                if r['input'] == source and r['arm'] in ('grammar', 'llm'):
                    index.setdefault(r['index'], {})[r['arm']] = r['frame_ok']
            only_g = sum(1 for v in index.values() if v.get('grammar') and not v.get('llm'))
            only_l = sum(1 for v in index.values() if v.get('llm') and not v.get('grammar'))
            lines.append('\nПарне порівняння кадру (Мак-Немар): лише граматика %d, лише LLM %d, '
                         'p = %.3g.\n' % (only_g, only_l, mcnemar_exact(only_g, only_l)))
    measured = {s: [w for w in v if w is not None] for s, v in wers.items()}
    measured = {s: v for s, v in measured.items() if v}
    if measured:
        lines.append('### Розпізнавання мовлення\n')
    for source in sorted(measured, key=source_order):
        values = measured[source]
        failed = len(wers[source]) - len(values)
        if source == 'asr':
            caption = ('WER на синтезованому голосі Piper (верхня межа, не оцінка для '
                       'дисертації)')
        elif is_synthetic(source):
            caption = 'WER на синтезованому голосі %s' % source.split(':', 1)[1][4:]
        else:
            caption = 'WER на живому голосі (%s)' % source.split(':', 1)[1]
        lines.append('%s: медіана %.3f, середнє %.3f, N = %d%s.\n'
                     % (caption, median(values), sum(values) / len(values), len(values),
                        ', помилок розпізнавання %d' % failed if failed else ''))
    return '\n'.join(lines) + '\n'


def source_label(source):
    if source == 'text':
        return 'еталонний текст'
    if source == 'asr':
        return 'транскрипти WhisperX (синтезований голос Piper)'
    if is_synthetic(source):
        return 'транскрипти WhisperX (синтезований голос %s)' % source.split(':', 1)[1][4:]
    return 'транскрипти WhisperX (живий голос: %s)' % source.split(':', 1)[1]


def is_synthetic(source):
    """Recording folders named tts_<voice> hold another TTS engine, not a person."""
    return source.startswith('voice:tts_')


def source_order(source):
    """Reference text first, then the Piper voice, then real voices by name."""
    return (0 if source == 'text' else 1 if source == 'asr' else 2, source)


def recorded_takes(folder):
    """{phrase index: manifest entry} written by scripts/record_commands.py."""
    takes = {}
    for line in (folder / 'manifest.jsonl').read_text(encoding='utf-8').splitlines():
        if line.strip():
            entry = json.loads(line)
            takes[int(entry['index'])] = entry
    return takes


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--set', type=Path, default=HERE.parents[1] / 'data' / 'commands_uk.yaml')
    parser.add_argument('--arms', default='grammar,llm,llm_raw')
    parser.add_argument('--audio', action='store_true',
                        help='Piper voice -> WhisperX transcripts as a second input')
    parser.add_argument('--recordings', default='',
                        help='comma-separated folders from scripts/record_commands.py: '
                             'real voices -> WhisperX, one more input per speaker')
    parser.add_argument('--llm-model', default=DEFAULT_MODEL)
    parser.add_argument('--llm-cache', default='/ws/models/llm_cache')
    parser.add_argument('--stt-cache', default='/ws/models/stt_cache')
    parser.add_argument('--tts-model', default='/ws/models/tts/uk_UA-ukrainian_tts-medium.onnx')
    parser.add_argument('--voice-cache', default='/ws/models/tts/user_cache')
    parser.add_argument('--speaker', type=int, default=1)
    parser.add_argument('--run-id', default='')
    parser.add_argument('--out', default='/ws/logs/experiments')
    args = parser.parse_args()

    data = yaml.safe_load(args.set.read_text(encoding='utf-8'))
    known = list(data['known_locations'])
    llm = LlmInterpreter(model=args.llm_model, cache_dir=args.llm_cache)
    arms = [a for a in args.arms.split(',') if a in ARMS]
    if not llm.available() and any(a != 'grammar' for a in arms):
        print('OPENAI_API_KEY is not set: LLM arms skipped (cached replies are not '
              'enough for a complete run)', file=sys.stderr)
        arms = [a for a in arms if a == 'grammar']

    inputs = {i: [('text', item['text'])] for i, item in enumerate(data['items'])}
    wers = {}
    if args.audio:
        from courier_sim.user_voice import read_wav, synthesize
        from robot_speech.stt import ReplicateWhisperX, wav_bytes
        stt = ReplicateWhisperX(cache_dir=args.stt_cache)
        if not stt.available():
            print('REPLICATE_API_TOKEN is not set: --audio skipped', file=sys.stderr)
        else:
            for i, item in enumerate(data['items']):
                samples, rate = read_wav(synthesize(item['text'], args.tts_model, args.speaker,
                                                    args.voice_cache))
                text, meta = stt.transcribe(wav_bytes(samples, rate))
                wer = word_error_rate(item['text'], text) if not meta['error'] else None
                wers.setdefault('asr', []).append(wer)
                inputs[i].append(('asr', text))
                print('asr %2d: %r -> %r (WER %s)' % (i, item['text'], text,
                                                      '—' if wer is None else '%.2f' % wer))
    if args.recordings:
        from courier_sim.user_voice import read_wav
        from robot_speech.stt import ReplicateWhisperX, wav_bytes
        stt = ReplicateWhisperX(cache_dir=args.stt_cache)
        if not stt.available():
            print('REPLICATE_API_TOKEN is not set: --recordings skipped', file=sys.stderr)
        else:
            for folder in [Path(p) for p in args.recordings.split(',') if p]:
                source = 'voice:' + folder.name
                takes = recorded_takes(folder)
                for i, item in enumerate(data['items']):
                    entry = takes.get(i)
                    if entry is None:
                        continue
                    if entry['text'] != item['text']:
                        print('%s %03d: recorded %r, the set now has %r - skipped'
                              % (source, i, entry['text'], item['text']), file=sys.stderr)
                        continue
                    samples, rate = read_wav(folder / entry['file'])
                    text, meta = stt.transcribe(wav_bytes(samples, rate))
                    wer = word_error_rate(item['text'], text) if not meta['error'] else None
                    wers.setdefault(source, []).append(wer)
                    inputs[i].append((source, text))
                    print('%s %2d: %r -> %r (WER %s)' % (
                        source, i, item['text'], text, '—' if wer is None else '%.2f' % wer))

    run_id = args.run_id or datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_commands'
    out_dir = Path(args.out) / run_id
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    for i, item in enumerate(data['items']):
        for source, text in inputs[i]:
            for arm in arms:
                intent, problem, meta = interpret(arm, text, item, known, llm)
                result = score(item, intent, problem)
                rows.append(dict(index=i, text=item['text'], input=source, input_text=text,
                                 category=item['category'], arm=arm, predicted=intent,
                                 problem=problem, latency_s=meta.get('latency_s', 0.0),
                                 cached=meta.get('cached', False), error=meta.get('error'),
                                 **result))
    with (out_dir / 'commands.jsonl').open('w', encoding='utf-8') as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False) + '\n')
    text = markdown(rows, data, arms, sorted({r['input'] for r in rows}, key=source_order), wers)
    (out_dir / 'commands.md').write_text(text, encoding='utf-8')
    print(text)
    misses = [r for r in rows if not r['frame_ok']]
    if misses:
        print('misses:')
        for r in misses:
            print('  [%s/%s] %r -> %s%s' % (r['arm'], r['input'], r['input_text'],
                                           r['predicted'].get('intent'),
                                           ' (%s)' % r['problem'] if r['problem'] else ''))
    print('-> %s' % out_dir)
    return 0


if __name__ == '__main__':
    sys.exit(main())
