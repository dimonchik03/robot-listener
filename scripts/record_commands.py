#!/usr/bin/env python3
"""Record real voices for comparison A1: WER and grammar vs LLM on real speech.

    python3 scripts/record_commands.py --speaker dmytro
    python3 scripts/record_commands.py --speaker olena --only canonical,paraphrase

Shows the phrases of ros2_ws/src/robot_eval/data/commands_uk.yaml one by one.
Enter starts the recording and Enter stops it. Then: Enter keeps the take,
p plays it back, r records again, s skips the phrase, q quits. A second run
continues where the first stopped: phrases that already have a file are
skipped unless --redo.

Output: ros2_ws/logs/recordings/<speaker>/NNN.wav (16 kHz mono 16-bit PCM,
NNN = index of the phrase in the set) and manifest.jsonl next to them. The
logs directory is git-ignored, so the voices stay on this machine.
`make eval-commands ARGS='--recordings /ws/logs/recordings/<speaker>'` then
transcribes them with WhisperX and scores both interpreters.

Needs ffmpeg (brew install ffmpeg). On the first run macOS asks to let the
terminal app use the microphone.
"""

import argparse
import json
import re
import shutil
import subprocess
import sys
import wave
from array import array
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SET = ROOT / 'ros2_ws' / 'src' / 'robot_eval' / 'data' / 'commands_uk.yaml'
DEFAULT_OUT = ROOT / 'ros2_ws' / 'logs' / 'recordings'


def wav_stats(path):
    """(seconds, peak as a share of full scale) of a mono 16-bit WAV."""
    with wave.open(str(path), 'rb') as w:
        frames = w.readframes(w.getnframes())
        seconds = w.getnframes() / float(w.getframerate())
    pcm = array('h')
    pcm.frombytes(frames)
    if sys.byteorder == 'big':
        pcm.byteswap()
    peak = max((abs(s) for s in pcm), default=0) / 32768.0
    return seconds, peak


def record(device, path):
    """Record until Enter; True if ffmpeg wrote a file."""
    proc = subprocess.Popen(
        ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'avfoundation', '-i', device,
         '-ac', '1', '-ar', '16000', '-c:a', 'pcm_s16le', '-y', str(path)],
        stdin=subprocess.PIPE)
    try:
        input('   ● запис… Enter — стоп ')
    finally:
        try:
            proc.communicate(b'q', timeout=5)   # q on stdin stops ffmpeg cleanly
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)
    return path.is_file() and path.stat().st_size > 44


def write_manifest(folder, entries):
    tmp = folder / '.manifest.jsonl.tmp'
    with tmp.open('w', encoding='utf-8') as f:
        for index in sorted(entries):
            f.write(json.dumps(entries[index], ensure_ascii=False) + '\n')
    tmp.replace(folder / 'manifest.jsonl')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--speaker', required=True,
                        help='short id of the person, latin letters: dmytro, olena, ...')
    parser.add_argument('--set', type=Path, default=DEFAULT_SET)
    parser.add_argument('--out', type=Path, default=DEFAULT_OUT)
    parser.add_argument('--device', default=':0',
                        help='avfoundation audio input, ":0" = the first microphone; list with '
                             'ffmpeg -f avfoundation -list_devices true -i ""')
    parser.add_argument('--only', default='', help='comma-separated categories to record')
    parser.add_argument('--redo', action='store_true', help='record phrases that have a file')
    args = parser.parse_args()

    if not re.fullmatch(r'[a-z0-9_-]{2,32}', args.speaker):
        parser.error('--speaker: 2-32 latin lowercase letters, digits, - or _')
    if shutil.which('ffmpeg') is None:
        parser.error('ffmpeg not found: brew install ffmpeg')

    data = yaml.safe_load(args.set.read_text(encoding='utf-8'))
    items = data['items']
    only = {c for c in args.only.split(',') if c}
    folder = args.out / args.speaker
    folder.mkdir(parents=True, exist_ok=True)

    entries = {}
    manifest = folder / 'manifest.jsonl'
    if manifest.is_file():
        for line in manifest.read_text(encoding='utf-8').splitlines():
            if line.strip():
                entry = json.loads(line)
                entries[entry['index']] = entry

    todo = [i for i, item in enumerate(items)
            if (not only or item['category'] in only)
            and (args.redo or not (folder / ('%03d.wav' % i)).is_file())]
    print('Набір v%s: %d фраз, записати зараз: %d. Папка: %s'
          % (data.get('version'), len(items), len(todo), folder))
    print('Говори звичайно, як до робота, на відстані ~0,5–1 м від ноутбука.\n')

    done = 0
    for n, i in enumerate(todo, 1):
        item = items[i]
        target = folder / ('%03d.wav' % i)
        tmp = folder / ('.take-%03d.wav' % i)
        print('[%d/%d] %s\n   «%s»' % (n, len(todo), item['category'], item['text']))
        answer = input('   Enter — почати запис, s — пропустити, q — вийти: ').strip().lower()
        if answer == 'q':
            break
        if answer == 's':
            continue
        while True:
            if not record(args.device, tmp):
                print('   ffmpeg нічого не записав — перевір мікрофон і --device.')
                answer = input('   r — ще раз, s — пропустити, q — вийти: ').strip().lower()
            else:
                seconds, peak = wav_stats(tmp)
                warning = ''
                if peak < 0.02:
                    warning = ' — схоже на тишу: чи дозволено терміналу мікрофон?'
                elif seconds < 0.4:
                    warning = ' — дуже коротко'
                print('   %.1f с, пік %.0f %%%s' % (seconds, 100 * peak, warning))
                answer = input('   Enter — зберегти, p — прослухати, r — ще раз, '
                               's — пропустити, q — вийти: ').strip().lower()
                while answer == 'p':
                    subprocess.run(['afplay', str(tmp)], check=False)
                    answer = input('   Enter — зберегти, p — прослухати, r — ще раз, '
                                   's — пропустити, q — вийти: ').strip().lower()
                if answer == '':
                    tmp.replace(target)
                    entries[i] = {'index': i, 'text': item['text'], 'category': item['category'],
                                  'file': target.name, 'seconds': round(seconds, 2),
                                  'speaker': args.speaker, 'set_version': data.get('version')}
                    write_manifest(folder, entries)
                    done += 1
                    break
            if answer == 'r':
                continue
            break
        tmp.unlink(missing_ok=True)
        if answer == 'q':
            break

    print('\nЗбережено зараз: %d. Усього у %s: %d з %d фраз.'
          % (done, folder, len(entries), len(items)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
