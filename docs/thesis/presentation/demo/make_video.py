#!/usr/bin/env python3
"""Cut the defence demo video from a recorded take. Runs on the host; the simulation is not needed.

    ~/.venvs/thesis/bin/python make_video.py <repo>/ros2_ws/logs/demo/take3
        --list                 print the edit list and exit
        --preview 20,60,78     write build/video/preview-<t>.png for these take times (seconds from `start`)
        --cards                write build/video/card-intro.png and card-outro.png
        --still 78 out.jpg     write one composed frame as a JPEG (the picture on the demo slide)
        --out file.mp4         where to put the video (default: docs/ІК-52мп_ВащенкоДВ_Демонстрація.mp4)

Input, written by record_take.sh: <take>/frames/<wall-clock ms>.jpg from capture.py, <take>/cam/<ms>.jpg and
<take>/events.jsonl from demo_driver.py, <take>/view.json with the Gazebo camera of the take. Places taught before
the take are read from ../prep-<take>/events.jsonl when it is there.

The picture is one continuous run and nothing is cut out of it: dialogue plays in real time, driving to a known
goal at x2, search and pauses at x5, and a badge in the corner says which. Phrases, intents, robot replies and
task states come from events.jsonl; the voice is the Piper clips the system played (ros2_ws/models/tts/cache),
except the "Зупиняюся." announcements, which the next reply cuts short anyway. All text is typeset by XeLaTeX
with the fonts and the palette of the slides (palette.tex), then laid over the frames with Pillow.
"""
import argparse
import bisect
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import wave
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
PRES = HERE.parent
REPO = PRES.parents[2]
WORK = PRES / 'build' / 'video'
TTS = REPO / 'ros2_ws' / 'models' / 'tts' / 'cache'
OUT = REPO / 'docs' / 'ІК-52мп_ВащенкоДВ_Демонстрація.mp4'

W, H, FPS = 1920, 1080, 25
SCENE_W = 1200                       # the take's 1000x900 frame at 1.2
PANEL_X, PANEL_W, MARGIN = 1200, 720, 28
STEP_Y = 96                          # step header under the title band
CHAT_TOP, CHAT_BOTTOM = 232, 652
PILL_Y = 688
PIP_X, PIP_Y, PIP_W, PIP_H = PANEL_X + 104, 764, 512, 288
INTRO, OUTRO, XFADE = 5.5, 4.5, 0.5  # seconds of the title card, the summary card and the cross-fades
LEAD = 1.1                           # real seconds shown before a phrase
SPEED_DRIVE, SPEED_WAIT = 2, 5
PAPER, TEAL = (244, 246, 247), (15, 110, 115)
TERMINAL = ('ARRIVED', 'CANCELED', 'FAILED')
SEARCH = ('search_started', 'search_leg', 'search_leg_done')

STEP_TITLE = {
    'teach': 'Навчання місця', 'come': 'Під’їзд до людини', 'find': 'Пошук предмета',
    'return': 'Рух до місця і зупинка голосом', 'negation': 'Заперечення', 'unknown': 'Невідоме місце',
}
STEP_ABOUT = {
    'teach': 'навчання місця', 'come': 'під’їзд до людини за пеленгом і лідаром',
    'find': 'пошук предмета камерою RGB-D', 'return': 'зупинка руху голосом',
    'negation': 'заперечення: робот не рушає', 'unknown': 'невідоме місце: уточнення замість руху',
}
OBJECT_UK = {'table': 'стіл', 'chair': 'стілець', 'sofa': 'диван', 'couch': 'диван', 'armchair': 'крісло'}
# Where the furniture of the demo world stands (x, y, height of its top), for the "found" label only.
OBJECT_AT = {'table': (2.35, 1.40, 0.75)}


# ---------------------------------------------------------------------------------------------- take
def tex(text):
    """Escape event text for LaTeX; straight apostrophes become typographic ones."""
    table = {'\\': r'\textbackslash{}', '&': r'\&', '%': r'\%', '$': r'\$', '#': r'\#', '_': r'\_', '{': r'\{',
             '}': r'\}', '~': r'\textasciitilde{}', '^': r'\textasciicircum{}', "'": '’'}
    return re.sub(r"[\\&%$#_{}~^']", lambda m: table[m.group()], text)


def wav_seconds(path):
    with wave.open(str(path)) as w:
        return w.getnframes() / w.getframerate()


class Timeline:
    """Maps take time to video time over segments of constant speed."""

    def __init__(self, segments):
        self.segments = segments
        self.starts, at = [], 0.0
        for a, b, speed in segments:
            self.starts.append(at)
            at += (b - a) / speed
        self.length = at

    def out(self, t):
        for (a, b, speed), start in zip(self.segments, self.starts):
            if t < b:
                return start + max(0.0, t - a) / speed
        return self.length

    def real(self, tau):
        for (a, b, speed), start in zip(self.segments, self.starts):
            if tau < start + (b - a) / speed:
                return a + max(0.0, tau - start) * speed
        return self.segments[-1][1]

    def speed(self, t):
        for a, b, speed in self.segments:
            if t < b:
                return speed
        return self.segments[-1][2]


class Take:
    def __init__(self, folder):
        self.dir = Path(folder)
        raw = [json.loads(line) for line in (self.dir / 'events.jsonl').open(encoding='utf-8')]
        self.t0 = next(e['t'] for e in raw if e['kind'] == 'start')
        self.events = [dict(e, t=e['t'] - self.t0) for e in raw]
        self.view = json.loads((self.dir / 'view.json').read_text())
        self.frames = sorted((int(p.stem) / 1000 - self.t0, p) for p in (self.dir / 'frames').glob('*.jpg'))
        self.cams = sorted((int(p.stem) / 1000 - self.t0, p) for p in (self.dir / 'cam').glob('*.jpg'))
        self.frame_t = [t for t, _ in self.frames]
        self.cam_t = [t for t, _ in self.cams]
        poses = [e for e in self.events if e['kind'] == 'pose']
        self.pose_t = np.array([e['t'] for e in poses])
        self.pose_x = np.array([e['x'] for e in poses])
        self.pose_y = np.array([e['y'] for e in poses])
        self.states = [e for e in self.events if e['kind'] == 'state']
        self.person = next((e for e in self.events if e['kind'] == 'person'), None)
        self._steps()
        self._dialogue()
        self._places()
        self._timeline()

    def of(self, kind):
        return [e for e in self.events if e['kind'] == kind]

    def pose(self, t):
        return float(np.interp(t, self.pose_t, self.pose_x)), float(np.interp(t, self.pose_t, self.pose_y))

    def state(self, t):
        current = None
        for e in self.states:
            if e['t'] <= t:
                current = e
        return current

    def project(self, x, y, z=0.0):
        """World point to video pixels (the verified pinhole model of the take's Gazebo camera, times 1.2)."""
        cx, cy, cz = self.view['camera']
        pitch = self.view['pitch']
        width, height = self.view['width'], self.view['height']
        focal = width / 2 / math.tan(math.radians(self.view['fov_deg']) / 2)
        dx, dy, dz = x - cx, y - cy, z - cz
        depth = dy * math.cos(pitch) - dz * math.sin(pitch)
        u = width / 2 + focal * dx / depth
        v = height / 2 - focal * (dy * math.sin(pitch) + dz * math.cos(pitch)) / depth
        scale = SCENE_W / width
        return u * scale, v * scale

    def _steps(self):
        says = self.of('say')
        intents = self.of('intent')
        for say in says:
            found = next((e for e in intents if e['t'] >= say['t']), None)
            say['intent'] = found['intent'] if found else {}
            say['intent_t'] = found['t'] if found else say['t'] + 2.0
        results = {e['step']: e for e in self.of('result')}
        order = next(e for e in self.events if e['kind'] == 'start')['steps']
        self.steps, i = [], 0
        for name in order:
            if i >= len(says):
                break
            group, i = [says[i]], i + 1
            result = results.get(name)
            while result and i < len(says) and says[i]['t'] < result['t']:
                group.append(says[i])
                i += 1
            self.steps.append({'name': name, 'says': group, 'result': result, 'begin': group[0]['t'] - LEAD})
        self.begin = self.steps[0]['begin'] - 0.1
        self.steps[0]['begin'] = self.begin

    def step_at(self, t):
        index = 0
        for k, step in enumerate(self.steps):
            if t >= step['begin']:
                index = k
        return index

    def _dialogue(self):
        """Chat items, voice clips and the stretches that must play in real time."""
        robot = {e['event_id']: e for e in self.of('robot')}
        stops = [e['t'] for e in self.of('audio_stop')]
        self.clips = []
        for e in self.of('audio'):
            message = robot.get(e.get('event_id'))
            if not message or message.get('about') == 'stopping':
                continue
            path = TTS / e['file']
            seconds = wav_seconds(path) if path.exists() else e['duration']
            cut = min([s for s in stops if e['t'] + 0.05 < s < e['t'] + seconds], default=None)
            self.clips.append({'t': e['t'], 'end': cut or e['t'] + seconds, 'path': path, 'id': e['event_id']})
        voiced = {c['id']: c for c in self.clips}

        items, real = [], []
        for step in self.steps:
            for say in step['says']:
                intent = say['intent']
                items.append({'kind': 'user', 't': say['t'], 'text': say['text']})
                items.append({'kind': 'wait', 't': say['t'] + 0.35, 'until': say['intent_t']})
                tag, colour, body = intent_note(intent)
                items.append({'kind': 'note', 't': say['intent_t'], 'tag': tag, 'colour': colour, 'body': body})
                real.append([say['t'] - LEAD, say['intent_t'] + 0.5])
                if intent.get('negated') or intent.get('intent') == 'none':
                    real.append([say['intent_t'], say['intent_t'] + 2.2])
        for e in self.of('robot'):
            if e.get('about') == 'stopping':
                continue
            clip = voiced.get(e['event_id'])
            at = clip['t'] if clip else e['t'] + 1.2
            items.append({'kind': 'robot', 't': at, 'text': e['text']})
            real.append([clip['t'] - 0.15, clip['end'] + 0.3] if clip else [at - 0.2, at + 1.5])

        self.found = None
        for step in self.steps:
            first = step['says'][0]
            intent = first['intent']
            end = step['result']['t'] if step['result'] else first['intent_t'] + 30
            inside = [e for e in self.states if first['t'] <= e['t'] <= end]
            if intent.get('intent') == 'come_here':
                go = next((e for e in inside if e['state'] == 'NAVIGATING' and e['reason'] == 'goal_accepted'), None)
                if go:
                    items.append({'kind': 'note', 't': go['t'] + 0.8, 'tag': 'НАВЕДЕННЯ', 'colour': 'cS',
                                  'body': 'пеленг за фразу + ноги в сканах лідара → ціль біля мовця'})
            if intent.get('intent') == 'find_object':
                name = OBJECT_UK.get(intent.get('object_class'), intent.get('object_class') or 'предмет')
                search = next((e for e in inside if e['reason'] == 'search_started'), None)
                seen = next((e for e in inside if e['reason'] == 'object_seen'), None)
                if search:
                    x0, y0 = self.pose(search['t'])
                    limit = seen['t'] if seen else end
                    away = next((t for t in self.pose_t if search['t'] < t < limit
                                 and math.hypot(self.pose(t)[0] - x0, self.pose(t)[1] - y0) > 0.35), None)
                    if away is not None:
                        # the note belongs to the start of the search leg in which the robot left the spot
                        leg = max((e['t'] for e in inside if e['reason'] == 'search_leg' and e['t'] <= away),
                                  default=float(away))
                        place = intent.get('location')
                        body = ('на місці не видно → їду до збереженого місця «%s»' % tex(place) if place
                                else 'на місці не видно → об’їжджаю збережені місця')
                        items.append({'kind': 'note', 't': leg + 0.4, 'tag': 'ПОШУК', 'colour': 'warn', 'body': body})
                if seen:
                    items.append({'kind': 'note', 't': seen['t'] + 0.3, 'tag': 'КАМЕРА RGB-D', 'colour': 'good',
                                  'body': '%s знайдено → ціль під’їзду за глибиною' % tex(name)})
                    real.append([seen['t'] - 0.6, seen['t'] + 1.9])
                    self.found = {'t': seen['t'], 'class': intent.get('object_class'), 'name': name,
                                  'until': end + 3.0}
        for e in self.states:
            if e['state'] in TERMINAL:
                real.append([e['t'] - 0.7, e['t'] + 0.8])
        items.sort(key=lambda item: item['t'])
        for k, item in enumerate(items):
            item['id'] = 'chat%02d' % k
        self.items, self.real = items, real

    def _places(self):
        """Named places: taught before the take (prep log) and during it."""
        self.places = []
        prep = self.dir.parent / ('prep-' + self.dir.name) / 'events.jsonl'
        if prep.exists():
            raw = [json.loads(line) for line in prep.open(encoding='utf-8')]
            poses = [e for e in raw if e['kind'] == 'pose']
            for e in raw:
                if e['kind'] == 'taught' and poses:
                    near = min(poses, key=lambda p: abs(p['t'] - e['t']))
                    self.places.append({'name': e['name'], 'x': near['x'], 'y': near['y'], 't': -1e9})
        for say in self.of('say'):
            if say['intent'].get('intent') == 'remember_location':
                x, y = self.pose(say['intent_t'])
                self.places.append({'name': say['intent'].get('location') or '?', 'x': x, 'y': y, 't': say['intent_t']})

    def _timeline(self):
        windows = sorted([max(a, self.begin), b] for a, b in self.real if b > self.begin)
        merged = [windows[0]]
        for a, b in windows[1:]:
            if a - merged[-1][1] <= 2.0:
                merged[-1][1] = max(merged[-1][1], b)
            else:
                merged.append([a, b])
        merged[0][0] = self.begin
        merged[-1][1] += 1.0
        self.end = merged[-1][1]
        segments, at = [], self.begin
        for a, b in merged:
            if a > at:
                state = self.state((at + a) / 2)
                driving = state and state['state'] == 'NAVIGATING' and state['reason'] == 'goal_accepted'
                segments.append((at, a, SPEED_DRIVE if driving else SPEED_WAIT))
            segments.append((a, b, 1))
            at = b
        self.timeline = Timeline(segments)
        for step in self.steps:
            step['begin'] = max(step['begin'], self.begin)


def intent_note(intent):
    """(tag, colour, LaTeX text) of the line that says what the phrase was understood as."""
    kind, source = intent.get('intent'), intent.get('source')
    if kind == 'stop' and source == 'tier0':
        return 'КЛЮЧОВЕ СЛОВО', 'warn', '«стоп» спрацьовує без мовної моделі'
    tag = 'МОВНА МОДЕЛЬ' if source == 'llm' else 'ГРАМАТИКА'
    if intent.get('negated'):
        return 'ЗАПЕРЕЧЕННЯ', 'bad', r'\texttt{negated = true} → дії немає, робот стоїть'
    place = tex(intent.get('location') or '')
    if kind == 'remember_location':
        return tag, 'cS', 'намір «запам’ятати місце» → %s' % place
    if kind == 'come_here':
        return tag, 'cS', 'намір «до мене»'
    if kind == 'find_object':
        name = OBJECT_UK.get(intent.get('object_class'), intent.get('object_class') or 'предмет')
        extra = ', ' + tex(intent['qualifier']) if intent.get('qualifier') else ''
        return tag, 'cS', 'намір «знайти предмет» → %s%s' % (tex(name), extra)
    if kind == 'go_to_location':
        return tag, 'cS', 'намір «їхати до місця» → %s' % place
    if kind == 'stop':
        return tag, 'cS', 'намір «зупинитися»'
    if kind == 'clarify':
        return tag, 'cS', 'потрібне уточнення → запитання замість руху'
    return tag, 'cS', 'дії немає'


def state_view(state, idle):
    """(label, colour, target) of the task-state pill."""
    if idle or state is None or state['state'] == 'IDLE':
        return 'Немає активного завдання', 'cB0', ''
    name, reason = state['state'], state['reason']
    target = 'ціль: ' + state['target'] if state.get('target') else ''
    if reason in SEARCH:
        return 'Шукаю предмет', 'warn', target
    if reason == 'object_seen':
        return 'Предмет знайдено', 'good', target
    table = {
        'LOCATING': ('Визначаю ціль', 'cS'), 'NAVIGATING': ('Їду до цілі', 'cS'), 'STOPPING': ('Зупиняюся', 'cS'),
        'ARRIVED': ('Прибув', 'good'), 'WAITING_USER': ('Очікую вашого рішення', 'warn'),
        'RECOVERING': ('Відновлююся', 'warn'), 'FAILED': ('Не виконано', 'bad'),
        'CANCELED': ('Зупинено командою «стоп»' if reason == 'stopped_by_user' else 'Завдання скасовано', 'bad'),
    }
    label, colour = table.get(name, (name, 'mute'))
    return label, colour, target


# ------------------------------------------------------------------------------------------ overlays
PREAMBLE = r'''\documentclass[tikz,border=0pt]{standalone}
\usepackage{fontspec}
\setmainfont{FiraSans}[Extension=.otf, UprightFont=*-Regular, ItalicFont=*-Italic, BoldFont=*-SemiBold,
  BoldItalicFont=*-SemiBoldItalic, Numbers={Lining}]
\newfontfamily\clockfont{FiraSans}[Extension=.otf, UprightFont=*-Regular, BoldFont=*-SemiBold,
  Numbers={Lining,Monospaced}]
\setmonofont{FiraMono}[Extension=.otf, UprightFont=*-Regular, BoldFont=*-Bold, Scale=0.9]
\usepackage{polyglossia}
\setdefaultlanguage{ukrainian}
\setotherlanguage{english}
\newfontfamily\cyrillicfonttt{FiraMono}[Extension=.otf, UprightFont=*-Regular, BoldFont=*-Bold, Scale=0.9]
\usepackage{varwidth}
\usepackage{enumitem}
\input{palette}
\newcommand{\fs}[2]{\fontsize{#1bp}{#2bp}\selectfont}
\newcommand{\rag}{\raggedright\hyphenpenalty=10000\exhyphenpenalty=10000\relax}
\tikzset{
  every picture/.append style={x=1bp, y=-1bp, text=ink, line cap=round, line join=round},
  t/.style 2 args={anchor=north west, inner sep=0pt, outer sep=0pt, font=\fs{#1}{#2},
    text height=0.76*#1bp, text depth=0.24*#1bp},
  tb/.style 2 args={t={#1}{#2}, font=\fs{#1}{#2}\bfseries},
  bub/.style={anchor=north west, rounded corners=13bp, inner xsep=16bp, inner ysep=10bp, outer sep=0pt,
    font=\fs{22}{28}},
  bubU/.style={bub, fill=cS, text=white},
  bubR/.style={bub, fill=white, draw=rule, line width=1.2bp},
  tag/.style={anchor=north west, rounded corners=4bp, inner xsep=6bp, inner ysep=4bp, outer sep=0pt,
    font=\fs{12.5}{15}\bfseries, fill=#1!15, text=#1!82!black},
  lab/.style={anchor=north west, rounded corners=7bp, inner xsep=10bp, inner ysep=6bp, outer sep=0pt,
    font=\fs{18}{22}, fill=white, fill opacity=0.9, text opacity=1, draw opacity=1},
}
\begin{document}
'''


def pic(body, box=None):
    frame = r'\path[use as bounding box] (0,0) rectangle (%d,%d);' % box if box else ''
    return r'\begin{tikzpicture}' + frame + body + r'\end{tikzpicture}'


def bubble(kind, text):
    return pic(r'\node[%s] at (0,0) {\begin{varwidth}{548bp}\rag\strut %s\strut\end{varwidth}};'
               % ('bubU' if kind == 'user' else 'bubR', tex(text)))


def note(colour, tag, body):
    return pic(r'\node[tag=%s] (g) at (0,0) {%s};'
               r'\node[anchor=base west, inner sep=0pt, outer sep=0pt, font=\fs{17}{22}, text=ink!88] '
               r'at ([xshift=8bp]g.base east) {\begin{varwidth}[t]{520bp}\rag %s\strut\end{varwidth}};'
               % (colour, tag, body))


def pill(label, colour, target):
    extra = r'\hspace{12bp}{\fs{17}{24}\color{mute}%s}' % tex(target) if target else ''
    return pic(r'\node[anchor=north west, rounded corners=20bp, fill=white, draw=rule, line width=1.2bp, '
               r'inner xsep=18bp, inner ysep=0pt, outer sep=0pt, minimum height=40bp, font=\fs{20}{24}] (p) at (0,0) '
               r'{\hspace{20bp}{\bfseries %s}%s};\fill[%s] ([xshift=25bp]p.west) circle [radius=7bp];'
               % (tex(label), extra, colour))


def label(text, border=None, bold=False):
    extra = (', draw=%s, line width=1.8bp' % border if border else '') + (r', font=\fs{18}{22}\bfseries' if bold else '')
    return pic(r'\node[lab%s] at (0,0) {%s};' % (extra, text))


def callout(text):
    return pic(r'\node[anchor=south, rounded corners=12bp, fill=white, draw=cS, line width=2.2bp, inner xsep=16bp, '
               r'inner ysep=9bp, outer sep=0pt, font=\fs{22}{28}\bfseries] at (0,-15) '
               r'{\begin{varwidth}{470bp}\rag\strut «%s»\strut\end{varwidth}};'
               r'\fill[white] (-11,-17) -- (0,0) -- (11,-17) -- cycle;'
               r'\draw[cS, line width=2.2bp] (-11,-15) -- (0,0) -- (11,-15);' % tex(text))


def step_header(k, count, title):
    width = (PANEL_W - 2 * MARGIN - 8 * (count - 1)) / count
    bars = ''
    for j in range(count):
        x = MARGIN + j * (width + 8)
        colour = 'cS' if j == k else ('cS!40' if j < k else 'rule')
        bars += r'\fill[%s, rounded corners=3bp] (%.1f,84) rectangle (%.1f,90);' % (colour, x, x + width)
    return pic(r'\node[t={15}{18}, text=mute] at (%d,14) {КРОК %d ІЗ %d};\node[tb={25}{30}] at (%d,38) {%s};%s'
               % (MARGIN, k + 1, count, MARGIN, title, bars), (PANEL_W, 104))


def panel():
    return pic(
        r'\fill[paper] (0,0) rectangle (720,1080);\fill[cS] (0,0) rectangle (720,92);'
        r'\fill[rule] (0,92) rectangle (2,1080);'
        r'\node[tb={27}{32}, text=white] at (28,16) {Демонстрація експерименту};'
        r'\node[t={17}{21}, text=white] at (28,57) {Симуляція Gazebo · ROS 2 Jazzy · один безперервний запуск};'
        r'\node[t={13.5}{16}, text=mute] at (28,208) {РОБОТ · голос Piper};'
        r'\node[t={13.5}{16}, text=mute, anchor=north east] at (692,208) {КОРИСТУВАЧ · текст фрази};'
        r'\node[t={13.5}{16}, text=mute] at (28,664) {СТАН ЗАВДАННЯ};'
        r'\node[t={13.5}{16}, text=mute] at (104,742) {КАМЕРА РОБОТА · детектор предметів};'
        r'\fill[ink!14] (104,764) rectangle (616,1052);', (PANEL_W, H))


def badge(speed):
    if speed == 1:
        return pic(r'\node[lab, minimum height=36bp, inner xsep=13bp] (p) at (0,0) {\hspace{20bp}реальний час};'
                   r'\fill[cS] ([xshift=13bp,yshift=7bp]p.west) -- ++(0,14) -- ++(12,-7) -- cycle;')
    return pic(r'\node[lab, fill=cRaw, fill opacity=1, minimum height=36bp, inner xsep=13bp, font=\fs{18}{22}\bfseries] '
               r'(p) at (0,0) {\hspace{31bp}пришвидшено ×%d};'
               r'\fill[ink] ([xshift=13bp,yshift=7bp]p.west) -- ++(0,14) -- ++(11,-7) -- cycle;'
               r'\fill[ink] ([xshift=24bp,yshift=7bp]p.west) -- ++(0,14) -- ++(11,-7) -- cycle;' % speed)


def clock(seconds):
    return pic(r'\node[lab, minimum height=36bp, inner xsep=13bp, text width=170bp, align=left] at (0,0) '
               r'{час запуску\hfill{\clockfont\bfseries %d:%02d}};' % divmod(seconds, 60))


def card(title, lead, rows, side_title, side, foot, ticks=False):
    """Full-frame card: numbered rows on the left, a boxed list on the right."""
    body = (r'\fill[white] (0,0) rectangle (1920,1080);\fill[cS] (0,0) rectangle (1920,168);'
            r'\node[tb={58}{66}, text=white] at (90,50) {%s};'
            r'\node[t={29}{36}] at (90,208) {Інформаційна система мобільного робота-кур’єра з голосовою взаємодією'
            r' та акустичним наведенням на мовця};\node[t={20}{24}, text=mute] at (90,296) {%s};' % (title, lead))
    step = min(90, 540 // max(1, len(rows)))
    for k, (head, tail) in enumerate(rows):
        y = 344 + k * step
        body += (r'\node[tb={32}{38}, text=cS] at (90,%d) {%d};\node[tb={28}{34}] at (140,%d) {%s};'
                 r'\node[t={22}{28}, text=%s] at (140,%d) {%s};'
                 % (y, k + 1, y + 2, head, 'good!80!black' if ticks else 'mute', y + 42, tail))
        if ticks:
            body += (r'\draw[good, line width=4bp] (1010,%d) -- ++(9,10) -- ++(19,-23);' % (y + 22))
    lines = sum(math.ceil(len(line) / 50) for line in side)
    bottom = 366 + lines * 32 + (len(side) - 1) * 10 + 44
    bullets = ''.join(r'\item %s' % line for line in side)
    body += (r'\fill[paper, rounded corners=14bp] (1110,276) rectangle (1830,%d);\fill[cS] (1110,276) rectangle (1118,%d);'
             r'\node[t={20}{24}, text=mute] at (1150,296) {%s};'
             r'\node[anchor=north west, inner sep=0pt, outer sep=0pt, font=\fs{24}{32}, text width=640bp] at (1150,344) '
             r'{\rag\begin{itemize}[leftmargin=26bp, labelsep=11bp, itemsep=10bp, parsep=0pt, topsep=0pt, '
             r'label={\textcolor{cS}{\textbullet}}]%s\end{itemize}};' % (bottom - 22, bottom - 22, side_title, bullets))
    body += r'\node[t={21}{26}, text=mute] at (90,972) {%s};' % foot
    return pic(body, (W, H))


def overlay_sources(take):
    """Ordered (name, tikzpicture) list of everything that is drawn over the frames."""
    src = [('panel', panel()), ('ring', pic(
        r'\draw[white, line width=7bp, opacity=0.7] (56,56) circle [radius=47bp];'
        r'\draw[cS, line width=3.2bp] (56,56) circle [radius=47bp];', (112, 112))),
        ('dot', pic(r'\fill[white] (12,12) circle [radius=9bp];\fill[cS] (12,12) circle [radius=6bp];', (24, 24))),
        ('robot', label('робот', bold=True)), ('person', label('людина (мовець)'))]
    for speed in sorted({s for _, _, s in take.timeline.segments}):
        src.append(('badge%d' % speed, badge(speed)))
    for second in range(0, int(take.end) + 2):
        src.append(('clock%d' % second, clock(second)))
    for k, step in enumerate(take.steps):
        src.append(('step%d' % k, step_header(k, len(take.steps), STEP_TITLE.get(step['name'], step['name']))))
        for j, say in enumerate(step['says']):
            src.append(('call%d_%d' % (k, j), callout(say['text'])))
    for k in range(3):
        dots = ''.join(r'\fill[cS] ([xshift=%dbp]g.east) circle [radius=3.3bp];' % (15 + 13 * j) for j in range(k + 1))
        src.append(('wait%d' % k, pic(r'\node[tag=cS] (g) at (0,0) {ОБРОБКА ФРАЗИ};' + dots)))
    for item in take.items:
        if item['kind'] in ('user', 'robot'):
            src.append((item['id'], bubble(item['kind'], item['text'])))
        elif item['kind'] == 'note':
            src.append((item['id'], note(item['colour'], item['tag'], item['body'])))
    for place in take.places:
        src.append(('place:' + place['name'], label('місце «%s»' % tex(place['name']))))
    if take.found:
        src.append(('found', label(r'%s знайдено' % tex(take.found['name']), border='good', bold=True)))
    pills = {state_view(None, True)}
    for e in take.states:
        pills.add(state_view(e, False))
    for view in sorted(pills):
        src.append(('pill:%s|%s' % (view[0], view[2]), pill(*view)))
    src.append(('intro', intro_card(take)))
    src.append(('outro', outro_card(take)))
    return src


def intro_card(take):
    rows = []
    for step in take.steps:
        phrases = ' → '.join('«%s»' % tex(s['text']) for s in step['says'])
        rows.append((phrases, STEP_ABOUT.get(step['name'], '')))
    side = ['стенд у симуляції Gazebo, один безперервний запуск',
            'команди подано текстом, без мікрофона й розпізнавання; пеленг на мовця змодельовано',
            'намір визначає мовна модель, перевіряє валідатор',
            'відповіді робота – синтез мовлення Piper',
            'очікування й переїзди пришвидшено – позначка ×N у кадрі']
    if any(p['t'] < 0 for p in take.places):
        names = ', '.join('«%s»' % tex(p['name']) for p in take.places if p['t'] < 0)
        side.append('місце %s робот вивчив до запису' % names)
    count = {5: 'П’ЯТЬ КРОКІВ', 6: 'ШІСТЬ КРОКІВ'}.get(len(take.steps), 'КРОКІВ: %d' % len(take.steps))
    return card('Демонстрація експерименту', 'ОДИН ЗАПУСК СТЕНДА · ' + count, rows, 'УМОВИ ЗАПИСУ', side,
                'Ващенко Д. В., група ІК-52мп · магістерська дисертація')


def outro_card(take):
    rows = []
    for step in take.steps:
        first, result = step['says'][0], step['result'] or {}
        intent = first['intent']
        phrases = ' → '.join('«%s»' % tex(s['text']) for s in step['says'])
        took = (result['t'] - first['t']) if result else 0
        if intent.get('intent') == 'remember_location':
            outcome = 'місце «%s» збережено' % tex(intent.get('location') or '')
        elif result.get('state') == 'ARRIVED' and intent.get('intent') == 'come_here':
            first_try = 'з першої фрази, ' if result.get('phrases', 1) == 1 else ''
            outcome = 'прибув до людини %sчерез %.0f с після команди' % (first_try, took)
        elif result.get('state') == 'ARRIVED' and intent.get('intent') == 'find_object':
            outcome = 'предмет знайдено камерою; прибув через %.0f с після команди' % took
        elif result.get('state') == 'ARRIVED':
            outcome = 'прибув через %.0f с після команди' % took
        elif result.get('reason') == 'stopped_by_user' and len(step['says']) > 1:
            outcome = 'рух зупинено командою «стоп»'
        elif result.get('moved') == 0.0 and intent.get('intent') == 'clarify':
            outcome = 'уточнювальне запитання; робот не рушив'
        elif result.get('moved') == 0.0:
            outcome = 'робот не рушив'
        else:
            outcome = 'не виконано'
        rows.append((phrases, outcome))
    run = take.end - take.begin
    video = INTRO + take.timeline.length + OUTRO
    side = ['запуск тривав %d хв %02d с, відео – %d хв %02d с' % (*divmod(round(run), 60), *divmod(round(video), 60)),
            'діалог і відповіді робота – у реальному часі',
            'рух до відомої цілі – ×%d, пошук і паузи – ×%d' % (SPEED_DRIVE, SPEED_WAIT),
            'з запуску нічого не вирізано']
    return card('Підсумок запуску', 'РЕАКЦІЯ СИСТЕМИ НА КОЖНУ КОМАНДУ', rows, 'ПРО ВІДЕО', side,
                'Наміри, стани й відповіді робота взято з журналу запуску.', ticks=True)


def build_overlays(take):
    """Typeset the overlays once (cached by the hash of the source) and load them as RGBA images."""
    WORK.mkdir(parents=True, exist_ok=True)
    src = overlay_sources(take)
    document = PREAMBLE + '\n'.join(body for _, body in src) + '\n\\end{document}\n'
    digest = hashlib.sha1(document.encode()).hexdigest()
    stamp = WORK / 'overlays.sha1'
    if not (stamp.exists() and stamp.read_text() == digest):
        (WORK / 'overlays.tex').write_text(document, encoding='utf-8')
        env = dict(os.environ, TEXINPUTS='%s:' % PRES)
        done = subprocess.run(['xelatex', '-interaction=nonstopmode', '-halt-on-error', 'overlays.tex'], cwd=WORK,
                              env=env, capture_output=True, text=True)
        if done.returncode:
            sys.exit('xelatex failed:\n' + done.stdout[-3000:])
        for old in WORK.glob('ovl-*.png'):
            old.unlink()
        subprocess.run(['pdftocairo', '-png', '-transp', '-r', '72', 'overlays.pdf', 'ovl'], cwd=WORK, check=True)
        stamp.write_text(digest)
    files = sorted(WORK.glob('ovl-*.png'), key=lambda p: int(p.stem.split('-')[1]))
    if len(files) != len(src):
        sys.exit('expected %d overlay pages, got %d' % (len(src), len(files)))
    return {name: Image.open(path).convert('RGBA') for (name, _), path in zip(src, files)}


# ----------------------------------------------------------------------------------------- compositor
class Compositor:
    def __init__(self, take):
        self.take = take
        self.o = build_overlays(take)
        self.alpha = {name: image.getchannel('A') for name, image in self.o.items()}
        self.panel = self.o['panel'].convert('RGB').crop((0, 0, PANEL_W, H))
        self.cards = {name: self.o[name].convert('RGB').crop((0, 0, W, H)) for name in ('intro', 'outro')}
        self.teal = Image.new('RGB', (SCENE_W, H), TEAL)
        self.scene_cache, self.cam_cache = {}, {}
        self.trail_mask = self.trail_small = None
        self.trail_step, self.trail_index, self.trail_last = None, 0, None

    def put(self, canvas, name, x, y, alpha=1.0, top=None, bottom=None):
        image, mask = self.o[name], self.alpha[name]
        x, y = int(round(x)), int(round(y))
        if top is not None and y < top:
            cut = top - y
            if cut >= image.height:
                return
            image, mask, y = image.crop((0, cut, *image.size)), mask.crop((0, cut, *mask.size)), top
        if bottom is not None and y + image.height > bottom:
            keep = bottom - y
            if keep <= 0:
                return
            image, mask = image.crop((0, 0, image.width, keep)), mask.crop((0, 0, mask.width, keep))
        if alpha < 0.999:
            mask = mask.point(lambda v: int(v * max(0.0, alpha)))
        canvas.paste(image, (x, y), mask)

    def scene(self, t, blend):
        times = self.take.frame_t
        i = max(0, min(len(times) - 1, bisect.bisect_right(times, t) - 1))

        def load(k):
            if k not in self.scene_cache:
                if len(self.scene_cache) > 6:
                    self.scene_cache.pop(next(iter(self.scene_cache)))
                picture = Image.open(self.take.frames[k][1]).convert('RGB')
                self.scene_cache[k] = picture.resize((SCENE_W, H), Image.BICUBIC)
            return self.scene_cache[k]

        if not blend or i + 1 >= len(times) or times[i + 1] - times[i] > 0.25:
            if i + 1 < len(times) and times[i + 1] - t < t - times[i]:
                i += 1
            return load(i)
        part = (t - times[i]) / (times[i + 1] - times[i])
        return Image.blend(load(i), load(i + 1), min(1.0, max(0.0, part)))

    def camera(self, t):
        i = bisect.bisect_right(self.take.cam_t, t) - 1
        if i < 0:
            return None
        if i not in self.cam_cache:
            self.cam_cache = {i: Image.open(self.take.cams[i][1]).convert('RGB').resize((PIP_W, PIP_H), Image.LANCZOS)}
        return self.cam_cache[i]

    def trail(self, t, step):
        """Alpha mask of the path driven in this step, drawn at 2x and grown as time goes on."""
        take = self.take
        begin = take.steps[step]['begin']
        if self.trail_step != step or (self.trail_index and take.pose_t[self.trail_index - 1] > t):
            self.trail_mask = Image.new('L', (SCENE_W * 2, H * 2), 0)
            self.trail_step, self.trail_last, self.trail_small = step, None, None
            self.trail_index = int(np.searchsorted(take.pose_t, begin))
        draw = ImageDraw.Draw(self.trail_mask)
        while self.trail_index < len(take.pose_t) and take.pose_t[self.trail_index] <= t:
            k = self.trail_index
            self.trail_index += 1
            u, v = take.project(take.pose_x[k], take.pose_y[k], 0.05)
            point = (u * 2, v * 2)
            if self.trail_last is None:
                self.trail_last = point
                continue
            if math.hypot(point[0] - self.trail_last[0], point[1] - self.trail_last[1]) < 3:
                continue
            draw.line([self.trail_last, point], fill=255, width=12)
            draw.ellipse([point[0] - 6, point[1] - 6, point[0] + 6, point[1] + 6], fill=255)
            self.trail_last, self.trail_small = point, None
        if self.trail_small is None:
            self.trail_small = self.trail_mask.reduce(2).point(lambda v: v * 150 // 255)
        return self.trail_small

    def frame(self, t):
        """The composed picture at take time t."""
        take, line = self.take, self.take.timeline
        tau = line.out(t)
        speed = line.speed(t)
        k = take.step_at(t)
        step = take.steps[k]
        canvas = Image.new('RGB', (W, H), PAPER)
        canvas.paste(self.scene(t, speed <= 2), (0, 0))

        # scene: path, places, the person, the found object, the robot
        canvas.paste(self.teal, (0, 0), self.trail(t, k))
        rx, ry = take.project(*take.pose(t), 0.12)
        for place in take.places:
            fade = (tau - line.out(place['t'])) / 0.3 if place['t'] > take.begin else 1.0
            if fade <= 0:
                continue
            u, v = take.project(place['x'], place['y'], 0.0)
            name = 'place:' + place['name']
            self.put(canvas, 'dot', u - 12, v - 12, min(1.0, fade))
            # the name sits under the dot, slides below the ring while the robot stands on the place,
            # and gives way (fades) when the robot drives over it
            width, height = self.o[name].size
            left = u - width / 2
            top = v + 16 + 58 * min(1.0, max(0.0, (110 - math.hypot(u - rx, v - ry)) / 35))
            gap = math.hypot(max(left - rx, 0.0, rx - left - width), max(top - ry, 0.0, ry - top - height))
            self.put(canvas, name, left, top, min(1.0, fade) * min(1.0, max(0.0, (gap - 50) / 20)))
        if take.person:
            u, v = take.project(take.person['x'], take.person['y'], 0.0)
            self.put(canvas, 'person', u - self.o['person'].width / 2, v - 84)
        found = take.found
        if found and found['t'] <= t < found['until'] and found['class'] in OBJECT_AT:
            u, v = take.project(*OBJECT_AT[found['class']])
            fade = min(1.0, (tau - line.out(found['t'])) / 0.3)
            self.put(canvas, 'found', u - self.o['found'].width / 2, v - 172, fade)
        self.put(canvas, 'ring', rx - 56, ry - 56)
        if t < take.steps[0]['says'][0]['intent_t'] + 1.5:
            self.put(canvas, 'robot', rx + 54, ry - 46)
        for j, say in enumerate(step['says']):
            if say['t'] <= t < say['t'] + 2.8 and take.person:
                name = 'call%d_%d' % (k, j)
                u, v = take.project(take.person['x'], take.person['y'], 0.0)
                fade = min(1.0, (t - say['t']) / 0.2, (say['t'] + 2.8 - t) / 0.3)
                self.put(canvas, name, u - self.o[name].width / 2, v - 90 - self.o[name].height, fade)
        second = 'clock%d' % max(0, int(t))
        self.put(canvas, second, 22, 22)
        self.put(canvas, 'badge%d' % speed, 22 + self.o[second].width + 10, 22)

        # panel: step, dialogue, state, robot camera
        canvas.paste(self.panel, (PANEL_X, 0))
        self.put(canvas, 'step%d' % k, PANEL_X, STEP_Y)
        shown = []
        for item in take.items:
            if not step['begin'] <= item['t'] <= t or (k + 1 < len(take.steps) and item['t'] >= take.steps[k + 1]['begin']):
                continue
            if item['kind'] == 'wait':
                if t < item['until']:
                    shown.append(('wait%d' % (int((t - item['t']) / 0.45) % 3), item))
            else:
                shown.append((item['id'], item))
        y, places = CHAT_TOP, []
        for name, item in shown:
            y += 0 if not places else (10 if item['kind'] in ('user', 'robot') else 8)
            x = PANEL_X + PANEL_W - MARGIN - self.o[name].width if item['kind'] == 'user' else PANEL_X + MARGIN
            places.append((name, x, y, item))
            y += self.o[name].height
        lift = max(0, y - CHAT_BOTTOM)
        for name, x, y, item in places:
            fade = 1.0 if item['kind'] == 'wait' else min(1.0, (tau - line.out(item['t'])) / 0.25 + 0.2)
            self.put(canvas, name, x, y - lift, fade, top=CHAT_TOP, bottom=CHAT_BOTTOM)
        state = take.state(t)
        idle = state is not None and state['state'] in TERMINAL and step['begin'] > state['t']
        view = state_view(state, idle)
        self.put(canvas, 'pill:%s|%s' % (view[0], view[2]), PANEL_X + MARGIN, PILL_Y)
        picture = self.camera(t)
        if picture:
            canvas.paste(picture, (PIP_X, PIP_Y))
        return canvas

    def video_frame(self, n):
        """Frame n of the video: title card, the take, summary card, joined by cross-fades."""
        take = self.take
        at = n / FPS
        length = take.timeline.length
        if at < INTRO - XFADE:
            return self.cards['intro']
        if at < INTRO:
            first = self.frame(take.timeline.real(0.0))
            return Image.blend(self.cards['intro'], first, (at - (INTRO - XFADE)) / XFADE)
        if at < INTRO + length:
            return self.frame(take.timeline.real(at - INTRO))
        last = self.frame(take.end - 1e-3)
        if at < INTRO + length + XFADE:
            return Image.blend(last, self.cards['outro'], (at - INTRO - length) / XFADE)
        return self.cards['outro']


def audio_track(take, path):
    """The robot's voice at the video times of the clips; silence elsewhere."""
    rate = 22050
    total = INTRO + take.timeline.length + OUTRO
    track = np.zeros(int(total * rate) + rate, dtype=np.float32)
    for clip in take.clips:
        if not clip['path'].exists():
            print('no voice clip', clip['path'].name)
            continue
        with wave.open(str(clip['path'])) as source:
            if (source.getframerate(), source.getnchannels(), source.getsampwidth()) != (rate, 1, 2):
                sys.exit('unexpected format of ' + clip['path'].name)
            data = np.frombuffer(source.readframes(source.getnframes()), dtype='<i2').astype(np.float32) / 32768
        data = data[:int((clip['end'] - clip['t']) * rate)]
        if take.timeline.speed(clip['t']) != 1 or take.timeline.speed(clip['end'] - 0.01) != 1:
            print('voice clip at %.1f s is not in a real-time stretch' % clip['t'])
        start = int((INTRO + take.timeline.out(clip['t'])) * rate)
        track[start:start + len(data)] += data
    track = track[:int(total * rate)]
    peak = float(np.abs(track).max())
    if peak > 0:
        track = track * (0.9 / peak)
    with wave.open(str(path), 'wb') as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(rate)
        out.writeframes((track * 32767).astype('<i2').tobytes())
    return total


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('take')
    parser.add_argument('--out', default=str(OUT))
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--preview', default='')
    parser.add_argument('--cards', action='store_true')
    parser.add_argument('--still', nargs=2, metavar=('TIME', 'FILE'))
    args = parser.parse_args()

    take = Take(args.take)
    line = take.timeline
    total = INTRO + line.length + OUTRO
    if args.list:
        print('take %.1f..%.1f s, video %.1f s (%d:%02d)' % (take.begin, take.end, total, *divmod(round(total), 60)))
        for a, b, speed in line.segments:
            print('  %6.1f..%6.1f  x%d  -> %5.1f s at %5.1f' % (a, b, speed, (b - a) / speed, INTRO + line.out(a)))
        for k, step in enumerate(take.steps):
            print('step %d %-9s from %.1f' % (k + 1, step['name'], step['begin']))
        for item in take.items:
            text = item.get('text') or ('%s: %s' % (item.get('tag'), item.get('body')) if item['kind'] == 'note' else '')
            print('  %6.2f  %-5s %s' % (item['t'], item['kind'], text))
        for clip in take.clips:
            print('  voice %6.2f..%6.2f  %s' % (clip['t'], clip['end'], clip['path'].name[:12]))
        for place in take.places:
            print('  place %s at (%.2f, %.2f)' % (place['name'], place['x'], place['y']))
        return

    work = Compositor(take)
    if args.cards:
        for name, picture in work.cards.items():
            picture.save(WORK / ('card-%s.png' % name))
    if args.preview:
        for value in args.preview.split(','):
            work.frame(float(value)).save(WORK / ('preview-%05.1f.png' % float(value)))
    if args.still:
        work.frame(float(args.still[0])).save(args.still[1], quality=90)
    if args.cards or args.preview or args.still:
        return

    sound = WORK / 'voice.wav'
    audio_track(take, sound)
    frames = int(round(total * FPS))
    encoder = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '%dx%d' % (W, H),
         '-r', str(FPS), '-i', '-', '-i', str(sound),
         '-vf', 'scale=out_color_matrix=bt709:out_range=tv', '-colorspace', 'bt709', '-color_primaries', 'bt709',
         '-color_trc', 'bt709', '-c:v', 'libx264', '-preset', 'medium', '-crf', '19', '-pix_fmt', 'yuv420p',
         '-c:a', 'aac', '-b:a', '128k', '-ar', '48000', '-ac', '2', '-movflags', '+faststart', '-shortest', args.out],
        stdin=subprocess.PIPE)
    for n in range(frames):
        encoder.stdin.write(work.video_frame(n).tobytes())
        if n % 250 == 0:
            print('frame %d of %d' % (n, frames), flush=True)
    encoder.stdin.close()
    if encoder.wait():
        sys.exit('ffmpeg failed')
    print('written %s, %d:%02d' % (args.out, *divmod(round(total), 60)))


if __name__ == '__main__':
    main()
