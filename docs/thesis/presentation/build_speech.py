#!/usr/bin/env python3
"""Build the printable text of the defence talk: speech.md -> a handout with slide thumbnails and timing.

    ~/.venvs/thesis/bin/python docs/thesis/presentation/build_speech.py            # timing + PDF
    ~/.venvs/thesis/bin/python docs/thesis/presentation/build_speech.py --count    # timing only, no LaTeX
    ~/.venvs/thesis/bin/python docs/thesis/presentation/build_speech.py --wpm 105  # another speech rate

speech.md holds one `## ` section per page of build/slides.pdf, in the same order; the text before the first
section is a note for whoever edits the file. In a section:

    plain paragraphs      what is said aloud - the only thing that is timed; **bold** marks exact numbers
    > remark              a stage direction, neither said nor timed; `Відео: m:ss` adds a video to the slide
    | a | b | c |         a cue table (said while the video plays, so not timed)

Time is words / WPM. A number counts as the words it takes aloud (43 -> two, 0,38 -> five) and a hyphenated
compound as its parts, otherwise the slides with results would look shorter than they are.

The handout is A4: page 1 opens with the timing table, then one unbreakable block per slide - the thumbnail
with its time on the left, the text on the right. It is compiled twice (page total) into build/ and copied
next to the deck as docs/ІК-52мп_ВащенкоДВ_Доповідь.pdf. Build the deck first: the thumbnails are its pages.
"""
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

P = Path(__file__).resolve().parent
L = P.parent / 'latex'
B = P / 'build'
DOCS = P.parents[1]
ENV = dict(os.environ, TEXINPUTS=f'{P}:{L}:')
SOURCE = P / 'speech.md'
DECK = B / 'slides.pdf'
VIDEO = DOCS / 'ІК-52мп_ВащенкоДВ_Демонстрація.mp4'
TARGET = DOCS / 'ІК-52мп_ВащенкоДВ_Доповідь.pdf'

WPM = 115                 # a calm public-speaking rate for Ukrainian
BUDGET = 13 * 60 + 30     # the defence allows 10-15 minutes; this leaves a reserve
THESIS = 'Інформаційна система мобільного робота-кур’єра з голосовою взаємодією та акустичним наведенням на мовця'
AUTHOR = 'Ващенко Д. В., група ІК-52мп'

TOKEN = re.compile(r"\d+(?:,\d+)?|[^\W\d_]+(?:[’'ʼ][^\W\d_]+)*")


# --- timing -------------------------------------------------------------------------------------------
def cardinal_words(n):
    """Words in a cardinal read aloud: 7 -> 1, 43 -> 2, 262 -> 3, 1364 -> 4."""
    if n == 0:
        return 1
    thousands, n = divmod(n, 1000)
    words = (0 if thousands == 1 else cardinal_words(thousands)) + 1 if thousands else 0
    hundreds, n = divmod(n, 100)
    words += bool(hundreds)
    if n >= 20:
        words += 1 + bool(n % 10)
    elif n:
        words += 1
    return words


def spoken_words(text):
    """Words it takes to say the text; 0,38 is 'нуль цілих тридцять вісім сотих' - five."""
    total = 0
    for token in TOKEN.findall(text):
        if token[0].isdigit():
            whole, _, fraction = token.partition(',')
            total += cardinal_words(int(whole))
            if fraction:
                total += 2 + cardinal_words(int(fraction))
        else:
            total += 1
    return total


def clock(seconds):
    return f'{seconds // 60}:{seconds % 60:02d}'


# --- speech.md ----------------------------------------------------------------------------------------
class Section:
    def __init__(self, heading):
        number = re.match(r'(\d+)\.\s+(.*)', heading)
        self.number = int(number.group(1)) if number else None
        self.title = number.group(2) if number else heading
        self.paragraphs, self.remarks, self.cues = [], [], []
        self.video = 0

    @property
    def label(self):
        return f'Слайд {self.number}' if self.number else self.title

    @property
    def words(self):
        return sum(spoken_words(p) for p in self.paragraphs)


def parse(text):
    sections, lines = [], []

    def flush():
        if lines and sections:
            sections[-1].paragraphs.append(' '.join(lines))
        lines.clear()

    for raw in text.splitlines():
        line = raw.strip()
        if line.startswith('## '):
            flush()
            sections.append(Section(line[3:].strip()))
        elif not sections:
            continue
        elif line.startswith('>'):
            flush()
            remark = line.lstrip('> ').strip()
            video = re.search(r'Відео:\s*(\d+):(\d\d)', remark)
            if video:
                sections[-1].video = int(video.group(1)) * 60 + int(video.group(2))
            sections[-1].remarks.append(remark)
        elif line.startswith('|'):
            flush()
            cells = [cell.strip() for cell in line.strip('|').split('|')]
            if not all(re.fullmatch(r':?-+:?', cell) for cell in cells):
                sections[-1].cues.append(cells)
        elif line:
            lines.append(line)
        else:
            flush()
    flush()
    return sections


def timing(sections, wpm):
    """Per section: (seconds of speech, running total with the videos); whole seconds, so the table adds up."""
    rows, total = [], 0
    for section in sections:
        seconds = round(section.words * 60 / wpm)
        total += seconds + section.video
        rows.append((seconds, total))
    return rows


def check(sections):
    pages = int(re.search(r'^Pages:\s+(\d+)', subprocess.run(['pdfinfo', str(DECK)], capture_output=True,
                                                            text=True, check=True).stdout, re.M).group(1))
    if len(sections) != pages:
        sys.exit(f'speech.md has {len(sections)} sections, the deck has {pages} pages')
    numbers = [s.number for s in sections if s.number]
    if numbers != list(range(1, len(numbers) + 1)):
        sys.exit(f'slide numbers in speech.md are not 1..{len(numbers)}: {numbers}')
    frames = re.findall(r'^\\begin\{frame\}(?:\[[^\]]*\])?(?:\{(.*)\})?\s*$', (P / 'slides.tex').read_text(), re.M)
    if len(frames) == pages:
        for section, frame in zip(sections, frames):
            if frame and section.title != frame.replace('~', ' '):
                print(f'note: «{section.title}» is titled «{frame}» in slides.tex')
    if VIDEO.exists() and shutil.which('ffprobe'):
        probe = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                                str(VIDEO)], capture_output=True, text=True).stdout.strip()
        marked = sum(s.video for s in sections)
        if probe and abs(float(probe) - marked) > 1.5:
            print(f'note: the video is {float(probe):.1f} s long, speech.md says {marked} s')


def report(sections, rows, wpm):
    for section, (seconds, total) in zip(sections, rows):
        video = f' + video {clock(section.video)}' if section.video else ''
        print(f'{section.label[:22]:<22} {section.words:>5} words  {clock(seconds):>5}{video:<14} total {clock(total):>5}')
    speech, video = sum(seconds for seconds, _ in rows), sum(s.video for s in sections)
    print(f'{sum(s.words for s in sections)} words at {wpm} per minute: speech {clock(speech)} + video {clock(video)}'
          f' = {clock(speech + video)}')
    if speech + video > BUDGET:
        print(f'OVER the {clock(BUDGET)} budget by {clock(speech + video - BUDGET)}')


# --- LaTeX --------------------------------------------------------------------------------------------
def tex(text):
    text = re.sub(r'[\\&%$#_{}~^]', lambda m: {'\\': r'\textbackslash{}', '~': r'\textasciitilde{}',
                                               '^': r'\textasciicircum{}'}.get(m.group(), '\\' + m.group()), text)
    text = re.sub(r"(?<=\w)['ʼ](?=\w)", '’', text)
    text = re.sub(r'\*\*(.+?)\*\*', r'\\textbf{\1}', text)
    text = re.sub(r'(?<![\w’])([^\W\d_])\s+(?=\S)', r'\1~', text)     # one-letter words stay with the next one
    text = re.sub(r'(\d)\s+(?=[^\W\d_]{2})', r'\1~', text)            # a number stays with its unit
    text = re.sub(r'(?<=[A-Za-z])\s+(?=\d\b)', '~', text)             # ROS 2
    return re.sub(r'\s+–\s+', '~– ', text)                            # a dash never starts a line


PREAMBLE = r"""% Generated by build_speech.py from speech.md - edit that file, not this one.
\RequirePackage{fix-cm}  % tabular opens math mode: without scalable CM the odd sizes warn about substitutions
\documentclass[12pt,a4paper]{article}
\usepackage[a4paper, left=15mm, right=15mm, top=13mm, bottom=19mm, footskip=9mm]{geometry}
\usepackage{fontspec}
\setmainfont{FiraSans}[Extension=.otf, UprightFont=*-Regular, ItalicFont=*-Italic, BoldFont=*-SemiBold,
  BoldItalicFont=*-SemiBoldItalic, Numbers={Lining}]
\setmonofont{FiraMono}[Extension=.otf, UprightFont=*-Regular, BoldFont=*-Bold, Scale=0.9]
\usepackage{polyglossia}
\setdefaultlanguage{ukrainian}
\setotherlanguage{english}
\newfontfamily\cyrillicfonttt{FiraMono}[Extension=.otf, UprightFont=*-Regular, BoldFont=*-Bold, Scale=0.9]
\usepackage{xcolor,graphicx,array,tabularx,booktabs,colortbl}
\input{palette}
\usepackage{fancyhdr,lastpage}
\tracinglostchars=2
\pagestyle{fancy}
\fancyhf{}
\renewcommand{\headrulewidth}{0pt}
\fancyfoot[L]{\fontsize{8}{10}\selectfont\color{mute} Доповідь до захисту · @AUTHOR@}
\fancyfoot[R]{\fontsize{8}{10}\selectfont\color{mute} с.~\thepage\ з~\pageref{LastPage}}
\setlength{\parindent}{0pt}
\setlength{\parskip}{0pt}
\raggedbottom
\newlength{\thumbw}\setlength{\thumbw}{62mm}
\newlength{\textw}\setlength{\textw}{\dimexpr\textwidth-\thumbw-6mm\relax}
\newcommand{\tabfigures}{\addfontfeature{Numbers=Monospaced}}
\newcommand{\lbl}[1]{\leavevmode{\fontsize{7.5}{10}\selectfont\bfseries\color{mute}#1}}
% the slide with its time: page of the deck, label, timing
\newcommand{\thumb}[3]{\begin{minipage}[t]{\thumbw}\vspace{0pt}%
  {\setlength{\fboxsep}{0pt}\setlength{\fboxrule}{0.4pt}%
   \fcolorbox{rule}{white}{\includegraphics[page=#1,width=\dimexpr\thumbw-0.8pt\relax]{build/slides.pdf}}}\par
  \vspace{1.8mm}%
  {\fontsize{8.5}{11.5}\selectfont\tabfigures{\bfseries\color{cS}#2}\color{mute}\enspace·\enspace #3\par}%
  \end{minipage}}
% what to say: slide title, then the paragraphs
\newenvironment{spoken}[1]{\begin{minipage}[t]{\textw}\vspace{0pt}\raggedright
  \if\relax\detokenize{#1}\relax\else{\fontsize{9}{11.5}\selectfont\bfseries\color{cS}#1\par}\vspace{2mm}\fi
  \fontsize{12}{16.5}\selectfont}{\end{minipage}}
\newcommand{\remark}[1]{{\fontsize{9.5}{13}\selectfont\itshape\color{mute}#1\par}}
\begin{document}
\color{ink}
"""


def timing_table(sections, rows):
    out = [r'{\fontsize{8.5}{11}\selectfont\tabfigures\renewcommand{\arraystretch}{1.13}\arrayrulecolor{rule}',
           r'\begin{tabularx}{\textwidth}{@{}>{\leavevmode\color{mute}}p{27mm}>{\raggedright\arraybackslash}Xrrr@{}}',
           r'\toprule',
           r'\lbl{СЛАЙД} & \lbl{НАЗВА} & \lbl{СЛІВ} & \lbl{ЧАС} & \lbl{РАЗОМ}\\', r'\midrule']
    for section, (seconds, total) in zip(sections, rows):
        slide = str(section.number) if section.number else tex(section.title.split()[0].lower())
        title = tex(section.title) if section.number else ''
        video = rf' + відео {clock(section.video)}' if section.video else ''
        out.append(rf'{slide} & {title} & {section.words} & {clock(seconds)}{video} & {clock(total)}\\')
    speech, video = sum(seconds for seconds, _ in rows), sum(s.video for s in sections)
    out += [r'\midrule',
            rf'\multicolumn{{2}}{{@{{}}l}}{{\textbf{{Разом}}}} & \textbf{{{sum(s.words for s in sections)}}} & '
            rf'\textbf{{{clock(speech)} + відео {clock(video)}}} & \textbf{{{clock(speech + video)}}}\\',
            r'\bottomrule', r'\end{tabularx}}']
    return out


def cue_table(cues):
    head, *body = cues
    out = [r'\par\vspace{3.5mm}', r'{\fontsize{9.5}{13}\selectfont\tabfigures\arrayrulecolor{rule}',
           r'\begin{tabularx}{\textwidth}{@{}>{\bfseries\leavevmode\color{cS}}p{11mm}'
           r'>{\raggedright\arraybackslash\leavevmode\color{mute}}p{60mm}>{\raggedright\arraybackslash}X@{}}',
           r'\toprule',
           ' & '.join(rf'\lbl{{{tex(cell.upper())}}}' for cell in head) + r'\\',
           r'\midrule']
    out += [' & '.join(tex(cell) for cell in row) + r'\\' for row in body]
    return out + [r'\bottomrule', r'\end{tabularx}}']


def document(sections, rows, wpm):
    speech, video = sum(seconds for seconds, _ in rows), sum(s.video for s in sections)
    out = [PREAMBLE.replace('@AUTHOR@', tex(AUTHOR)),
           r'{\fontsize{8}{10}\selectfont\bfseries\color{cS} ДОПОВІДЬ ДО ЗАХИСТУ МАГІСТЕРСЬКОЇ ДИСЕРТАЦІЇ\par}',
           r'\vspace{1.5mm}',
           rf'{{\fontsize{{14}}{{18}}\selectfont\bfseries\raggedright {tex(THESIS)}\par}}',
           r'\vspace{1.5mm}',
           rf'{{\fontsize{{9}}{{12}}\selectfont\color{{mute}} {tex(AUTHOR)} · текст до презентації: ліворуч слайд, '
           r'праворуч – що сказати; напівжирним виділено числа, які мають прозвучати точно\par}',
           r'\vspace{4mm}',
           rf'{{\fontsize{{11}}{{15}}\selectfont\tabfigures Доповідь \textbf{{\color{{cS}}≈ {clock(speech)}}} + відео '
           rf'\textbf{{\color{{cS}}{clock(video)}}}, разом \textbf{{\color{{cS}}≈ {clock(speech + video)}}}'
           r'\quad{\color{mute}регламент захисту – 10–15 хвилин}\par}',
           r'\vspace{1mm}',
           rf'{{\fontsize{{8.5}}{{11.5}}\selectfont\color{{mute}} Оцінка за темпу {wpm} слів за хвилину; числа й слова '
           r'через дефіс пораховано так, як вони вимовляються. Ремарки курсивом і підказки до відео до часу '
           r'доповіді не входять.\par}',
           r'\vspace{3mm}']
    out += timing_table(sections, rows)
    out.append(r'\par\vspace{7mm}')
    for page, (section, (seconds, total)) in enumerate(zip(sections, rows), start=1):
        video = rf' + відео {clock(section.video)}' if section.video else ''
        out += [r'\noindent\begin{minipage}{\textwidth}',
                rf'\thumb{{{page}}}{{{tex(section.label)}}}{{≈ {clock(seconds)}{video}\enspace·\enspace разом {clock(total)}}}\hfill',
                rf'\begin{{spoken}}{{{tex(section.title) if section.number else ""}}}']
        said = [tex(paragraph) + r'\par' for paragraph in section.paragraphs]
        out.append('\n\\vspace{2.2mm}\n'.join(said + [rf'\remark{{{tex(remark)}}}' for remark in section.remarks]))
        out.append(r'\end{spoken}')
        if section.cues:
            out += cue_table(section.cues)
        out += [r'\end{minipage}\par', r'\vspace{6mm plus 3mm minus 1mm}']
    return '\n'.join(out + [r'\end{document}', ''])


def xelatex(source):
    run = subprocess.run(['xelatex', '-interaction=nonstopmode', '-halt-on-error', f'-output-directory={B}',
                          str(source)], cwd=P, env=ENV, capture_output=True, text=True)
    if run.returncode:
        print(run.stdout[-3500:])
        sys.exit(f'xelatex failed: {source}')


def main():
    wpm = int(sys.argv[sys.argv.index('--wpm') + 1]) if '--wpm' in sys.argv else WPM
    sections = parse(SOURCE.read_text(encoding='utf-8'))
    check(sections)
    rows = timing(sections, wpm)
    report(sections, rows, wpm)
    if '--count' in sys.argv:
        return
    source = B / 'speech.tex'
    source.write_text(document(sections, rows, wpm), encoding='utf-8')
    for _ in range(2):
        xelatex(source)
    log = (B / 'speech.log').read_text(encoding='utf-8', errors='replace')
    bad = [line for line in log.splitlines() if 'Overfull' in line or 'Missing character' in line]
    print('\n'.join(bad[:40]) or 'no overfull boxes, no missing characters')
    shutil.copyfile(B / 'speech.pdf', TARGET)
    print('written', TARGET)


if __name__ == '__main__':
    main()
