#!/usr/bin/env python3
"""Build the defence slides: the slide variants of the thesis charts, then the Beamer deck.

    ~/.venvs/thesis/bin/python docs/thesis/presentation/build_slides.py            # everything
    ~/.venvs/thesis/bin/python docs/thesis/presentation/build_slides.py --deck     # the deck only

The charts listed in NOTE_FIGS are compiled from the sources of the explanatory note (latex/<name>.tex)
against presentation/preamble.tex, which is found first because XeLaTeX runs in this directory; data files
and the scene macros are still read from latex/ through TEXINPUTS. The charts in SLIDE_FIGS (figs/<name>.tex)
are drawn for the slides only, 1:1. The deck is compiled twice (page totals) and copied next to the note as
docs/ІК-52мп_ВащенкоДВ_Презентація.pdf. Compilation is sequential on purpose.

    ... build_slides.py --fig t3_by_scene     # one chart only
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

P = Path(__file__).resolve().parent
L = P.parent / 'latex'
B = P / 'build'
FIG = B / 'fig'
DOCS = P.parents[1]
NOTE_FIGS = ['a1_inputs']
SLIDE_FIGS = ['t1_paths', 'a2_shares', 't3_by_scene', 'a4_times']
ENV = dict(os.environ, TEXINPUTS=f'{P}:{L}:')


def xelatex(source, outdir):
    outdir.mkdir(parents=True, exist_ok=True)
    run = subprocess.run(['xelatex', '-interaction=nonstopmode', '-halt-on-error',
                          f'-output-directory={outdir}', str(source)],
                         cwd=P, env=ENV, capture_output=True, text=True)
    if run.returncode:
        print(run.stdout[-3500:])
        sys.exit(f'xelatex failed: {source}')
    return run.stdout


def main():
    only = sys.argv[sys.argv.index('--fig') + 1] if '--fig' in sys.argv else None
    if '--deck' not in sys.argv:
        for name in NOTE_FIGS + SLIDE_FIGS:
            if only in (None, name):
                xelatex((L if name in NOTE_FIGS else P / 'figs') / f'{name}.tex', FIG)
                print('figure', name)
    if only:
        return
    log = ''
    for _ in range(2):
        log = xelatex(P / 'slides.tex', B)
    bad = [line for line in log.splitlines() if 'Overfull' in line or 'Missing character' in line]
    print('\n'.join(bad[:40]) or 'no overfull boxes, no missing characters')
    target = DOCS / 'ІК-52мп_ВащенкоДВ_Презентація.pdf'
    shutil.copyfile(B / 'slides.pdf', target)
    print('written', target)


if __name__ == '__main__':
    main()
