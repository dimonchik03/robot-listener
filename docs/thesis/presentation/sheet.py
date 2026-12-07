#!/usr/bin/env python3
"""Contact sheets of the built deck for a quick visual check: build/sheet-<n>.png, four slides each."""
import subprocess
import sys
from pathlib import Path

from PIL import Image

P = Path(__file__).resolve().parent
B = P / 'build'
pages = B / 'pages'
pages.mkdir(exist_ok=True)
for old in pages.glob('*.png'):
    old.unlink()
subprocess.run(['pdftoppm', '-png', '-r', '110', str(B / 'slides.pdf'), str(pages / 'p')], check=True)
files = sorted(pages.glob('p-*.png'))
only = [int(a) for a in sys.argv[1:]]
for old in B.glob('sheet-*.png'):
    old.unlink()
chosen = [f for i, f in enumerate(files, 1) if not only or i in only]
for n in range(0, len(chosen), 4):
    tiles = [Image.open(f) for f in chosen[n:n + 4]]
    w, h = tiles[0].size
    sheet = Image.new('RGB', (w * 2 + 12, h * 2 + 12), (90, 90, 90))
    for k, tile in enumerate(tiles):
        sheet.paste(tile, ((k % 2) * (w + 12), (k // 2) * (h + 12)))
    sheet.save(B / f'sheet-{n // 4 + 1}.png')
print(len(files), 'pages,', (len(chosen) + 3) // 4, 'sheets')
