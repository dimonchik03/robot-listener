#!/usr/bin/env python3
"""Audit the rendered thesis and measure page numbers for the table of contents and the abstract.

    ~/.venvs/thesis/bin/python docs/thesis/audit_thesis.py work/render [--update-map]

Reads the LibreOffice PDF render of the DOCX, finds the page of every TOC heading, writes work/page-map.json
and work/stats.json (pages_total, pages_main) with --update-map, and checks the department rules that can be
checked mechanically. Visual review of the pages is still required.
"""
import argparse
import json
import re
from pathlib import Path

import pdfplumber
from docx import Document
from pypdf import PdfReader

R = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument('render_directory')
ap.add_argument('--work-dir', default=str(R / 'work'))
ap.add_argument('--docx', default=str(R.parent / 'ІК-52мп_ВащенкоДВ_Магістерська_дисертація.docx'))
ap.add_argument('--update-map', action='store_true')
args = ap.parse_args()
W = Path(args.work_dir)
rd = Path(args.render_directory)
pdf = next(rd.glob('*.pdf'))
pages = [p.extract_text() or '' for p in PdfReader(str(pdf)).pages]
norm = lambda s: re.sub(r'\s+', '', s)
manifest = json.loads((W / 'build-manifest.json').read_text())
toc = manifest['toc']

# A heading is found on the page where its text starts a line; search after the table of contents.
toc_page = next(i for i, t in enumerate(pages) if 'ЗМІСТ' in t)
mp = {}
start = toc_page + 1
for h in toc:
    # Appendix headings are rendered on three lines (letter, category, title): match the letter line.
    key = norm(' '.join(h.split()[:2])) if h.startswith('ДОДАТОК') else norm(h)[:60]
    found = None
    for i in range(start, len(pages)):
        if key in norm(pages[i]):
            found = i + 1
            break
    assert found, f'heading not found in render: {h}'
    mp[h] = found
    start = found - 1
old = json.loads((W / 'page-map.json').read_text()) if (W / 'page-map.json').exists() else {}
toc_ok = old == mp

first_main = mp['ВСТУП']
refs_page = mp['ПЕРЕЛІК ВИКОРИСТАНИХ ДЖЕРЕЛ']
stats = {'pages_total': len(pages), 'pages_main': refs_page - first_main}
if args.update_map:
    (W / 'page-map.json').write_text(json.dumps(mp, ensure_ascii=False, indent=1) + '\n')
    old_stats = json.loads((W / 'stats.json').read_text()) if (W / 'stats.json').exists() else {}
    (W / 'stats.json').write_text(json.dumps(stats, indent=1) + '\n')

# No empty line at the top of a page. The builder separates headings, figures, formulas and tables from the text with
# empty lines; when such a line lands first on a page, the first text line of that page is recorded in
# work/page-tops.json (without spaces, up to 60 characters) and the next build pass leaves the empty line out before
# the block that starts with it. A record stays while that line is still the first line of its page.
tops_file = W / 'page-tops.json'
old_tops = set(json.loads(tops_file.read_text())) if tops_file.exists() else set()
tops, empty_top = [], []

# Last page of every numbered chapter: at least a third full, i.e. ten lines (the department's 2026 template).
# The key keeps its old name, 'chapter_last_page_under_half'.
chapter_starts = sorted(v for k, v in mp.items() if re.match(r'^(\d+ |ВСТУП|ВИСНОВКИ|РЕКОМЕНДАЦІЇ|ПЕРЕЛІК ВИКОР)', k))
half_empty, overflow = [], []
with pdfplumber.open(str(pdf)) as doc:
    for i, page in enumerate(doc.pages, 1):
        chars = [c for c in page.chars if c['top'] > 50 and c.get('text', '').strip()]
        if not chars:
            continue
        if page.width < 700 and any(c['x0'] < 69 or c['x1'] > 569 or c['bottom'] > 790 for c in chars) and i > 1:
            overflow.append(i)
        if first_main <= i < refs_page:
            offset = min([c['top'] for c in chars] + [im['top'] for im in page.images]) - 56.7
            lines = [l for l in pages[i - 1].split('\n') if l.strip() and not l.strip().isdigit()]
            key = norm(lines[0])[:60] if lines else ''
            if key and (offset > 10 or key in old_tops):
                tops.append(key)
            if offset > 10 and (not key or key in old_tops):
                empty_top.append(i)      # recorded already, yet the empty line is still there: the builder could not match it
        if i + 1 in chapter_starts and i >= first_main:
            fill = (max(c['bottom'] for c in chars) - 56.7) / (841.9 - 113.4)
            if fill < 1 / 3:
                half_empty.append((i, round(fill, 2)))

d = Document(args.docx)
for name in ['Thesis Body', 'Thesis Heading 1', 'Thesis Heading 2', 'Thesis Caption', 'Thesis Reference']:
    st = d.styles[name]
    assert st.font.name == 'Times New Roman' and st.font.size.pt == 14 and st.paragraph_format.line_spacing == 1.5, name
for sec in d.sections:
    for value, target in [(sec.left_margin.mm, 25), (sec.right_margin.mm, 10), (sec.top_margin.mm, 20), (sec.bottom_margin.mm, 20)]:
        assert abs(value - target) < 0.05, (value, target)

result = {
    'pdf': str(pdf), 'pages_total': len(pages), 'pages_main': stats['pages_main'],
    'main_part_from_to': [first_main, refs_page - 1],
    'toc_verified': toc_ok and set(tops) == old_tops, 'chapter_last_page_under_half': half_empty,
    'pages_starting_with_empty_line': empty_top,
    'possible_margin_overflow_pages': overflow,
    'figures': manifest['figures'], 'tables': manifest['tables'], 'references': manifest['references'],
    'words': manifest['words'],
}
if args.update_map:
    tops_file.write_text(json.dumps(sorted(tops), ensure_ascii=False, indent=1) + '\n')
(W / 'audit-result.json').write_text(json.dumps(result, ensure_ascii=False, indent=1) + '\n')
(rd / 'all-text.txt').write_text('\n\n'.join(f'PAGE {i + 1}\n{t}' for i, t in enumerate(pages)))
print(json.dumps(result, ensure_ascii=False, indent=1))
