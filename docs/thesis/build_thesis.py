#!/usr/bin/env python3
"""Build the master's thesis explanatory note (DOCX) from content/*.json.

Run with the thesis venv:  ~/.venvs/thesis/bin/python docs/thesis/build_thesis.py
Format of the content files: CONTENT-FORMAT.md. Department rules: ../practice-report/format-checklist.json.
"""
import argparse
import datetime
import json
import re
from pathlib import Path

from docx import Document
from docx.enum.section import WD_ORIENT, WD_SECTION_START
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK, WD_TAB_ALIGNMENT, WD_TAB_LEADER
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Mm, Pt, RGBColor

R = Path(__file__).resolve().parent
C = R / 'content'
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--work-dir', default=str(R / 'work'))
parser.add_argument('--draft', action='store_true', help='allow uncited references while chapters are missing')
parser.add_argument('--skip', nargs='*', default=[], help='content files to leave out of a draft build')
parser.add_argument('--output', default=str(R.parent / 'ІК-52мп_ВащенкоДВ_Магістерська_дисертація.docx'))
args = parser.parse_args()
W = Path(args.work_dir)
W.mkdir(parents=True, exist_ok=True)
OUT = Path(args.output).resolve()

meta = json.loads((C / 'meta.json').read_text())
content_files = sorted(f for f in C.glob('[0-9][0-9]-*.json') if f.name not in args.skip)
blocks = []
for f in content_files:
    for b in json.loads(f.read_text()):
        b['_file'] = f.name
        blocks.append(b)
refs = {}
for f in sorted(C.glob('references*.json')):
    part = json.loads(f.read_text())
    dup = set(part) & set(refs)
    assert not dup, f'duplicate reference keys in {f.name}: {dup}'
    refs.update(part)

# ---------------------------------------------------------------- numbering
APPENDIX_LETTERS = 'АБВГДЕЖИКЛМНПРСТУФХЦШЩЮЯ'
labels = {}
chapter = None
counts = {}


def next_num(kind):
    key = (kind, chapter)
    counts[key] = counts.get(key, 0) + 1
    return f'{chapter}.{counts[key]}'


for b in blocks:
    t = b['type']
    if t == 'h1':
        m = re.match(r'^(\d+)\s', b['text'])
        chapter = m.group(1) if m else None
    elif t == 'appendix':
        assert b['letter'] in APPENDIX_LETTERS, b['letter']
        chapter = b['letter']
    elif t in ('table', 'figure', 'formula'):
        assert chapter is not None, f'{t} outside a numbered chapter: {b.get("caption") or b.get("expression")}'
        b['_num'] = next_num(t)
        label = {'table': 'tab:' + b.get('id', ''), 'figure': 'fig:' + b.get('key', ''), 'formula': 'eq:' + b.get('id', '')}[t]
        if label.split(':', 1)[1]:
            assert label not in labels, f'duplicate label {label}'
            labels[label] = b['_num']


def texts_of(b):
    """Yield (container, key) pairs for every text field of a block, in reading order."""
    t = b['type']
    if t in ('h1', 'h2', 'h3', 'p', 'note'):
        yield b, 'text'
    elif t == 'list':
        for i in range(len(b['items'])):
            yield b['items'], i
    elif t == 'table':
        yield b, 'caption'
        for i in range(len(b['headers'])):
            yield b['headers'], i
        for row in b['rows']:
            for i in range(len(row)):
                yield row, i
        if 'note' in b:
            yield b, 'note'
    elif t == 'figure':
        yield b, 'caption'
    elif t == 'formula':
        for i in range(len(b['explanation'])):
            yield b['explanation'], i
    elif t == 'appendix':
        yield b, 'title'


# Citation order follows the first mention in the text (DSTU 8302:2015 list order).
CITE = re.compile(r'\[(@[^\]]+)\]')
order = []
for b in blocks:
    for cont, k in texts_of(b):
        for m in CITE.finditer(cont[k]):
            for part in m.group(1).split(';'):
                key = part.strip().split(',')[0].strip()
                assert key.startswith('@'), (part, cont[k][:80])
                key = key[1:]
                assert key in refs, f'unknown reference key {key!r} in {b["_file"]}'
                if key not in order:
                    order.append(key)
unused = sorted(set(refs) - set(order))
if unused and args.draft:
    print('WARNING uncited references dropped:', unused)
    refs = {k: v for k, v in refs.items() if k in order}
else:
    assert not unused, f'references never cited: {unused}'
refnum = {k: i + 1 for i, k in enumerate(order)}


def compress(nums):
    nums = sorted(set(nums))
    out, i = [], 0
    while i < len(nums):
        j = i
        while j + 1 < len(nums) and nums[j + 1] == nums[j] + 1:
            j += 1
        out.append(f'{nums[i]}–{nums[j]}' if j - i >= 2 else ', '.join(str(n) for n in nums[i:j + 1]))
        i = j + 1
    return ', '.join(out)


def cite_repl(m):
    parts = [p.strip() for p in m.group(1).split(';')]
    if all(',' not in p for p in parts):
        return '[' + compress(refnum[p[1:]] for p in parts) + ']'
    out = []
    for p in parts:
        key, _, rest = p.partition(',')
        out.append(f'{refnum[key.strip()[1:]]}' + (f',{rest}' if rest else ''))
    return '[' + '; '.join(out) + ']'


LABEL = re.compile(r'\{((?:tab|fig|eq):[^}]+)\}')
mentioned = set()


def label_repl(m):
    assert m.group(1) in labels, f'unknown label {m.group(1)}'
    mentioned.add(m.group(1))
    return labels[m.group(1)]


stats_file = W / 'stats.json'
stats = json.loads(stats_file.read_text()) if stats_file.exists() else {}
stats.update({
    'figures': str(sum(b['type'] == 'figure' for b in blocks)),
    'tables': str(sum(b['type'] == 'table' for b in blocks)),
    'appendices': str(sum(b['type'] == 'appendix' for b in blocks) + len(meta.get('drawings', []))),
    'drawings': str(len(meta.get('drawings', []))),
    'references': str(len(order)),
})


def uk_count(n, one, few, many):
    """«83 джерела», «2 додатки», «11 додатків»: the noun agrees with the number."""
    n = int(n)
    if n % 10 == 1 and n % 100 != 11:
        word = one
    elif 2 <= n % 10 <= 4 and not 12 <= n % 100 <= 14:
        word = few
    else:
        word = many
    return f'{n} {word}'


stats['references_uk'] = uk_count(stats['references'], 'джерело', 'джерела', 'джерел')
stats['appendices_uk'] = uk_count(stats['appendices'], 'додаток', 'додатки', 'додатків')
STAT = re.compile(r'\{stat:(\w+)\}')


def stat_repl(m):
    return str(stats.get(m.group(1), '00'))


for b in blocks:
    for cont, k in texts_of(b):
        s = CITE.sub(cite_repl, cont[k])
        s = STAT.sub(stat_repl, s)
        cont[k] = LABEL.sub(label_repl, s)
for ab in meta['abstracts']:
    ab['paragraphs'] = [STAT.sub(stat_repl, x) for x in ab['paragraphs']]
unreferenced = sorted(set(labels) - mentioned)
assert not unreferenced, f'tables/figures/formulas never referenced in the text: {unreferenced}'
leftover = [cont[k] for b in blocks for cont, k in texts_of(b) if re.search(r'\[@|\{(tab|fig|eq):', cont[k])]
assert not leftover, leftover[:3]

# ---------------------------------------------------------------- formulas: LaTeX -> OMML (native Word equations) via pandoc
import hashlib
import subprocess
import zipfile
from lxml import etree

M_NS = 'http://schemas.openxmlformats.org/officeDocument/2006/math'
OMML_DIR = W / 'omml'
OMML_DIR.mkdir(exist_ok=True)


def latex_to_omml(tex):
    """Convert a LaTeX formula to an m:oMath element (cached by hash of the source)."""
    key = hashlib.sha256(tex.encode('utf-8')).hexdigest()[:16]
    cached = OMML_DIR / f'{key}.xml'
    if not cached.exists():
        md, out = OMML_DIR / f'{key}.md', OMML_DIR / f'{key}.docx'
        md.write_text('$$' + tex + '$$\n')
        subprocess.run(['pandoc', str(md), '-f', 'markdown', '-o', str(out)], check=True)
        with zipfile.ZipFile(out) as z:
            root = etree.fromstring(z.read('word/document.xml'))
        om = root.find(f'.//{{{M_NS}}}oMath')
        assert om is not None, f'pandoc produced no equation for {tex!r}'
        # Word draws equations at 11 pt unless the runs say otherwise; the body text is 14 pt.
        w = 'http://schemas.openxmlformats.org/wordprocessingml/2006/main'
        for r in om.iter(f'{{{M_NS}}}r'):
            rpr = r.find(f'{{{w}}}rPr')
            if rpr is None:
                rpr = etree.Element(f'{{{w}}}rPr')
                r.insert(1 if r.find(f'{{{M_NS}}}rPr') is not None else 0, rpr)
            for tag in ('sz', 'szCs'):
                e = rpr.find(f'{{{w}}}{tag}')
                if e is None:
                    e = etree.SubElement(rpr, f'{{{w}}}{tag}')
                e.set(f'{{{w}}}val', '28')
        cached.write_bytes(etree.tostring(om))
    return etree.fromstring(cached.read_bytes())


# ---------------------------------------------------------------- document and styles
d = Document()
for s in d.sections:
    s.page_width, s.page_height = Mm(210), Mm(297)
    s.left_margin, s.right_margin, s.top_margin, s.bottom_margin = Mm(25), Mm(10), Mm(20), Mm(20)
    s.header_distance = s.footer_distance = Mm(10)
normal = d.styles['Normal']
normal.font.name = 'Times New Roman'
normal.font.size = Pt(14)
normal.element.rPr.rFonts.set(qn('w:eastAsia'), 'Times New Roman')
normal.element.rPr.rFonts.set(qn('w:cs'), 'Times New Roman')


def make_style(name, align=WD_ALIGN_PARAGRAPH.JUSTIFY, indent=True, bold=False, spacing=1.5, size=14):
    st = d.styles.add_style(name, WD_STYLE_TYPE.PARAGRAPH)
    st.base_style = normal
    st.font.name = 'Times New Roman'
    st.font.size = Pt(size)
    st.font.bold = bold
    st.font.color.rgb = RGBColor(0, 0, 0)
    rpr = st.element.get_or_add_rPr()
    lang = OxmlElement('w:lang')
    lang.set(qn('w:val'), 'uk-UA')
    rpr.append(lang)
    st.font.element.rPr.rFonts.set(qn('w:eastAsia'), 'Times New Roman')
    st.font.element.rPr.rFonts.set(qn('w:cs'), 'Times New Roman')
    pf = st.paragraph_format
    pf.line_spacing = spacing
    pf.space_before = Pt(0)
    pf.space_after = Pt(0)
    pf.first_line_indent = Mm(12.5 if indent else 0)
    pf.alignment = align
    pf.widow_control = True
    st.element.get_or_add_pPr().append(OxmlElement('w:suppressAutoHyphens'))
    return st


make_style('Thesis Body')
h1 = make_style('Thesis Heading 1', align=WD_ALIGN_PARAGRAPH.CENTER, indent=False, bold=True)
h1.paragraph_format.page_break_before = True
h1.paragraph_format.keep_with_next = True
h2 = make_style('Thesis Heading 2', align=WD_ALIGN_PARAGRAPH.LEFT, bold=False)
h2.paragraph_format.keep_with_next = True
h3 = make_style('Thesis Heading 3', align=WD_ALIGN_PARAGRAPH.LEFT, bold=False)
h3.paragraph_format.keep_with_next = True
for st, lvl in [(h1, 0), (h2, 1), (h3, 2)]:
    x = OxmlElement('w:outlineLvl')
    x.set(qn('w:val'), str(lvl))
    st.element.get_or_add_pPr().append(x)
make_style('Thesis Caption', align=WD_ALIGN_PARAGRAPH.CENTER, indent=False)
make_style('Thesis Table', align=WD_ALIGN_PARAGRAPH.LEFT, indent=False, spacing=1.0)
make_style('Thesis Table Small', align=WD_ALIGN_PARAGRAPH.LEFT, indent=False, spacing=1.0, size=12)
_tiny = make_style('Thesis Table Tiny', align=WD_ALIGN_PARAGRAPH.LEFT, indent=False, spacing=1.0, size=10)
# The densest tables (10 pt, narrow columns) may hyphenate; every other style keeps suppressAutoHyphens.
for _e in _tiny.element.pPr.findall(qn('w:suppressAutoHyphens')):
    _tiny.element.pPr.remove(_e)
_settings = d.settings.element
if _settings.find(qn('w:autoHyphenation')) is None:
    _settings.append(OxmlElement('w:autoHyphenation'))
make_style('Thesis TOC', align=WD_ALIGN_PARAGRAPH.LEFT, indent=False)
make_style('Thesis Reference', align=WD_ALIGN_PARAGRAPH.JUSTIFY)
make_style('Thesis Front', align=WD_ALIGN_PARAGRAPH.LEFT, indent=False, spacing=1.0)


SUP_CHARS = '⁰¹²³⁴⁵⁶⁷⁸⁹⁻⁺'
SUP_MAP = str.maketrans(SUP_CHARS, '0123456789−+')
SUP_RE = re.compile('([' + SUP_CHARS + ']+)')


def add_text(p, text, bold=None, size=None):
    """Add text as runs; Unicode superscript digits (10⁻⁸) are set as real superscripts in the document font."""
    for i, part in enumerate(SUP_RE.split(text)):
        if not part:
            continue
        r = p.add_run(part.translate(SUP_MAP) if i % 2 else part)
        if i % 2:
            r.font.superscript = True
        if bold is not None:
            r.bold = bold
        if size:
            r.font.size = Pt(size)


def para(text='', style='Thesis Body', align=None, bold=None, size=None, before=None, after=None, indent=None, keep=None):
    p = d.add_paragraph(style=style)
    if text:
        add_text(p, text, bold, size)
    pf = p.paragraph_format
    if align is not None:
        pf.alignment = align
    if before is not None:
        pf.space_before = Pt(before)
    if after is not None:
        pf.space_after = Pt(after)
    if indent is not None:
        pf.first_line_indent = Mm(indent)
    if keep is not None:
        pf.keep_with_next = keep
    return p


_blank = None


def blank(keep=False):
    """One empty line of the main text (14 pt, 1.5 spacing). The standard allows no spacing before or after a
    paragraph, and the department template separates headings, figures, formulas and tables with empty paragraphs.
    Two empty lines never follow each other."""
    global _blank
    tail = next((e for e in reversed(d.element.body) if e.tag in (qn('w:p'), qn('w:tbl'))), None)
    if _blank is not None and tail is _blank._p:
        if keep:
            _blank.paragraph_format.keep_with_next = True
        return
    _blank = d.add_paragraph(style='Thesis Body')
    _blank.paragraph_format.first_line_indent = Mm(0)
    _blank.paragraph_format.keep_with_next = keep


def runs(p, parts):
    """Add (text, bold, underline) runs."""
    for text, bold, *rest in parts:
        r = p.add_run(text)
        r.bold = bold
        if rest and rest[0]:
            r.underline = True
    return p


def page_break():
    para().add_run().add_break(WD_BREAK.PAGE)


def no_borders(table):
    pr = table._tbl.tblPr
    borders = OxmlElement('w:tblBorders')
    for edge in ['top', 'left', 'bottom', 'right', 'insideH', 'insideV']:
        e = OxmlElement('w:' + edge)
        e.set(qn('w:val'), 'nil')
        borders.append(e)
    pr.append(borders)


def grid(table, size='4'):
    pr = table._tbl.tblPr
    borders = OxmlElement('w:tblBorders')
    for edge in ['top', 'left', 'bottom', 'right', 'insideH', 'insideV']:
        e = OxmlElement('w:' + edge)
        e.set(qn('w:val'), 'single')
        e.set(qn('w:sz'), size)
        e.set(qn('w:color'), '000000')
        borders.append(e)
    pr.append(borders)
    margins = OxmlElement('w:tblCellMar')
    for edge in ['top', 'bottom', 'left', 'right']:
        e = OxmlElement('w:' + edge)
        e.set(qn('w:w'), '40' if edge in ['top', 'bottom'] else '80')
        e.set(qn('w:type'), 'dxa')
        margins.append(e)
    pr.append(margins)


def fixed_layout(table, widths):
    table.autofit = False
    pr = table._tbl.tblPr
    lay = OxmlElement('w:tblLayout')
    lay.set(qn('w:type'), 'fixed')
    pr.append(lay)
    for c, w in zip(table.columns, widths):
        c.width = Mm(w)
    for row in table.rows:
        for c, w in zip(row.cells, widths):
            c.width = Mm(w)


# ---------------------------------------------------------------- title page (guide v1.3, Додаток 5)
st = meta['student']
TITLE = meta['title']
F = 'Thesis Front'
C_ = WD_ALIGN_PARAGRAPH.CENTER
para('НАЦІОНАЛЬНИЙ ТЕХНІЧНИЙ УНІВЕРСИТЕТ УКРАЇНИ', F, C_, True)
para('«КИЇВСЬКИЙ ПОЛІТЕХНІЧНИЙ ІНСТИТУТ', F, C_, True)
para('імені ІГОРЯ СІКОРСЬКОГО»', F, C_, True, after=10)
para(meta['faculty'], F, C_, True, after=10)
para(meta['department'], F, C_, True, after=18)
t = d.add_table(rows=1, cols=2)
no_borders(t)
fixed_layout(t, [95, 80])
left, right = t.rows[0].cells
left.paragraphs[0].style = F
left.paragraphs[0].add_run('«На правах рукопису»')
p = left.add_paragraph(style=F)
p.add_run('УДК ' + meta['udc'])
for i, line in enumerate(['ДО ЗАХИСТУ ДОПУЩЕНО:', 'Завідувач кафедри', '________ ' + meta['head_of_department'],
                          f'«___»_____________{meta["year"]} р.']):
    p = right.paragraphs[0] if i == 0 else right.add_paragraph(style=F)
    p.style = F
    p.paragraph_format.space_after = Pt(6)
    p.add_run(line)
para('', F, after=6)
para('Магістерська дисертація', F, C_, True, size=20, after=6)
para('на здобуття ступеня магістра', F, C_, True, after=8)
para('за освітньо-професійною програмою', F, C_, True)
para(f'«{meta["programme"]}»', F, C_, True, after=8)
p = para('', F, C_, after=8)
runs(p, [('зі спеціальності ', True), (meta['speciality_code'] + ' ', False), (f'«{meta["speciality"]}»', True)])
p = para('', F, C_, after=14)
runs(p, [('на тему: «' + TITLE + '»', True)])


def signed(label, lines, after=10):
    para(label, F)
    for i, line in enumerate(lines):
        p = para(line, F, after=after if i == len(lines) - 1 else 0)
        if i == len(lines) - 1:
            p.paragraph_format.tab_stops.add_tab_stop(Mm(175), WD_TAB_ALIGNMENT.RIGHT)
            p.add_run('\t__________')


signed('Виконав:', [f'студент {st["course"]} курсу, групи {st["group"]}', st['full_name']])
sup = meta['supervisor']
signed('Керівник:', [sup['position'], sup['full_name']])
rev = meta['reviewer']
signed('Рецензент:', [rev['position'], rev['full_name']], after=12)
para(f'Київ — {meta["year"]} року', F, C_, before=96)

# ---------------------------------------------------------------- declaration of academic integrity (2026 template)
page_break()
para('Декларація про дотримання академічної доброчесності', F, C_, True, after=16)
for _t in [
        f'Я, {st["full_name"]}, підтверджую, що магістерська дисертація на тему: «{TITLE}» виконана мною самостійно '
        'з дотриманням принципів академічної доброчесності.',
        'Під час підготовки дисертації всі використані джерела та запозичені матеріали належним чином зазначено. '
        'Використання інструментів штучного інтелекту, якщо воно мало місце, не підміняло мого власного інтелектуального '
        'внеску в постановку та виконання завдань, аналіз та інтерпретацію отриманих результатів і формулювання висновків.',
        'Підтверджую, що під час виконання дисертації дотримувався Політики використання штучного інтелекту для академічної '
        'діяльності в КПІ ім. Ігоря Сікорського та Положення про систему забезпечення академічної доброчесності в Національному '
        'технічному університеті України «Київський політехнічний інститут імені Ігоря Сікорського».']:
    para(_t, size=12)
p = para('', align=C_, size=12, indent=False, before=10, after=4)
for _txt, _sup in [('Характер використання інструментів штучного інтелекту', False), ('1', True),
                   (' під час підготовки змісту або представлення результатів магістерської дисертації (за наявності):', False)]:
    _r = p.add_run(_txt)
    _r.italic = True
    _r.font.size = Pt(12)
    _r.font.superscript = _sup
# The statement itself is the student's: meta.json keeps it (a visible placeholder until it is written).
para(meta.get('ai_use', '[заповнює студент: характер використання інструментів штучного інтелекту]'), size=12)
para('Усвідомлюю, що незазначення використання інструментів штучного інтелекту у випадках, коли таке використання вплинуло '
     'на зміст або результати магістерської дисертації, може становити порушення академічної доброчесності. Підтверджую, що '
     'критично перевірив результати, отримані з використанням інструментів штучного інтелекту, та несу відповідальність за зміст '
     'магістерської дисертації незалежно від використаних під час її підготовки інструментів.', size=12, before=10)
p = para('Дата: ______________', F, before=14, size=12)
p.paragraph_format.tab_stops.add_tab_stop(Mm(110))
p.add_run('\tПідпис: ______________').font.size = Pt(12)
# the template's footnote on the kinds of use (python-docx has no footnotes: a rule and small text at the foot of the text)
para('_______________________', F, before=10, size=10)
for _head, _body in [
        ('1 Характер використання ШІ:', ''),
        ('Допоміжне', ' — використання, яке не передбачає створення змісту роботи: мовне та стилістичне редагування, перевірка '
         'граматики, переклад, форматування, допомога з пошуковими запитами. Таке використання достатньо загалом задекларувати.'),
        ('Змістовне', ' — використання ШІ як інструменту роботи зі змістом: узагальнення літератури, допомога в аналізі даних, '
         'побудові графіків, написанні чи налагодженні коду, проведенні розрахунків, створенні схем тощо. У декларації коротко '
         'зазначаються мета та характер такого використання.'),
        ('Створення матеріалів', ' — використання ШІ для створення матеріалів, які безпосередньо увійшли до магістерської '
         'дисертації: згенерований текст, програмний код, зображення, моделі, результати аналізу тощо. Таке використання додатково '
         'зазначається у відповідній частині кваліфікаційної роботи (розділі, підписі до рисунка, примітці тощо).')]:
    p = para('', F, WD_ALIGN_PARAGRAPH.JUSTIFY, size=10)
    _r = p.add_run(_head)
    _r.bold = bool(_body)
    _r.font.size = Pt(10)
    if _body:
        p.add_run(_body).font.size = Pt(10)


# ---------------------------------------------------------------- task (guide v1.3, Додаток 1)
task = meta['task']
# The declaration fills its page, so the break sits on this paragraph: an empty paragraph carrying it
# would not fit under the footnote and would leave a blank page.
para('Національний технічний університет України', F, C_, True, after=4).paragraph_format.page_break_before = True
para('«Київський політехнічний інститут імені Ігоря Сікорського»', F, C_, True, after=4)
para(meta['faculty'], F, C_, True, after=4)
para(meta['department'], F, C_, True, after=8)
para('Рівень вищої освіти — другий (магістерський)', F, after=4)
para(f'Спеціальність — {meta["speciality_code"]} «{meta["speciality"]}»', F, after=4)
p = para(f'Освітньо-професійна програма «{meta["programme"]}»', F, after=12)
p.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
for i, line in enumerate(['ЗАТВЕРДЖУЮ', 'Завідувач кафедри', '_______ ' + meta['head_of_department'], f'«___»_____________{meta["year"]} р.']):
    p = para(line, F, after=4)
    p.paragraph_format.left_indent = Mm(100)
para('', F)
para('ЗАВДАННЯ', F, C_, True)
para('на магістерську дисертацію студенту', F, C_, True)
para(st['full_name_dative'], F, C_, True, after=10)


def task_item(num, label, value, underline=False):
    p = para('', F, WD_ALIGN_PARAGRAPH.JUSTIFY, after=8)
    runs(p, [(f'{num}. {label}', False), (value, False, underline)])


task_item(1, 'Тема дисертації ', f'«{TITLE}», науковий керівник дисертації {sup["full_name"]}, {sup["degree_short"]}, '
          f'затверджені наказом по університету від {task["order_date"]} № {task["order_number"]}')
task_item(2, 'Термін подання студентом дисертації ', task['deadline'])
task_item(3, 'Об’єкт дослідження: ', task['object'])
task_item(4, 'Вихідні дані: ', task['input_data'])
task_item(5, 'Перелік завдань, які потрібно розробити: ', task['tasks'])
task_item(6, 'Орієнтовний перелік графічного (ілюстративного) матеріалу: ', task['graphics'])
task_item(7, 'Орієнтовний перелік публікацій: ', task['publications'])
task_item(8, 'Дата видачі завдання ', task['issued'])
para('Календарний план', F, C_, before=6, keep=True)
t = d.add_table(rows=1, cols=4)
grid(t)
widths = [12, 93, 45, 25]
hdr = ['№ з/п', 'Назва етапів виконання магістерської дисертації', 'Термін виконання етапів магістерської дисертації', 'Примітка']
plan = task['plan']
for ri, row in enumerate([hdr] + [[f'{i + 1}.', s, term, note] for i, (s, term, note) in enumerate(plan)]):
    cells = t.rows[0].cells if ri == 0 else t.add_row().cells
    for ci, txt in enumerate(row):
        cp = cells[ci].paragraphs[0]
        cp.style = 'Thesis Table Small'
        cp.add_run(txt)
        if ri == 0:
            cp.paragraph_format.alignment = C_
        cells[ci].vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
fixed_layout(t, widths)
para('', F, after=12)
for label, name in [('Студент', st['signature_name']), ('Науковий керівник', sup['signature_name'])]:
    p = para('', F, after=12)
    p.paragraph_format.left_indent = Mm(12.5)
    p.paragraph_format.tab_stops.add_tab_stop(Mm(165), WD_TAB_ALIGNMENT.RIGHT)
    p.add_run(f'{label}\t{name}')

# ---------------------------------------------------------------- abstracts
for ab in meta['abstracts']:
    p = para(ab['heading'], 'Thesis Heading 1')
    p.paragraph_format.page_break_before = True
    blank(keep=True)
    para(ab['paragraphs'][0])
    # Key words in capitals right after the counts; left-aligned so justification does not stretch the gaps.
    p = para('', 'Thesis Body', align=WD_ALIGN_PARAGRAPH.LEFT)
    p.add_run(ab['keywords'].rstrip('.') + '.')
    for text in ab['paragraphs'][1:]:
        para(text)

# ---------------------------------------------------------------- main section with page numbers
sec = d.add_section(WD_SECTION_START.NEW_PAGE)
sec.page_width, sec.page_height = Mm(210), Mm(297)
sec.left_margin, sec.right_margin, sec.top_margin, sec.bottom_margin = Mm(25), Mm(10), Mm(20), Mm(20)
sec.header_distance = sec.footer_distance = Mm(10)
sec.header.is_linked_to_previous = False
hp = sec.header.paragraphs[0]
hp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
r = hp.add_run()
r.font.name = 'Times New Roman'
r.font.size = Pt(14)
for kind, text in [('begin', None), ('instr', ' PAGE '), ('separate', None), ('text', '2'), ('end', None)]:
    if kind == 'instr':
        e = OxmlElement('w:instrText')
        e.set(qn('xml:space'), 'preserve')
        e.text = text
    elif kind == 'text':
        e = OxmlElement('w:t')
        e.text = text
    else:
        e = OxmlElement('w:fldChar')
        e.set(qn('w:fldCharType'), kind)
    r._r.append(e)
# The first section header stays empty: the title, task and abstracts count but show no number (rule P02).
d.sections[0].header.is_linked_to_previous = False

# Static table of contents with measured page numbers (two-pass: build → render → audit --update-map → build).
toc_items = [b for b in blocks if b['type'] in ('h1', 'h2', 'appendix')]
_refs_entry = {'type': 'h1', 'text': 'ПЕРЕЛІК ВИКОРИСТАНИХ ДЖЕРЕЛ'}
ABBR_HEADING = 'ПЕРЕЛІК СКОРОЧЕНЬ ТА УМОВНИХ ПОЗНАЧЕНЬ'
_first_app = next((i for i, b in enumerate(toc_items) if b['type'] == 'appendix'), len(toc_items))
toc_items.insert(_first_app, _refs_entry)
toc_items.insert(0, {'type': 'h1', 'text': ABBR_HEADING})
toc_items += [{'type': 'drawing', 'letter': a, 'title': t, 'sheet': i + 1} for i, (a, t) in enumerate(meta.get('drawings', []))]
page_map_file = W / 'page-map.json'
page_map = json.loads(page_map_file.read_text()) if page_map_file.exists() else {}


def toc_text(b):
    if b['type'] in ('appendix', 'drawing'):
        return f'ДОДАТОК {b["letter"]} {b["title"]}'
    return b['text']


p = para('ЗМІСТ', 'Thesis Heading 1')
p.paragraph_format.page_break_before = False
blank(keep=True)
for idx, b in enumerate(toc_items):
    p = para('', 'Thesis TOC')
    pf = p.paragraph_format
    pf.left_indent = Mm(0)
    pf.right_indent = Mm(10)
    pf.tab_stops.add_tab_stop(Mm(175), WD_TAB_ALIGNMENT.RIGHT, WD_TAB_LEADER.DOTS)
    if b['type'] == 'drawing':
        p.add_run(toc_text(b) + '\t' + str(int(stats.get('pages_total', 0)) + b['sheet']))
        continue
    link = OxmlElement('w:hyperlink')
    link.set(qn('w:anchor'), f'heading_{idx}')
    rr = OxmlElement('w:r')
    tt = OxmlElement('w:t')
    tt.text = toc_text(b)
    tt.set(qn('xml:space'), 'preserve')
    rr.append(tt)
    link.append(rr)
    p._p.append(link)
    p.add_run('\t' + str(page_map.get(toc_text(b), '00')))

hid = 0


def bookmark(p):
    global hid
    s = OxmlElement('w:bookmarkStart')
    s.set(qn('w:id'), str(hid))
    s.set(qn('w:name'), f'heading_{hid}')
    p._p.insert(0, s)
    e = OxmlElement('w:bookmarkEnd')
    e.set(qn('w:id'), str(hid))
    p._p.append(e)
    hid += 1


# Abbreviations list (two columns, alphabetical).
abbr = meta['abbreviations']
bookmark(para(ABBR_HEADING, 'Thesis Heading 1'))
blank(keep=True)
for short, full in abbr:
    para(f'{short} — {full}')

# ---------------------------------------------------------------- body
last = None
layout_file = W / 'layout.json'
layout = json.loads(layout_file.read_text()) if layout_file.exists() else {}


def references_list():
    p = para('ПЕРЕЛІК ВИКОРИСТАНИХ ДЖЕРЕЛ', 'Thesis Heading 1')
    bookmark(p)
    blank(keep=True)
    for i, key in enumerate(order, 1):
        p = para(f'{i}. {refs[key]}', 'Thesis Reference')
        p.paragraph_format.keep_together = True


refs_done = False
VOWELS = set('аеєиіїоуюяАЕЄИІЇОУЮЯ')


def soft_hyphenate(text, min_len=8):
    """Insert soft hyphens (U+00AD) into long Cyrillic words of table cells so that a narrow cell breaks the word
    with a hyphen instead of cutting it anywhere. Break points: before a single consonant between vowels (ро-бота)
    and between two consonants that stand between vowels (вис-новки); at least three letters stay on either side."""
    def fix(m):
        w = m.group(0)
        out = []
        for i in range(3, len(w) - 2):
            a, b = w[i - 1], w[i]
            if b in 'ьЬ’' or a == '’' or (a in 'дД' and b in 'жзЖЗ'):
                continue
            vcv = a in VOWELS and b not in VOWELS and w[i + 1] in VOWELS
            vccv = i >= 2 and w[i - 2] in VOWELS and a not in VOWELS and b not in VOWELS and w[i + 1] in VOWELS
            if vcv or vccv:
                out.append(i)
        for i in reversed(out):
            w = w[:i] + '\u00ad' + w[i:]
        return w
    return re.sub(r'[А-Яа-яІіЇїЄєҐґ’]{%d,}' % min_len, fix, text)


FIG_SIZES = json.loads((R / 'figures' / 'sizes.json').read_text()) if (R / 'figures' / 'sizes.json').exists() else {}
make_style('Thesis Code', align=WD_ALIGN_PARAGRAPH.LEFT, indent=False, spacing=1.0, size=10)
for _n in ('Thesis Code',):
    d.styles[_n].font.name = 'Courier New'
    d.styles[_n].font.element.rPr.rFonts.set(qn('w:eastAsia'), 'Courier New')
    d.styles[_n].font.element.rPr.rFonts.set(qn('w:cs'), 'Courier New')

HEADINGS = ('h1', 'h2', 'h3')
# First lines of the pages that began with an empty line in the previous render (measured by audit_thesis.py):
# the block that starts with such a line gets no empty line above it.
_tops_file = W / 'page-tops.json'
PAGE_TOPS = set(json.loads(_tops_file.read_text())) if _tops_file.exists() else set()


def opens_page(b):
    if b is None or not PAGE_TOPS:
        return False
    if b['type'] in ('h2', 'h3', 'p'):
        text = b['text']
    elif b['type'] == 'table':
        text = f'Таблиця {b["_num"]} – {b["caption"]}'
    elif b['type'] == 'figure':
        text = f'Рисунок {b["_num"]} – {b["caption"]}'
    else:
        return False
    text = re.sub(r'\s+', '', text)
    return any(text.startswith(k) for k in PAGE_TOPS)


for bi, b in enumerate(blocks):
    t = b['type']
    nxt = blocks[bi + 1] if bi + 1 < len(blocks) else None
    # nothing follows on the page (a new chapter, an appendix, the end, a heading that opens the next page):
    # no trailing empty line that could open a blank page or stand first on a page
    closes = nxt is None or nxt['type'] in ('h1', 'appendix') or opens_page(nxt)
    if t == 'appendix' and not refs_done:
        references_list()
        refs_done = True
    if t in ('h1', 'h2', 'h3'):
        style = {'h1': 'Thesis Heading 1', 'h2': 'Thesis Heading 2', 'h3': 'Thesis Heading 3'}[t]
        # one empty line between a heading and the text on either side, none between two headings
        if t != 'h1' and not (last is not None and last['type'] in HEADINGS) and not opens_page(b):
            blank()
        p = para(b['text'], style)
        if t in ('h1', 'h2'):
            bookmark(p)
        if not (nxt is not None and nxt['type'] in ('h2', 'h3')):
            blank(keep=True)
    elif t == 'appendix':
        p = para(f'ДОДАТОК {b["letter"]}', 'Thesis Heading 1')
        bookmark(p)
        para(f'({b["category"]})', 'Thesis Caption', keep=True)
        para(b['title'], 'Thesis Caption', keep=True)
        blank(keep=True)
    elif t == 'p':
        p = para(b['text'])
    elif t == 'note':
        p = para('Примітка. ' + b['text'][:1].upper() + b['text'][1:])
    elif t == 'code':
        blank()
        for li, line in enumerate(b['text'].split('\n')):
            p = para(line if line else ' ', 'Thesis Code')
            p.paragraph_format.keep_together = True
        if not closes:
            blank()
    elif t == 'list':
        for i, item in enumerate(b['items']):
            p = para('– ' + item)
            p.paragraph_format.keep_with_next = False
    elif t == 'table':
        cell_style = 'Thesis Table Small'  # the 2026 template: the same size in every table, 12 pt
        p = para(f'Таблиця {b["_num"]} – {b["caption"]}', align=WD_ALIGN_PARAGRAPH.LEFT, keep=True)
        ncol = len(b['headers'])
        widths = b.get('widths') or [175 / ncol] * ncol
        assert len(widths) == ncol and sum(widths) <= 175.5, (b['caption'], widths)
        tb = d.add_table(rows=1, cols=ncol)
        tb.alignment = WD_TABLE_ALIGNMENT.CENTER
        grid(tb)
        rows = [b['headers']] + b['rows']
        for ri, rowdata in enumerate(rows):
            assert len(rowdata) == ncol, (b['caption'], rowdata)
            row = tb.rows[0] if ri == 0 else tb.add_row()
            trpr = row._tr.get_or_add_trPr()
            trpr.append(OxmlElement('w:cantSplit'))
            if ri == 0:
                trpr.append(OxmlElement('w:tblHeader'))
            for c, txt in zip(row.cells, rowdata):
                c.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
                lines = str(txt).split('\n')
                for li, line in enumerate(lines):
                    cp = c.paragraphs[0] if li == 0 else c.add_paragraph()
                    cp.style = cell_style
                    add_text(cp, soft_hyphenate(line))  # the template sets table headings in regular type
                    if ri == 0:
                        cp.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.CENTER
                    # Short tables never split unless 'split' is set; 'keep' holds a longer one together.
                    cp.paragraph_format.keep_with_next = (ri == 0 or (len(rows) <= 6 and not b.get('split'))
                                                        or bool(b.get('keep'))
                                                        or (ri == len(rows) - 1 and bool(b.get('note'))))
        fixed_layout(tb, widths)
        if b.get('note'):
            # The note stands at the end of the table above its closing line: one cell across all columns.
            row = tb.add_row()
            cell = row.cells[0].merge(row.cells[-1])
            for extra in cell.paragraphs[1:]:
                extra._p.getparent().remove(extra._p)
            cp = cell.paragraphs[0]
            for r_ in list(cp.runs):
                r_._r.getparent().remove(r_._r)
            cp.style = cell_style
            cp.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
            cp.paragraph_format.first_line_indent = Mm(12.5)
            cp.paragraph_format.keep_with_next = False
            add_text(cp, 'Примітка. ' + b['note'][:1].upper() + b['note'][1:])
        if not closes:
            blank()
    elif t == 'figure':
        path = R / 'figures' / f'{b["key"]}.png'
        assert path.exists(), path
        if not opens_page(b):
            blank()
        p = para('', 'Thesis Caption', keep=True)
        natural = FIG_SIZES.get(b['key'], {}).get('width_mm', 165)
        pic = p.add_run().add_picture(str(path), width=Mm(b.get('width_mm') or min(natural, 168)))
        pic._inline.docPr.set('descr', b['caption'])
        pic._inline.docPr.set('name', b['key'])
        p = para(f'Рисунок {b["_num"]} – {b["caption"]}', 'Thesis Caption')
        p.paragraph_format.keep_together = True
        if not closes:
            blank()
    elif t == 'formula':
        blank()
        p = para('', indent=0, keep=bool(b['explanation']))
        pf = p.paragraph_format
        pf.tab_stops.add_tab_stop(Mm(87.5), WD_TAB_ALIGNMENT.CENTER)
        pf.tab_stops.add_tab_stop(Mm(175), WD_TAB_ALIGNMENT.RIGHT)
        if b.get('latex'):
            p.add_run('\t')
            p._p.append(latex_to_omml(b['latex']))
            p.add_run('\t(' + b['_num'] + ')')
        else:
            p.add_run('\t' + b['expression'] + '\t(' + b['_num'] + ')')
        # an empty line under the formula too: before the explanation, or before the text when there is none
        if b['explanation']:
            blank(keep=True)
        elif not closes:
            blank()
        for j, expl in enumerate(b['explanation']):
            text = ('де ' if j == 0 and not expl.startswith('де ') else '') + expl
            p = para('', indent=12.5 if j == 0 else 0, keep=j < len(b['explanation']) - 1)
            # $...$ segments become inline Word equations, the rest stays text.
            for k, part in enumerate(re.split(r'\$([^$]+)\$', text)):
                if k % 2:
                    p._p.append(latex_to_omml(part))
                elif part:
                    p.add_run(part)
    else:
        raise ValueError(t)
    if str(bi) in layout.get('page_break_before', []):
        p.paragraph_format.page_break_before = True
    last = b

if not refs_done:
    references_list()
settings = d.settings.element
u = OxmlElement('w:updateFields')
u.set(qn('w:val'), 'true')
settings.append(u)
cp = d.core_properties
cp.author = st['full_name']
cp.title = 'Магістерська дисертація'
cp.subject = TITLE
cp.last_modified_by = st['short_name']
# python-docx's template carries its own description and a 2013 timestamp
cp.comments = ''
cp.created = cp.modified = datetime.datetime.now().replace(microsecond=0)
OUT.parent.mkdir(exist_ok=True)
d.save(OUT)

words = sum(len(cont[k].split()) for b in blocks for cont, k in texts_of(b))
manifest = {
    'output': str(OUT),
    'files': [f.name for f in content_files],
    'blocks': len(blocks),
    'words': words,
    'tables': sum(b['type'] == 'table' for b in blocks),
    'figures': sum(b['type'] == 'figure' for b in blocks),
    'formulas': sum(b['type'] == 'formula' for b in blocks),
    'references': len(order),
    'toc': [toc_text(b) for b in toc_items if b['type'] != 'drawing'],
}
(W / 'build-manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
print(json.dumps({k: v for k, v in manifest.items() if k != 'toc'}, ensure_ascii=False))
