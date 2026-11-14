from pathlib import Path
from copy import deepcopy
import json,re,zipfile,hashlib,sys
from lxml import etree
from docx import Document
from docx.shared import Mm,Pt,RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH,WD_BREAK,WD_TAB_ALIGNMENT,WD_TAB_LEADER
from docx.enum.section import WD_SECTION_START
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.table import WD_TABLE_ALIGNMENT,WD_CELL_VERTICAL_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
import argparse
parser=argparse.ArgumentParser(description='Build the practice report from validated JSON blocks and the retained title template.')
parser.add_argument('--work-dir',default='/private/tmp/practice-report-v2')
parser.add_argument('--output',default=str(Path(__file__).resolve().parent.parent/'ІК-52мп_ВащенкоДВ_Звіт_з_практики_v2.docx'))
args=parser.parse_args()
R=Path(__file__).resolve().parent
B=Path(args.work_dir);B.mkdir(parents=True,exist_ok=True)
OUT=Path(args.output).resolve()
assert OUT.name != 'ІК-52мп_ВащенкоДВ_Звіт_з_практики.docx', 'Preserve original report'
REF=Path('/Users/dimonchik/Downloads/Титульний аркуш звіту з практики.docx')
raw=REF.read_bytes(); assert hashlib.sha256(raw).hexdigest()=='73e2270ef726cc04efa83cceaf78ced48741c37bea2ce55e91814313ce113e67'
blocks=json.loads((R/'report-content.json').read_text())
used=[b for b in blocks if b['type']=='reference']
(B/'assembled.json').write_text(json.dumps(blocks,ensure_ascii=False,indent=2))
d=Document(REF)
# Replace only editable title slots, retaining paragraph/run properties.
def replace_slot(p,text):
 if p.runs:
  p.runs[0].text=text
  for r in p.runs[1:]:r.text=''
  for r in p.runs:r.font.highlight_color=None
 else:p.add_run(text)
replace_slot(d.paragraphs[14],'про переддипломну практику')
replace_slot(d.paragraphs[17],'на ТОВ «Сейлзап», м. Чернівці')
replace_slot(d.tables[0].cell(0,0).paragraphs[2],'Мочалов Д. Ю.   __________')
replace_slot(d.tables[0].cell(0,1).paragraphs[0],'Студент 2 курсу, групи ІК-52мп')
replace_slot(d.tables[0].cell(0,1).paragraphs[2],'Ващенко Д. В.   __________')
# Body style isolated from all template styles.
def make_style(name,base='Normal',align=WD_ALIGN_PARAGRAPH.JUSTIFY,indent=True,bold=False):
 st=d.styles.add_style(name,WD_STYLE_TYPE.PARAGRAPH)
 st.base_style=d.styles[base];st.font.name='Times New Roman';st.font.size=Pt(14);st.font.color.rgb=RGBColor(0,0,0);st.font.bold=bold
 st.element.get_or_add_rPr().append(OxmlElement('w:lang'));st.element.rPr[-1].set(qn('w:val'),'uk-UA')
 st.font.element.rPr.rFonts.set(qn('w:eastAsia'),'Times New Roman');st.font.element.rPr.rFonts.set(qn('w:cs'),'Times New Roman')
 pf=st.paragraph_format;pf.line_spacing=1.5;pf.space_before=Pt(0);pf.space_after=Pt(0);pf.first_line_indent=Mm(12.5 if indent else 0);pf.alignment=align;pf.widow_control=True
 sup=OxmlElement('w:suppressAutoHyphens');st.element.get_or_add_pPr().append(sup)
 return st
make_style('Report Body')
h1=make_style('Report Heading 1',align=WD_ALIGN_PARAGRAPH.CENTER,indent=False,bold=True);h1.paragraph_format.page_break_before=True;h1.paragraph_format.keep_with_next=True;h1.paragraph_format.space_after=Pt(21)
h2=make_style('Report Heading 2',align=WD_ALIGN_PARAGRAPH.LEFT,bold=True);h2.paragraph_format.keep_with_next=True;h2.paragraph_format.space_before=Pt(21);h2.paragraph_format.space_after=Pt(21)
for st,l in [(h1,0),(h2,1)]:
 x=OxmlElement('w:outlineLvl');x.set(qn('w:val'),str(l));st.element.get_or_add_pPr().append(x)
make_style('Report Caption',align=WD_ALIGN_PARAGRAPH.CENTER,indent=False)
make_style('Report Table',align=WD_ALIGN_PARAGRAPH.LEFT,indent=False)
make_style('Report TOC',align=WD_ALIGN_PARAGRAPH.LEFT,indent=False)
make_style('Report Reference',align=WD_ALIGN_PARAGRAPH.LEFT,indent=False)
# Section boundary: preserve title geometry; body follows the department's text standard.
sec=d.add_section(WD_SECTION_START.NEW_PAGE);sec.page_width=Mm(210);sec.page_height=Mm(297);sec.left_margin=Mm(25);sec.right_margin=Mm(10);sec.top_margin=Mm(20);sec.bottom_margin=Mm(20);sec.header_distance=Mm(10);sec.footer_distance=Mm(10)
sec.header.is_linked_to_previous=False;sec.footer.is_linked_to_previous=False;sec.different_first_page_header_footer=False
hp=sec.header.paragraphs[0];hp.alignment=WD_ALIGN_PARAGRAPH.RIGHT
hp.paragraph_format.space_after=Pt(0)
r=hp.add_run();r.font.name='Times New Roman';r.font.size=Pt(14)
f=OxmlElement('w:fldChar');f.set(qn('w:fldCharType'),'begin');r._r.append(f)
i=OxmlElement('w:instrText');i.set(qn('xml:space'),'preserve');i.text=' PAGE ';r._r.append(i)
f=OxmlElement('w:fldChar');f.set(qn('w:fldCharType'),'separate');r._r.append(f)
t=OxmlElement('w:t');t.text='2';r._r.append(t)
f=OxmlElement('w:fldChar');f.set(qn('w:fldCharType'),'end');r._r.append(f)
# Continuous numbering, title counts as page 1.
pg=sec._sectPr.find(qn('w:pgNumType'))
if pg is not None:sec._sectPr.remove(pg)
# Generated static TOC uses measured page numbers and navigation bookmarks.
headings=[b for b in blocks if b['type'] in ['h1','h2']]
page_map_file=B/'page-map.json' if (B/'page-map.json').exists() else R/'report-page-map.json'
page_map=json.loads(page_map_file.read_text()) if page_map_file.exists() else {}
p=d.add_paragraph('ЗМІСТ','Report Heading 1');p.paragraph_format.page_break_before=False
for idx,b in enumerate(headings):
 p=d.add_paragraph(style='Report TOC');p.paragraph_format.left_indent=Mm(7 if b['type']=='h2' else 0);p.paragraph_format.right_indent=Mm(9)
 p.paragraph_format.tab_stops.add_tab_stop(Mm(175),WD_TAB_ALIGNMENT.RIGHT,WD_TAB_LEADER.DOTS)
 link=OxmlElement('w:hyperlink');link.set(qn('w:anchor'),f'heading_{idx}')
 r=OxmlElement('w:r');t=OxmlElement('w:t');t.text=b['text'];r.append(t);link.append(r);p._p.append(link)
 p.add_run('\t'+str(page_map.get(b['text'],'00')))
# Optional manual layout page breaks added only when needed after rendering.
layout_file=B/'layout.json' if (B/'layout.json').exists() else R/'report-layout.json'
layout=json.loads(layout_file.read_text()) if layout_file.exists() else {}
chapter=0;tblcounts={};figcounts={};formcounts={};hid=0
for bi,b in enumerate(blocks):
 typ=b['type']
 if typ in ['h1','h2']:
  p=d.add_paragraph(b['text'],'Report Heading 1' if typ=='h1' else 'Report Heading 2')
  if bi>0 and blocks[bi-1]['type'] in ['h1','h2']:
   d.paragraphs[-2].paragraph_format.space_after=Pt(0)
   p.paragraph_format.space_before=Pt(0)
  if typ=='h1' and re.match(r'^\d',b['text']): chapter=int(b['text'].split()[0])
  start=OxmlElement('w:bookmarkStart');start.set(qn('w:id'),str(hid));start.set(qn('w:name'),f'heading_{hid}');p._p.insert(0,start)
  end=OxmlElement('w:bookmarkEnd');end.set(qn('w:id'),str(hid));p._p.append(end);hid+=1
 elif typ in ['p','reference']:
  p=d.add_paragraph(b['text'],'Report Body' if typ=='p' else 'Report Reference')
  if typ=='reference':p.paragraph_format.keep_together=True
 elif typ=='table':
  tblcounts[chapter]=tblcounts.get(chapter,0)+1
  cap=b['caption'] if b['caption'].startswith('Таблиця') else f"Таблиця {chapter}.{tblcounts[chapter]} – {b['caption']}"
  p=d.add_paragraph(cap,'Report Body');p.paragraph_format.alignment=WD_ALIGN_PARAGRAPH.LEFT;p.paragraph_format.keep_with_next=True;p.paragraph_format.space_before=Pt(21)
  t=d.add_table(rows=1,cols=len(b['headers']));t.alignment=WD_TABLE_ALIGNMENT.CENTER;t.autofit=False
  widths=[58,117] if len(b['headers'])==2 else ([45,63,67] if chapter!=6 else [45,25,105])
  if chapter==4 and tblcounts[chapter]==2:widths=[36,66,73]
  if chapter==5:widths=[47,75,53]
  if chapter==7:widths=[42,133]
  for c,w in zip(t.columns,widths):c.width=Mm(w)
  pr=t._tbl.tblPr
  borders=OxmlElement('w:tblBorders')
  for edge in ['top','left','bottom','right','insideH','insideV']:
   e=OxmlElement('w:'+edge);e.set(qn('w:val'),'single');e.set(qn('w:sz'),'4');e.set(qn('w:color'),'000000');borders.append(e)
  pr.append(borders)
  margins=OxmlElement('w:tblCellMar')
  for edge in ['top','bottom','left','right']:
   e=OxmlElement('w:'+edge);e.set(qn('w:w'),'60' if edge in ['top','bottom'] else '90');e.set(qn('w:type'),'dxa');margins.append(e)
  pr.append(margins)
  for ri,rowdata in enumerate([b['headers']]+b['rows']):
   row=t.rows[0] if ri==0 else t.add_row()
   trpr=row._tr.get_or_add_trPr();trpr.append(OxmlElement('w:cantSplit'))
   if ri==0:trpr.append(OxmlElement('w:tblHeader'))
   for c,txt,w in zip(row.cells,rowdata,widths):
    c.width=Mm(w);c.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
    cp=c.paragraphs[0];cp.style='Report Table';run=cp.add_run(txt);run.bold=ri==0
    cp.paragraph_format.keep_with_next=(ri<len(b['rows'])) if chapter==2 else ri==0
  p=d.add_paragraph(style='Report Body');p.paragraph_format.line_spacing=1;p.paragraph_format.space_after=Pt(0);p.paragraph_format.space_before=Pt(0);p.paragraph_format.first_line_indent=Mm(0);p.add_run().font.size=Pt(1)
 elif typ=='figure':
  path=R/'figures'/f"{b['key']}.png";assert path.exists(),path
  p=d.add_paragraph(style='Report Caption');p.paragraph_format.space_before=Pt(21);p.paragraph_format.keep_with_next=True
  run=p.add_run();drawing=run.add_picture(str(path),width=Mm(175));drawing._inline.docPr.set('descr',b['caption']);drawing._inline.docPr.set('name',b['key'])
  p=d.add_paragraph(b['caption'],'Report Caption');p.paragraph_format.space_after=Pt(21);p.paragraph_format.keep_together=True
 elif typ=='formula':
  formcounts[chapter]=formcounts.get(chapter,0)+1;num=b.get('number',f'{chapter}.{formcounts[chapter]}')
  p=d.add_paragraph(style='Report Body');pf=p.paragraph_format;pf.first_line_indent=Mm(0);pf.space_before=Pt(21);pf.space_after=Pt(21);pf.keep_with_next=True
  pf.tab_stops.add_tab_stop(Mm(87.5),WD_TAB_ALIGNMENT.CENTER);pf.tab_stops.add_tab_stop(Mm(175),WD_TAB_ALIGNMENT.RIGHT)
  p.add_run('\t'+b['expression']+'\t('+num+')')
  for j,expl in enumerate(b['explanation']):
   p=d.add_paragraph(('де ' if j==0 and not expl.startswith('де ') else '')+expl,'Report Body');p.paragraph_format.first_line_indent=Mm(12.5 if j==0 else 0);p.paragraph_format.keep_with_next=j<len(b['explanation'])-1
 else:raise ValueError(typ)
 if str(bi) in layout.get('page_break_before',[]):p.paragraph_format.page_break_before=True
# Field refresh request (PAGE); final DOCX itself is not re-saved in LibreOffice.
settings=d.settings.element
u=settings.find(qn('w:updateFields'))
if u is None:u=OxmlElement('w:updateFields');settings.append(u)
u.set(qn('w:val'),'true')
d.core_properties.author='Ващенко Дмитро Володимирович';d.core_properties.title='Звіт з переддипломної практики';d.core_properties.subject='Інформаційна система мобільного робота-кур’єра з голосовою взаємодією та акустичним наведенням на мовця';d.core_properties.last_modified_by='Ващенко Д. В.'
OUT.parent.mkdir(exist_ok=True);temp=B/'report-generated.docx';d.save(temp)
# Preserve original opaque/unaffected package parts byte for byte.
editable={'word/document.xml','word/styles.xml','word/settings.xml','word/_rels/document.xml.rels','[Content_Types].xml','docProps/core.xml'}
with zipfile.ZipFile(REF) as zr,zipfile.ZipFile(temp) as zt,zipfile.ZipFile(OUT,'w',zipfile.ZIP_DEFLATED) as zo:
 original=set(zr.namelist());generated=set(zt.namelist())
 for name in zt.namelist():zo.writestr(name,zt.read(name) if name in editable or name not in original else zr.read(name))
 for name in original-generated:zo.writestr(name,zr.read(name))
manifest={'output':str(OUT),'headings':[b['text'] for b in headings],'sources':len(used),'blocks':len(blocks),'words':sum(len(b.get('text','').split()) for b in blocks),'editable_parts':sorted(editable)}
(B/'build-manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2));print(json.dumps(manifest,ensure_ascii=False))
