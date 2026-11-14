"""Audit rendered pagination and retained DOCX formatting; visual review remains required."""
from pathlib import Path
import json,re,zipfile,hashlib,argparse
from lxml import etree
from docx import Document
from pypdf import PdfReader
import pdfplumber
p=argparse.ArgumentParser();p.add_argument('render_directory');p.add_argument('--work-dir',default='/private/tmp/practice-report-v2');p.add_argument('--update-map',action='store_true');args=p.parse_args()
R=Path(__file__).resolve().parent;B=Path(args.work_dir);rd=Path(args.render_directory);F=R.parent/'ІК-52мп_ВащенкоДВ_Звіт_з_практики_v2.docx';REF=Path('/Users/dimonchik/Downloads/Титульний аркуш звіту з практики.docx');ORIG=R.parent/'ІК-52мп_ВащенкоДВ_Звіт_з_практики.docx'
pdf=next(rd.glob('*.pdf'));pages=[p.extract_text() for p in PdfReader(pdf).pages];norm=lambda s:re.sub(r'\s+','',s);blocks=json.loads((R/'report-content.json').read_text());headings=[b['text'] for b in blocks if b['type'] in ['h1','h2']]
mp={h:([i+1 for i,t in enumerate(pages) if norm(h) in norm(t)]or[None])[-1] for h in headings};assert all(mp.values()),mp
old=json.loads((B/'page-map.json').read_text());toc_ok=old==mp
if args.update_map:(B/'page-map.json').write_text(json.dumps(mp,ensure_ascii=False,indent=2)+'\n')
ends=[mp[b['text']]-1 for b in blocks if b['type']=='h1' and b['text']!='ВСТУП']
endfill={};linecounts={};overflow=[]
with pdfplumber.open(pdf) as doc:
 for i,page in enumerate(doc.pages,1):
  chars=[c for c in page.chars if c['top']>50 and c.get('text','').strip()]
  if not chars:continue
  if i in ends or i==len(pages):endfill[i]=round((max(c['bottom'] for c in chars)-56.7)/(841.9-113.4),3)
  ys=[]
  for c in chars:
   y=round(c['top'],1)
   if not any(abs(y-z)<3 for z in ys):ys.append(y)
  linecounts[i]=len(ys)
  if i>1 and any(c['x0']<69 or c['x1']>569 or c['bottom']>787 for c in chars):overflow.append(i)
manifest=json.loads((B/'build-manifest.json').read_text());editable=set(manifest['editable_parts']);ns={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}
with zipfile.ZipFile(REF) as za,zipfile.ZipFile(F) as zb:
 preserve=[n for n in za.namelist() if n not in editable];assert all(za.read(n)==zb.read(n) for n in preserve)
 a=etree.fromstring(za.read('word/styles.xml'));b=etree.fromstring(zb.read('word/styles.xml'))
 for st in a.findall('w:style',ns):
  sid=st.get('{'+ns['w']+'}styleId');other=b.xpath('./w:style[@w:styleId=$sid]',namespaces=ns,sid=sid)[0];assert etree.tostring(st)==etree.tostring(other),sid
 assert '[#' not in zb.read('word/document.xml').decode()
d=Document(F);assert len(d.sections)==2
for name in ['Report Body','Report Table','Report Heading 1','Report Heading 2','Report TOC','Report Reference','Report Caption']:
 st=d.styles[name];assert st.font.name=='Times New Roman' and st.font.size.pt==14;assert st.paragraph_format.line_spacing==1.5
body=d.styles['Report Body'].paragraph_format;assert body.space_before.pt==0 and body.space_after.pt==0
sec=d.sections[1]
for value,target in [(sec.left_margin.mm,25),(sec.right_margin.mm,10),(sec.top_margin.mm,20),(sec.bottom_margin.mm,20)]:assert abs(value-target)<0.05
assert hashlib.sha256(ORIG.read_bytes()).hexdigest()=='519ff9b9c31f16127b1012217deb1634c4565f8cbd6aa3396fa60cca3d2c5794'
seen=[]
for block in blocks:
 if block['type']=='reference':continue
 for match in re.finditer(r'\[(\d+)\]',json.dumps(block,ensure_ascii=False)):
  num=int(match.group(1))
  if num not in seen:seen.append(num)
refs=[b for b in blocks if b['type']=='reference'];assert seen==list(range(1,len(refs)+1)),seen
result={'output':str(F),'sha256':hashlib.sha256(F.read_bytes()).hexdigest(),'pages':len(pages),'figures':sum(b['type']=='figure' for b in blocks),'tables':sum(b['type']=='table' for b in blocks),'references':len(refs),'formula_count':sum(b['type']=='formula' for b in blocks),'toc_verified':toc_ok,'original_report_unchanged':True,'template_source_unchanged':hashlib.sha256(REF.read_bytes()).hexdigest()=='73e2270ef726cc04efa83cceaf78ced48741c37bea2ce55e91814313ce113e67','preserve_only_parts_verified':len(preserve),'chapter_end_fill':endfill,'line_counts':linecounts,'potential_bounds_overflow_pages':overflow,'headings':mp,'render_directory':str(rd)}
(B/'audit-result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');(rd/'all-text.txt').write_text('\n\n'.join(f'PAGE {i+1}\n{t}' for i,t in enumerate(pages)))
print(json.dumps({k:v for k,v in result.items() if k not in ['headings','line_counts']},ensure_ascii=False,indent=2));print('Potential extra baselines (tables can stagger):',[i for i,n in linecounts.items() if n>30])
