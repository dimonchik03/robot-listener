"""Column widths and fonts of the chapter 5 tables so that no word breaks inside a narrow cell."""
import json
from pathlib import Path

p = Path(__file__).resolve().parents[1] / 'content' / '50-ch5.json'
blocks = json.loads(p.read_text())
FIX = {
    's5-swn': dict(font=10, widths=[7, 22, 28, 22, 22, 22, 22, 10, 10, 10]),
    's5-clients': dict(widths=[10, 37, 32, 49, 47]),
    's5-porter': dict(font=10, widths=[20, 31, 31, 31, 31, 31]),
    's5-factors': dict(widths=[10, 57, 108]),
    's5-targets': dict(font=10, widths=[9, 40, 32, 32, 31, 31]),
    's5-positioning': dict(font=10),
    's5-communications': dict(font=10),
}
done = set()
for b in blocks:
    if b['type'] == 'table' and b.get('id') in FIX:
        fix = FIX[b['id']]
        if 'widths' in fix:
            assert len(fix['widths']) == len(b['headers']), (b['id'], len(b['headers']))
            b['widths'] = fix['widths']
        if 'font' in fix:
            b['font'] = fix['font']
        if b['id'] == 's5-porter':
            b['headers'] = [h.replace('Товари-замінники', 'Товари-\nзамінники') for h in b['headers']]
        done.add(b['id'])
missing = set(FIX) - done
print('fixed', sorted(done), 'missing', sorted(missing))
p.write_text(json.dumps(blocks, ensure_ascii=False, indent=0))
