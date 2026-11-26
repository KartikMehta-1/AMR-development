"""Read-only native checks and fresh PDF renders for annotation-only changes."""
from pathlib import Path
import hashlib
import importlib.util
import json
import fitz

OUT = Path(__file__).resolve().parent
REPO = OUT.parent.parent
PROJECT = REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
BACKUP = PROJECT.parent / 'backup-before-abb-estop-20261010'

def module(name, relative):
    spec = importlib.util.spec_from_file_location(name, REPO / relative)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result

m = module('layout', 'PCB/_readability_cleanup_20261008/layout_tools.py')
a = module('audit', 'PCB/_relay_selection_20261009/audit_relay_selection.py')
expected = {'03_drive_safety.kicad_sch', '04_arm_safety.kicad_sch',
            '07_connectors.kicad_sch', 'AMR_Power_Safety_A.kicad_sch'}
before, after = a.graph(OUT / 'before.xml'), a.graph(OUT / 'after.xml')
assert before == after, 'Component identity or electrical membership changed'
changed = []
for path in BACKUP.iterdir():
    now = PROJECT / path.name
    if path.read_bytes() != now.read_bytes():
        changed.append(path.name)
        old = [m.parse(n) for n in m.nodes(path.read_text(encoding='utf-8'))]
        new = [m.parse(n) for n in m.nodes(now.read_text(encoding='utf-8'))]
        assert [n for n in old if n[0] != 'text'] == [n for n in new if n[0] != 'text']
        old_text = [n for n in old if n[0] == 'text']
        new_text = [n for n in new if n[0] == 'text']
        assert len(old_text) == len(new_text)
        assert [n[2:] for n in old_text] == [n[2:] for n in new_text], 'Text geometry changed'
assert set(changed) == expected, changed
counts = []
for name in ['before-erc.json', 'after-erc.json']:
    report = json.loads((OUT / name).read_text(encoding='utf-8'))
    counts.append(sum(len(s['violations']) for s in report['sheets']))
assert counts == [0, 0], counts
pdf = fitz.open(OUT / 'after.pdf')
for filename, index, regions in [
    ('root', 0, [(340,300,580,405)]),
    ('drive', 3, [(295,52,420,86)]),
    ('arm', 4, [(20,207,147,242)]),
    ('connectors', 7, [(440,110,585,160), (130,48,230,72)])]:
    page = pdf[index]
    page.get_pixmap(matrix=fitz.Matrix(1.3,1.3)).save(OUT / (filename+'.png'))
    for i, region in enumerate(regions):
        points = fitz.Rect(*(x*72/25.4 for x in region))
        page.get_pixmap(matrix=fitz.Matrix(2.5,2.5), clip=points).save(OUT / f'{filename}-close-{i}.png')
result = dict(changed_native_files=sorted(changed), components=len(after[0]),
              named_nets=len(after[1]), erc_before=counts[0], erc_after=counts[1],
              exact_component_and_connectivity_preservation=True,
              non_text_objects_and_text_geometry_preserved=True,
              before_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in BACKUP.iterdir()},
              after_hashes={p.name:hashlib.sha256((PROJECT/p.name).read_bytes()).hexdigest() for p in BACKUP.iterdir()},
              rendered_pdf_sha256=hashlib.sha256((OUT/'after.pdf').read_bytes()).hexdigest(),
              rendered_pages=[1,4,5,8], physical_qualification='HOLD')
(OUT/'verification.json').write_text(json.dumps(result,indent=2)+'\n', encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if 'hash' not in k},indent=2))
