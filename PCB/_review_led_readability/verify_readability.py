"""Read-only checks: LED redraw must preserve every component and net."""
import hashlib
import json
import re
import runpy
import xml.etree.ElementTree as ET
from pathlib import Path

REPORT = Path(__file__).resolve().parent
REPO = REPORT.parents[1]
PROJECT = REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
BACKUP = PROJECT.parent / 'backup-before-led-readability-20261008'
nodes = runpy.run_path(str(REPO / 'PCB/_review_ui_controls/inspect_schematic.py'))['nodes']


def graph(path):
    tree = ET.parse(path)
    components = {
        c.get('ref'): (c.findtext('value'), c.findtext('footprint'),
                       c.findtext('datasheet'), c.find('libsource').attrib)
        for c in tree.findall('./components/comp')
    }
    nets = {frozenset((n.get('ref'), n.get('pin')) for n in net.findall('node'))
            for net in tree.findall('./nets/net')}
    return components, nets


before, after = graph(REPORT / 'before.xml'), graph(REPORT / 'after.xml')
assert before == after, 'LED redraw changed a component or electrical net'
for pair in [(('R10', '2'), ('D6', '2')), (('R16', '1'), ('D9', '2'))]:
    assert frozenset(pair) in after[1], f'Incorrect LED series connection: {pair}'
for report in ['before-erc.json', 'after-erc.json']:
    erc = json.loads((REPORT / report).read_text())
    assert not any(s['violations'] for s in erc['sheets']), report
changed = []
for original in BACKUP.iterdir():
    current = PROJECT / original.name
    if hashlib.sha256(original.read_bytes()).digest() != hashlib.sha256(current.read_bytes()).digest():
        changed.append(original.name)
assert sorted(changed) == ['03_drive_safety.kicad_sch', '04_arm_safety.kicad_sch'], changed
for filename in changed:
    text = (PROJECT / filename).read_text()
    list(nodes(text))
    uuids = re.findall(r'\(uuid "([^"]+)"\)', text)
    assert len(uuids) == len(set(uuids)), filename
print(json.dumps({'result': 'PASS', 'components': len(after[0]),
                  'nets': len(after[1]), 'erc_before': 0, 'erc_after': 0,
                  'changed_native_files': sorted(changed),
                  'connectivity_and_values': 'identical'}, indent=2))
