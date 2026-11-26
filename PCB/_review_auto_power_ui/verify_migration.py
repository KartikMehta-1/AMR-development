"""Offline netlist and source assertions; does not validate physical safety."""
import json
import re
import sys
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
PCB = HERE.parent
PROJECT = PCB / 'AMR_Power_Safety_A' / 'AMR_Power_Safety_A'
BACKUP = PCB / 'AMR_Power_Safety_A' / 'backup-before-auto-power-ui-20261008-083701'
sys.path.insert(0, str(PCB / '_review_ui_controls'))
from inspect_schematic import nodes

def nets(path):
    root = ET.parse(path).getroot()
    return root, {net.attrib['name']: frozenset((n.attrib['ref'], n.attrib['pin'])
            for n in net.findall('node')) for net in root.findall('./nets/net')}

old_root, old = nets(HERE / 'before.xml')
new_root, new = nets(HERE / 'after.xml')
expected = dict(old)
for owner, prefix, contact, resistor, jackpin in [
    ('Drive Safety', 'DRIVE', 'K4', 'R5', '5'),
    ('Arm Safety', 'ARM', 'K6', 'R12', '8'),
]:
    start = f'/{owner}/{prefix}_ENABLE_REQ_POS'
    stop = f'/{owner}/{prefix}_ESTOP_OK_POS'
    assert expected[start] == frozenset({('J9', jackpin), (contact, '2'), (resistor, '1')})
    del expected[start]
    expected[stop] = (expected[stop] - {(contact, '1')}) | {(resistor, '1')}
    nc_name = f'unconnected-(J9-Pin_{jackpin}-Pad{jackpin})'
    expected[nc_name] = frozenset({('J9', jackpin)})
    nc_net = next(n for n in new_root.findall('./nets/net') if n.attrib['name'] == nc_name)
    assert nc_net.find('node').attrib['pintype'] == 'passive+no_connect'
assert new == expected, 'Unexpected net name or membership change'
print('PASS: emergency return feeds each coil and gate resistor; exact two-net migration')
print('PASS: J9.5/.8 disconnected; every other net, including power inhibits and reset pair, unchanged')

def components(root):
    return {c.attrib['ref']: c.findtext('value') for c in root.findall('./components/comp')}
expected_components = components(old_root)
for ref in ('K4', 'K6'):
    del expected_components[ref]
assert components(new_root) == expected_components
print('PASS: only K4/K6 removed; all other component values and references unchanged')

def findings(path):
    report = json.loads(path.read_text(encoding='utf-8'))
    return Counter((s['path'], v['type'], v['severity'], v['description'],
        tuple(sorted((i['uuid'], i['description']) for i in v['items'])))
        for s in report['sheets'] for v in s['violations'])
assert findings(HERE / 'before-erc.json') == findings(HERE / 'after-erc.json')
print(f'PASS: identical {sum(findings(HERE / "after-erc.json").values())} pre-existing ERC findings; NOT ERC-clean')

expected_changed = {'03_drive_safety.kicad_sch', '04_arm_safety.kicad_sch',
                    '07_connectors.kicad_sch', 'AMR_Power_Safety_A.kicad_sch'}
changed = {p.name for p in BACKUP.iterdir() if p.is_file()
           and p.read_bytes() != (PROJECT / p.name).read_bytes()}
assert changed == expected_changed, changed
source_sheets = {}
for path in PROJECT.glob('*.kicad_sch'):
    text = path.read_text(encoding='utf-8')
    assert 'ENABLE_REQ_POS' not in text
    parsed = list(nodes(text))
    source_sheets[path.name] = parsed
    uuids = re.findall(r'\(uuid "([^"]+)"', text)
    assert len(uuids) == len(set(uuids)), path.name
root_sheets = [n for n in source_sheets['AMR_Power_Safety_A.kicad_sch'] if n.startswith('(sheet\n')]
for sheet in root_sheets:
    filename = re.search(r'\(property "Sheetfile" "([^"]+)"', sheet)[1]
    pins = {re.match(r'\(pin "([^"]+)" (\w+)', n).groups()
            for n in nodes(sheet) if n.startswith('(pin ')}
    labels = {(re.match(r'\(hierarchical_label "([^"]+)"', n)[1],
               re.search(r'\(shape (\w+)\)', n)[1])
              for n in source_sheets[filename] if n.startswith('(hierarchical_label ')}
    assert pins == labels, (filename, pins ^ labels)
nc = {re.search(r'\(at ([^)]+)\)', n)[1] for n in source_sheets['07_connectors.kicad_sch']
      if n.startswith('(no_connect ')}
assert {'172.72 81.28', '185.42 83.82'}.issubset(nc)
print('PASS: root ports match all seven child sheets; no obsolete start labels or orphan root cables')
print('PASS: only four source schematics changed; PCB/layout/library files preserved; balanced expressions and unique UUIDs')
print('Firmware, PCB-B/C implementation, simulation and physical safety validation remain deferred')
