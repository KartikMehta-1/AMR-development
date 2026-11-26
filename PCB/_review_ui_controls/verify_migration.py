"""Offline assertions for the partial P3 migration; does not run robot hardware."""
import json
import re
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path
from inspect_schematic import nodes

HERE = Path(__file__).resolve().parent
PCB = HERE.parent
PROJECT = PCB / 'AMR_Power_Safety_A' / 'AMR_Power_Safety_A'
BACKUP = PCB / 'AMR_Power_Safety_A' / 'backup-before-ui-controls-20261008-072841'

def net_sets(path):
    root = ET.parse(path).getroot()
    nets = {}
    for net in root.findall('./nets/net'):
        pins = frozenset((n.attrib['ref'], n.attrib['pin']) for n in net.findall('node'))
        nets[pins] = net.attrib['name']
    return root, nets

before_root, before = net_sets(HERE / 'before.xml')
after_root, after = net_sets(HERE / 'after.xml')
reset_pins = {('J8', '12'), ('J8', '13'), ('J10', '31'), ('J10', '32')}
expected_pairs = {
    frozenset({('J8', '12'), ('J10', '31')}): 'STM_RESET_CONTACT_A',
    frozenset({('J8', '13'), ('J10', '32')}): 'STM_RESET_CONTACT_B',
}
for pins, name in expected_pairs.items():
    assert pins in after and after[pins].endswith('/' + name), (name, after.get(pins))
before_unchanged = {pins: name for pins, name in before.items() if not pins & reset_pins}
after_unchanged = {pins: name for pins, name in after.items() if not pins & reset_pins}
assert before_unchanged == after_unchanged, 'Unexpected net membership/name change'
assert all(not (pins & reset_pins) or pins in expected_pairs for pins in after)
before_components = {c.attrib['ref']: c.findtext('value') for c in before_root.findall('./components/comp')}
after_components = {c.attrib['ref']: c.findtext('value') for c in after_root.findall('./components/comp')}
assert before_components == after_components, 'Component identity/value changed'
print('PASS: exact reset pairs; no ties to supplies/ground/NRST; every other net unchanged')
print('PASS: component references/values unchanged')

def erc_signatures(path):
    report = json.loads(path.read_text(encoding='utf-8'))
    return Counter((sheet['path'], v['type'], v['severity'], v['description'],
        tuple(sorted((i['uuid'], i['description']) for i in v['items'])))
        for sheet in report['sheets'] for v in sheet['violations'])

old_erc = erc_signatures(HERE / 'before-erc.json')
new_erc = erc_signatures(HERE / 'after-erc.json')
assert old_erc == new_erc, 'ERC findings changed'
print(f'PASS: identical ERC findings ({sum(new_erc.values())}); NOT an ERC-clean design')

expected_changed = {'03_drive_safety.kicad_sch', '04_arm_safety.kicad_sch',
                    '07_connectors.kicad_sch', 'AMR_Power_Safety_A.kicad_sch'}
changed = {p.name for p in BACKUP.iterdir() if p.is_file()
           and p.read_bytes() != (PROJECT / p.name).read_bytes()}
assert changed == expected_changed, changed
for name in expected_changed - {'07_connectors.kicad_sch'}:
    old = [n for n in nodes((BACKUP / name).read_text(encoding='utf-8')) if not n.startswith('(text ')]
    new = [n for n in nodes((PROJECT / name).read_text(encoding='utf-8')) if not n.startswith('(text ')]
    assert old == new, f'Non-text change in {name}'
for path in PROJECT.glob('*.kicad_sch'):
    text = path.read_text(encoding='utf-8')
    list(nodes(text))  # balanced S-expressions
    uuids = re.findall(r'\(uuid "([^"]+)"', text)
    assert len(uuids) == len(set(uuids)), f'Duplicate UUID in {path.name}'
print('PASS: only four schematic files changed; root/drive/arm edits are notes only')
print('PASS: schematic parentheses balanced and object UUIDs unique within each sheet')
print('No firmware, physical PCB layout, hardware runtime or safety validation performed')
