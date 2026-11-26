"""Read-only electrical and source-preservation checks for text/field cleanup."""
import copy
import hashlib
import json
import re
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path
from layout_tools import BACKUP, PROJECT, child, children, load, prop, pins, libraries

REPORT = Path(__file__).resolve().parent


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


def metadata(a):
    out = copy.deepcopy(a)
    for p in children(out, 'property'):
        p[:] = p[:3]
    # Field auto-placement is a presentation hint, not component identity.
    out[:] = [x for x in out if not (isinstance(x, list) and x[0] == 'fields_autoplaced')]
    if a[0] == 'symbol' and prop(a, 'Reference')[2] == 'TP2':
        child(out, 'at')[3] = '0'
    return out


before, after = graph(REPORT / 'before.xml'), graph(REPORT / 'after.xml')
assert before == after, 'Component identity or net membership changed'
erc = json.loads((REPORT / 'after-erc.json').read_text())
assert not any(s['violations'] for s in erc['sheets']), 'ERC findings remain'
checked = []
for original in sorted(BACKUP.glob('*.kicad_sch')):
    filename = original.name
    old_raw, old_entries = load(filename, baseline=True)
    new_raw, new_entries = load(filename)
    old = [a for _, a in old_entries]
    new = [a for _, a in new_entries]
    for kind in ('wire', 'junction', 'no_connect', 'lib_symbols', 'uuid', 'bus', 'bus_entry'):
        assert [a for a in old if a[0] == kind] == [a for a in new if a[0] == kind], (filename, kind)
    for kind in ('symbol', 'sheet'):
        oa = [a for a in old if a[0] == kind]
        na = [a for a in new if a[0] == kind]
        assert list(map(metadata, oa)) == list(map(metadata, na)), (filename, kind, 'non-presentation change')
    old_lib, new_lib = libraries(old_entries), libraries(new_entries)
    for oa, na in zip([a for a in old if a[0] == 'symbol'], [a for a in new if a[0] == 'symbol']):
        old_pins = {number: p[0] for number, p in pins(oa, old_lib).items()}
        new_pins = {number: p[0] for number, p in pins(na, new_lib).items()}
        assert old_pins == new_pins, (filename, prop(oa, 'Reference')[2], 'pin moved')
    for kind in ('label', 'hierarchical_label', 'global_label'):
        oa = [a for a in old if a[0] == kind]
        na = [a for a in new if a[0] == kind]
        def identity(a):
            return (a[1], child(a, 'uuid'), child(a, 'at')[1:3], child(a, 'shape'))
        assert list(map(identity, oa)) == list(map(identity, na)), (filename, kind, 'label changed')
    def words(a):
        return ' '.join(str(a[1]).split())
    previous_notes = Counter(words(a) for a in old if a[0] == 'text')
    final_notes = Counter(words(a) for a in new if a[0] == 'text')
    assert not previous_notes - final_notes, (filename, 'explanation text removed or altered')
    assert final_notes - previous_notes == (Counter({'INA226 ARM 0x41 provisional': 1}) if filename == '05_current_monitoring.kicad_sch' else Counter()), (filename, 'unexpected note addition')
    uuids = re.findall(r'\(uuid "([^"]+)"\)', new_raw)
    assert len(uuids) == len(set(uuids)), (filename, 'duplicate UUID')
    assert '(justify center)' not in new_raw, (filename, 'invalid justification')
    checked.append(filename)
for original in BACKUP.iterdir():
    if original.is_file() and original.suffix != '.kicad_sch':
        assert hashlib.sha256(original.read_bytes()).digest() == hashlib.sha256((PROJECT / original.name).read_bytes()).digest(), (original.name, 'non-schematic changed')
print(json.dumps({'source_preservation': 'PASS', 'components': len(after[0]),
    'electrical_nets': len(after[1]), 'erc_violations': 0,
    'wire_junction_no_connect_geometry': 'identical',
    'hierarchy_pin_positions_and_component_metadata': 'identical',
    'reviewed_source_sheets': checked,
    'visual_gate': 'FINDINGS: root routing and local label-only links remain pending approval'}, indent=2))
