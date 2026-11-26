"""Explicit old-to-new relay pin remap, endpoint, source and netlist checks."""
from pathlib import Path
import csv
import hashlib
import importlib.util
import json
import re
import xml.etree.ElementTree as ET

OUT = Path(__file__).resolve().parent
REPO = OUT.parent.parent


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


m = module('layout', REPO / 'PCB/_readability_cleanup_20261008/layout_tools.py')
prior = module('audit', REPO / 'PCB/_relay_selection_20261009/audit_relay_selection.py')
BACKUP = m.PROJECT.parent / 'backup-before-relay-symbols-20261010'
REMAP = {'K1': ('K1', {'1':'30','2':'87'}), 'L1': ('K1', {'1':'86','2':'85'}),
         'K3': ('K3', {'1':'3','2':'4'}), 'L2': ('K3', {'1':'1','2':'2'}),
         'K5': ('K5', {'1':'3','2':'4'}), 'L3': ('K5', {'1':'1','2':'2'})}


def load(path):
    return [m.parse(n) for n in m.nodes(path.read_text(encoding='utf-8'))]


def pins_in_unit(symbol, libraries):
    name = str(m.child(symbol, 'lib_id')[1])
    unit = int(m.child(symbol, 'unit')[1])
    lib = libraries[name]
    filtered = [x for x in lib if not isinstance(x, list) or x[0] != 'symbol'
                or int(re.search(r'_(\d+)_\d+$', str(x[1]))[1]) in (0, unit)]
    return m.pins(symbol, {name: filtered})


def main():
    before = prior.graph(REPO / 'PCB/_common_relays_20261010/current.xml')
    old_hash = json.loads((REPO / 'PCB/_common_relays_20261010/audit.json').read_text())['native_source_hashes']
    assert old_hash == {name:hashlib.sha256((BACKUP/name).read_bytes()).hexdigest() for name in prior.NAMES}
    after = prior.graph(OUT / 'after.xml')
    expected = {}
    for net, nodes in before[1].items():
        mapped = []
        for ref, pin in nodes:
            if ref in REMAP:
                new_ref, pinmap = REMAP[ref]
                ref, pin = new_ref, pinmap[pin]
            mapped.append((ref, pin))
        expected[net] = sorted(mapped)
    assert expected == after[1], 'Unexpected electrical connectivity change'
    assert set(after[0]) == set(before[0]) - {'L1','L2','L3'}
    for ref, value in before[0].items():
        if ref not in REMAP:
            assert after[0][ref] == value, ref
    expected_pins = {'K1': {'30','87','86','85'}, 'K3': {'1','2','3','4'}, 'K5': {'1','2','3','4'}}
    for ref, pins in expected_pins.items():
        actual = {pin for nodes in after[1].values() for r,pin in nodes if r == ref}
        assert pins == actual and not after[0][ref]['footprint'], (ref, actual)
    with (OUT/'after-bom.csv').open(encoding='utf-8-sig', newline='') as handle:
        rows = list(csv.DictReader(handle))
    for ref, mpn in [('K1','ACB36101'),('K3','ACP331'),('K5','ACP331')]:
        matches = [row for row in rows if row['Reference'] == ref]
        assert len(matches) == 1 and matches[0]['Qty'] == '1'
        assert matches[0]['MPN'] == mpn and not matches[0]['Footprint']
        assert 'UNQUALIFIED' in matches[0]['Qualification']
    assert not any(row['Reference'] in {'L1','L2','L3'} for row in rows)

    endpoint_report = {}
    library_definitions = {str(x[1]):x for x in load(m.PROJECT/'AMR_Power.kicad_sym') if x[0]=='symbol'}
    for filename, refs in [('01_pack_entry.kicad_sch', ('K1','L1')),
                           ('03_drive_safety.kicad_sch', ('K3','L2')),
                           ('04_arm_safety.kicad_sch', ('K5','L3'))]:
        old, new = load(BACKUP/filename), load(m.PROJECT/filename)
        old_lib = m.children(next(x for x in old if x[0]=='lib_symbols'), 'symbol')
        new_lib = m.children(next(x for x in new if x[0]=='lib_symbols'), 'symbol')
        old_libraries, new_libraries = ({str(x[1]):x for x in lib} for lib in (old_lib,new_lib))
        for name, definition in new_libraries.items():
            if name.startswith('AMR_Power:') and name.endswith('_UNQUALIFIED'):
                assert definition[2:] == library_definitions[name.split(':',1)[1]][2:], filename
        new_objects = {str(m.child(x,'uuid')[1]):x for x in new if m.child(x,'uuid')}
        for x in old:
            uid = m.child(x,'uuid')
            if not uid:
                continue
            y = new_objects[str(uid[1])]
            if x[0]=='symbol' and str(m.prop(x,'Reference')[2]) in refs:
                old_ref = str(m.prop(x,'Reference')[2])
                new_ref, pinmap = REMAP[old_ref]
                assert str(m.prop(y,'Reference')[2]) == new_ref
                assert m.child(x,'at') == m.child(y,'at')
                old_pins, new_pins = pins_in_unit(x, old_libraries), pins_in_unit(y,new_libraries)
                assert {pinmap[p]:v for p,v in old_pins.items()} == new_pins
                endpoint_report[old_ref] = dict(new_ref=new_ref, unit=int(m.child(y,'unit')[1]), pins=new_pins)
            elif x[0]=='text':
                assert m.child(x,'at') == m.child(y,'at')
            else:
                assert x == y, (filename, x[0], uid)
        assert len(old) == len(new), 'Unexpected top-level object addition/removal'
    current_hash = prior.hashes()
    changed = sorted(name for name in current_hash if current_hash[name] != old_hash[name])
    assert changed == sorted(['01_pack_entry.kicad_sch','03_drive_safety.kicad_sch',
                              '04_arm_safety.kicad_sch','AMR_Power.kicad_sym'])
    erc = json.loads((OUT/'after-erc.json').read_text(encoding='utf-8'))
    violations = sum(len(s['violations']) for s in erc['sheets'])
    assert len(after[0]) == 192 and len(after[1]) == 135 and violations == 0
    visual_path = OUT / 'visual-review.json'
    visual = 'NOT YET VERIFIED'
    if visual_path.exists():
        reviewed = json.loads(visual_path.read_text(encoding='utf-8'))
        assert reviewed['source_hashes'] == {name:current_hash[name] for name in changed}, 'Visual review source changed'
        visual = reviewed['status']
    result = dict(before_source_hashes=old_hash, after_source_hashes=current_hash,
                  changed_native_files=changed, components_before=195, components_after=192,
                  named_nets_before=135, named_nets_after=135, erc_before=0, erc_after=violations,
                  normalized_net_membership='PASS', all_other_components_preserved='PASS',
                  cached_relay_definitions_match_custom_library='PASS',
                  native_bom_three_single_quantity_relays_no_separate_coils='PASS',
                  pin_endpoints_and_nonrelay_source_objects_preserved='PASS',
                  relay_endpoint_map=endpoint_report, relay_footprints='UNASSIGNED HOLD',
                  visual=visual, simulation='NOT RUN', hardware='NOT RUN')
    (OUT/'verification.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if 'hashes' not in k and k!='relay_endpoint_map'},indent=2))


if __name__ == '__main__':
    main()
