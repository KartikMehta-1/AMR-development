"""Read exported evidence; do not modify KiCad sources."""
from pathlib import Path
import csv
import hashlib
import importlib.util
import json

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent / 'AMR_Power_Safety_A' / 'AMR_Power_Safety_A'
spec = importlib.util.spec_from_file_location('export_graph', HERE.parent / '_direct_converter_integration_20261013' / 'verify_integration.py')
h = importlib.util.module_from_spec(spec)
spec.loader.exec_module(h)
before, oldnets = h.graph(HERE / 'before.net')
after, newnets = h.graph(HERE / 'after.net')
assert oldnets == newnets
assert before.keys() == after.keys()
allowed = {'MPN', 'Manufacturer', 'Manufacturer Part Number', 'Datasheet'}
for ref in before:
    for key in ('value', 'footprint', 'libsource', 'tstamps', 'sheetpath'):
        assert h.one(before[ref], key) == h.one(after[ref], key), (ref, key)
    old = h.fields_by_name(before[ref])
    new = h.fields_by_name(after[ref])
    exclude = allowed if ref in {'D6', 'D9'} else set()
    assert {k:v for k,v in old.items() if k not in exclude} == {k:v for k,v in new.items() if k not in exclude}, ref
    if ref not in {'D6', 'D9'}:
        assert h.one(before[ref], 'datasheet') == h.one(after[ref], 'datasheet'), ref
with (HERE / 'after-bom.csv').open(encoding='utf-8-sig', newline='') as stream:
    rows = {r['Reference']:r for r in csv.DictReader(stream)}
for ref, rail, lednet, resistor in [('D6','DRIVE_SW_POS','DRIVE_LED_A','R10'),('D9','ARM_PWR_OUT_POS','ARM_LED_A','R16')]:
    row = rows[ref]
    assert row['MPN'] == row['Manufacturer Part Number'] == 'LTST-C170KGKT'
    assert row['Manufacturer'] == 'Lite-On'
    assert row['Datasheet'].endswith('/LTST-C170KGKT.PDF')
    assert row['Footprint'] == 'LED_SMD:LED_0805_2012Metric'
    assert h.pin_net(newnets,ref,'1') == h.pin_net(newnets,'J1','2')
    actual_lednet = h.pin_net(newnets,ref,'2')
    assert actual_lednet.endswith('/' + lednet)
    resistor_nets = {name for name,pins in newnets.items() if any(r == resistor for r,p in pins)}
    supply_connector = 'J2' if ref == 'D6' else 'J3'
    supply_net = h.pin_net(newnets, supply_connector, '1')
    assert supply_net.endswith(rail)
    assert resistor_nets == {supply_net, actual_lednet}, resistor_nets
baseline = json.loads((HERE / 'baseline-hashes.json').read_text(encoding='utf-8-sig'))
changed = []
for item in baseline:
    path = PROJECT / item['path']
    assert path.is_file()
    if hashlib.sha256(path.read_bytes()).hexdigest().upper() != item['sha256']:
        changed.append(item['path'])
assert set(changed) == {'03_drive_safety.kicad_sch','04_arm_safety.kicad_sch'}, changed
calculations = {}
for name, supply, resistance in [('drive',14.6,3300),('arm',7.5,1500)]:
    rmin = resistance * .99
    calculations[name] = {'supply_V':supply,'R_ohm':resistance,'nominal_I_mA_at_Vf_2V':1000*(supply-2)/resistance,'conservative_I_mA_at_Vf_zero_Rminus1pct':1000*supply/rmin,'resistor_W_at_Vf_zero_Rminus1pct':supply*supply/rmin}
result = {'components':len(after),'nets':len(newnets),'connectivity_unchanged':True,'values_footprints_ids_hierarchy_unchanged':True,'mpn_pairs_verified':['D6','D9'],'changed_project_files':changed,'files_checked':len(baseline),'calculations':calculations}
(HERE/'verification.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
print(json.dumps(result,indent=2))
