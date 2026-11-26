"""Verify exported evidence for the bounded eight-part metadata update."""
from pathlib import Path
import csv
import hashlib
import importlib.util
import json

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent / 'AMR_Power_Safety_A' / 'AMR_Power_Safety_A'
spec = importlib.util.spec_from_file_location('export_graph', HERE.parent / '_direct_converter_integration_20261013' / 'verify_integration.py')
helper = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helper)
expected = {
    'U14': ('TPS259824LNRGER', 'Texas Instruments'),
    'D15': ('SMBJ15A-E3/52', 'Vishay'),
    'D16': ('B540C-13-F', 'Diodes Incorporated'),
    'C85': ('C0805C472J5GACTU', 'KEMET'),
    'R112': ('CRCW0805182RFKEA', 'Vishay'),
    'R113': ('RT0805BRD07100KL', 'Yageo'),
    'R114': ('RT0805BRD0713KL', 'Yageo'),
    'R115': ('CRCW08051K00FKEA', 'Vishay'),
}
before, nets_before = helper.graph(HERE / 'before.net')
after, nets_after = helper.graph(HERE / 'after.net')
assert nets_before == nets_after, 'Connectivity changed'
assert before.keys() == after.keys(), 'References changed'
for ref in before:
    for key in ('value', 'footprint', 'libsource', 'tstamps', 'sheetpath'):
        assert helper.one(before[ref], key) == helper.one(after[ref], key), (ref, key)
    oldfields = helper.fields_by_name(before[ref])
    newfields = helper.fields_by_name(after[ref])
    permitted = {'MPN', 'Manufacturer Part Number', 'Manufacturer'} if ref in expected else set()
    assert {k: v for k, v in oldfields.items() if k not in permitted} == {k: v for k, v in newfields.items() if k not in permitted}, ref
with (HERE / 'after-bom.csv').open(encoding='utf-8-sig', newline='') as stream:
    rows = {row['Reference']: row for row in csv.DictReader(stream)}
for ref, (mpn, maker) in expected.items():
    assert rows[ref]['MPN'] == rows[ref]['Manufacturer Part Number'] == mpn, ref
    assert rows[ref]['Manufacturer'] == maker, ref
baseline = json.loads((HERE / 'baseline-hashes.json').read_text(encoding='utf-8-sig'))
changed = []
for item in baseline:
    path = PROJECT / item['path']
    assert path.is_file(), path
    if hashlib.sha256(path.read_bytes()).hexdigest().upper() != item['sha256']:
        changed.append(item['path'])
assert changed == ['08_orin_converter.kicad_sch'], changed
report = {'updated_references': list(expected), 'verified_mpn_pairs': len(expected), 'bom_rows': len(rows), 'netlist_components': len(after), 'net_count': len(nets_after), 'connectivity_unchanged': True, 'values_footprints_symbol_ids_tstamps_sheetpaths_unchanged': True, 'changed_project_files': changed, 'project_files_checked': len(baseline)}
(HERE / 'verification.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
print(json.dumps(report, indent=2))
