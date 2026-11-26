"""Read-only comparison of exported netlists and BOMs for terminal migration."""
from pathlib import Path
import argparse, csv, importlib.util, json

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('netgraph', HERE.parent/'_direct_converter_integration_20261013/verify_integration.py')
g = importlib.util.module_from_spec(spec); spec.loader.exec_module(g)
p = argparse.ArgumentParser(); p.add_argument('prefix'); args = p.parse_args()
before, oldnets = g.graph(HERE/'before.net')
after, newnets = g.graph(HERE/(args.prefix+'-after.net'))
rows = {r['Reference']: r for r in csv.DictReader((HERE/(args.prefix+'-after-bom.csv')).open(encoding='utf-8-sig', newline=''))}
expected = {
    'J2': ('691218410002', 'AMR_Terminals:Wuerth_691218410002_1x02_P7.62mm_Horizontal', '1'),
    'J6': ('691137710002', 'AMR_Terminals:Wuerth_691137710002_1x02_P5.00mm_Horizontal', '1'),
    'MOD1': ('691137710002', 'AMR_Terminals:MOD1_2xWuerth691137710002_4Node', '2'),
}
issues = []
def check(ok, message):
    if not ok: issues.append(message)
check(set(before)==set(after), 'component references changed')
check(oldnets==newnets, 'full pin/net membership changed')
for ref in before.keys() & after.keys():
    keys = ['libsource', 'tstamps', 'sheetpath']
    if ref not in expected: keys += ['value', 'footprint', 'fields', 'datasheet']
    for key in keys: check(g.one(before[ref],key)==g.one(after[ref],key), ref+': changed '+key)
    if ref != 'MOD1': check(g.scalar(before[ref],'value')==g.scalar(after[ref],'value'),ref+': changed value')
for ref,(mpn,fp,qty) in expected.items():
    for field,val in [('MPN',mpn),('Manufacturer Part Number',mpn),('Footprint',fp),('Terminal Block Quantity',qty),('Manufacturer','Wurth Elektronik')]:
        check(rows[ref].get(field)==val,ref+': wrong '+field)
    check(rows[ref].get('Datasheet')=='https://www.we-online.com/components/products/datasheet/'+mpn+'.pdf',ref+': wrong datasheet')
check(rows['MOD1']['Value']=='XL4016E1 ARM INTERFACE','MOD1 interface value incorrect')
report = {'status':'PASS' if not issues else 'FINDINGS','component_count':len(after),'net_count':len(newnets),'all_pin_net_memberships_identical':oldnets==newnets,'changed_refs':sorted(expected),'physical_terminal_count':4,'issues':issues,'limits':'Exported graph/fields only; native geometry, hidden field visibility, PCB and thermal qualification are separate.'}
(HERE/(args.prefix+'-graph-verification.json')).write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
raise SystemExit(bool(issues))
