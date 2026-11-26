"""Read-only exported-netlist check for authorized F5-before-K5 migration."""
from pathlib import Path
import importlib.util, json

BASE = Path(__file__).resolve().parent
TASK = BASE.parent
REPO = TASK.parent.parent
spec = importlib.util.spec_from_file_location('graph', REPO/'PCB/_direct_converter_integration_20261013/verify_integration.py')
g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)
before, oldnets = g.graph(TASK/'before.net')
after, newnets = g.graph(BASE/'after.net')
oldpins = {p:n for n,ps in oldnets.items() for p in ps}
newpins = {p:n for n,ps in newnets.items() for p in ps}
issues = []
def check(ok, message):
    if not ok: issues.append(message)

expected = {('F5','1'),('F5','2'),('K5','3'),('RSH2','4')}
check(set(oldpins) == set(newpins), 'Pin inventory changed')
check({p for p in oldpins if oldpins[p] != newpins[p]} == expected, 'Unexpected pin-net delta')
check(set(before) == set(after), 'Component inventory changed')
for ref in before:
    for key in ('libsource','tstamps','sheetpath','value'):
        check(g.one(before[ref],key) == g.one(after[ref],key), ref+': '+key+' changed')
    if ref not in ('J3','J4'):  # Parent owns these separately authorized connector updates.
        for key in ('fields','footprint'):
            check(g.one(before[ref],key) == g.one(after[ref],key), ref+': '+key+' changed')
check(newpins[('MOD1','3')] == newpins[('F5','1')], 'Converter/F5 split')
check(newpins[('F5','2')] == newpins[('K5','3')], 'F5/K5 split')
check(newpins[('K5','4')] == newpins[('RSH2','1')], 'K5/RSH2 split')
out = newpins[('RSH2','4')]
for pin in (('J3','1'),('R17','1'),('R16','2'),('R23','1'),('R54','1')):
    check(newpins[pin] == out, str(pin)+': output consumer split')
for pin in (('K5','1'),('K5','2'),('RSH2','2'),('RSH2','3')):
    check(newpins[pin] == oldpins[pin], str(pin)+': control/Kelvin changed')
root = REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
check((root/'03_drive_safety.kicad_sch').read_bytes() == (TASK/'backup/03_drive_safety.kicad_sch').read_bytes(), 'Drive sheet changed')
report = {'status':'PASS' if not issues else 'FINDINGS', 'components':len(after), 'nets':len(newnets),
          'intended_changed_pins':['.'.join(p) for p in sorted(expected)],
          'all_other_pin_net_assignments_preserved':len(oldpins)-len(expected),
          'issues':issues, 'limits':'Source checks only; thermal, fuse coordination and physical safety qualification remain pending.'}
(BASE/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
raise SystemExit(bool(issues))
