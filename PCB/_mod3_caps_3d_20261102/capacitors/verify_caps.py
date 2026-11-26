"""Read-only exported netlist check for the authorized C61/C62 removal."""
from pathlib import Path
import importlib.util, json

HERE = Path(__file__).resolve().parent
TASK = HERE.parent
REPO = TASK.parent.parent
spec = importlib.util.spec_from_file_location('graph', REPO/'PCB/_direct_converter_integration_20261013/verify_integration.py')
g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)
before, oldnets = g.graph(TASK/'before.net')
after, newnets = g.graph(HERE/'after.net')
removed = {'C61','C62'}
assert set(after) == set(before)-removed
assert len(after) == 221 and len(newnets) == 149
assert set(oldnets) == set(newnets)
for ref in after:
    assert before[ref] == after[ref], ('Retained component record changed',ref)
for name, pins in oldnets.items():
    assert frozenset((r,p) for r,p in pins if r not in removed) == newnets[name], ('Net changed',name)
for ref in ('C59','C60'):
    assert g.fields_by_name(after[ref])['MPN'] == 'GRM32ER71E226KE15L'
    assert g.scalar(after[ref],'footprint') == 'Capacitor_SMD:C_1210_3225Metric'
    assert g.pin_net(newnets,ref,'1') == g.pin_net(newnets,'U9','5')
    assert g.pin_net(newnets,ref,'2') == g.pin_net(newnets,'MOD3','9')
erc = json.loads((HERE/'after-erc.json').read_text())
assert erc['errors'] == 0 and erc['warnings'] == 0
report = {'status':'PASS','removed_components':sorted(removed),
          'retained_components':len(after),'nets':len(newnets),
          'all_retained_component_records_unchanged':True,
          'all_retained_pin_net_assignments_unchanged':True,
          'root_erc_errors':0,'root_erc_warnings':0,
          'nominal_output_bank_uF':44,
          'effective_capacitance_typical_uF_at5V':35,
          'limits':'TI reference and analytical prototype screen only; no physical load-step, hot, cable or OVLO qualification.'}
(HERE/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
