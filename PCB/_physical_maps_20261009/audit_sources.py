"""Fresh source-only exports; preserve native files and the prior evidence."""
from pathlib import Path
import importlib.util
import json
import subprocess

OUT = Path(__file__).resolve().parent
REPO = OUT.parent.parent
spec = importlib.util.spec_from_file_location('prior_audit', REPO / 'PCB/_relay_selection_20261009/audit_relay_selection.py')
prior = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prior)
initial = prior.hashes()
baseline = json.loads((REPO / 'PCB/_india_parts_20261009/audit.json').read_text())
assert initial == baseline['native_source_hashes'], 'Sources differ from selection checkpoint'
root = prior.NATIVE / 'AMR_Power_Safety_A.kicad_sch'
subprocess.run([str(prior.CLI), 'sch', 'export', 'netlist', '--format', 'kicadxml',
                '-o', str(OUT / 'current.xml'), str(root)], check=True)
subprocess.run([str(prior.CLI), 'sch', 'erc', '--format', 'json',
                '-o', str(OUT / 'current-erc.json'), str(root)], check=True)
current = prior.graph(OUT / 'current.xml')
assert current == prior.graph(REPO / 'PCB/_india_parts_20261009/current.xml')
erc = json.loads((OUT / 'current-erc.json').read_text(encoding='utf-8'))
count = sum(len(s['violations']) for s in erc['sheets'])
assert initial == prior.hashes() and count == 0
result = dict(native_source_hashes=initial, native_unchanged=True,
              exact_components_and_connectivity_preserved=True,
              components=len(current[0]), named_nets=len(current[1]), erc_violations=count,
              active_footprint_assignment='NOT DONE', simulation='NOT RUN', hardware='NOT RUN')
(OUT / 'audit.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k != 'native_source_hashes'}, indent=2))
