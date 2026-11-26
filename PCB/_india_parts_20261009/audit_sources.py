"""Source-only selection checkpoint: export and compare, never edit native files."""
from pathlib import Path
import importlib.util
import json
import subprocess

OUT = Path(__file__).resolve().parent
REPO = OUT.parent.parent
spec = importlib.util.spec_from_file_location(
    'relay_audit', REPO / 'PCB/_relay_selection_20261009/audit_relay_selection.py')
relay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(relay)
before = relay.hashes()
baseline = json.loads((REPO / 'PCB/_battery_review_20261009/final-audit.json').read_text())
assert before == baseline['native_source_hashes'], 'Saved native source differs; review before reuse'
root = relay.NATIVE / 'AMR_Power_Safety_A.kicad_sch'
subprocess.run([str(relay.CLI), 'sch', 'export', 'netlist', '--format', 'kicadxml',
                '-o', str(OUT / 'current.xml'), str(root)], check=True)
subprocess.run([str(relay.CLI), 'sch', 'erc', '--format', 'json',
                '-o', str(OUT / 'current-erc.json'), str(root)], check=True)
current = relay.graph(OUT / 'current.xml')
prior = relay.graph(REPO / 'PCB/_battery_review_20261009/final.xml')
assert current == prior, 'Component/pin/net membership differs'
erc = json.loads((OUT / 'current-erc.json').read_text(encoding='utf-8'))
violations = sum(len(sheet.get('violations', [])) for sheet in erc.get('sheets', []))
assert violations == 0, 'Fresh ERC findings require review'
assert before == relay.hashes(), 'Native source changed during audit'
result = dict(native_source_hashes=before, native_unchanged=True,
              exact_components_and_connectivity_preserved=True,
              components=len(current[0]), named_nets=len(current[1]),
              erc_violations=violations, fresh_visual_review='NOT RUN: no native edit',
              simulation='NOT RUN', hardware='NOT RUN')
(OUT / 'audit.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
print(json.dumps({k: v for k, v in result.items() if k != 'native_source_hashes'}, indent=2))
