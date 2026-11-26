"""Read-only source/electrical checks for the isolated MCP experiment."""
import hashlib
import json
import sys
import tomllib
import xml.etree.ElementTree as ET
from decimal import Decimal, InvalidOperation
from pathlib import Path

REPORT = Path(__file__).resolve().parent
REPO = REPORT.parents[1]
sys.path.insert(0, str(REPO / 'PCB/_readability_cleanup_20261008'))
from layout_tools import parse, child, children, Quoted

def canonical(item):
    if isinstance(item, list):
        return tuple(canonical(x) for x in item)
    if isinstance(item, Quoted):
        return ('quoted', str(item))
    try:
        return ('number', Decimal(item))
    except InvalidOperation:
        return ('token', item)

def graph(path):
    root = ET.parse(path).getroot()
    components = {c.get('ref'): (c.findtext('value'), c.findtext('footprint'),
        c.findtext('datasheet'), c.find('libsource').attrib)
        for c in root.findall('./components/comp')}
    nets = {frozenset((n.get('ref'), n.get('pin')) for n in net.findall('node'))
        for net in root.findall('./nets/net')}
    return components, nets

def label_key(label):
    return (str(label[1]), tuple(Decimal(v) for v in child(label, 'at')[1:3]))

expected = {('PACK_NEG', (Decimal('215.9'), Decimal('123.19'))),
    ('PACK_NEG', (Decimal('204.47'), Decimal('121.92'))),
    ('USB_HUB_EN_UVLO', (Decimal('232.41'), Decimal('144.78')))}
working = REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
changed = []
for baseline in sorted((REPORT / 'baseline').iterdir()):
    if not baseline.is_file():
        continue
    digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    assert digest(baseline) == digest(working / baseline.name), ('Original changed', baseline.name)
    pilot = REPORT / 'project' / baseline.name
    if digest(baseline) == digest(pilot):
        continue
    changed.append(baseline.name)
    assert baseline.name == '06_regulators_logic.kicad_sch', ('Unexpected changed file', baseline.name)
    old, new = parse(baseline.read_text()), parse(pilot.read_text())
    old_nonlabels = [n for n in old if not (isinstance(n, list) and n[0] == 'label')]
    new_nonlabels = [n for n in new if not (isinstance(n, list) and n[0] == 'label')]
    assert canonical(old_nonlabels) == canonical(new_nonlabels), 'Non-label source altered'
    ol = {label_key(l): l for l in children(old, 'label')}
    nl = {label_key(l): l for l in children(new, 'label')}
    assert ol.keys() == nl.keys(), 'Label names/anchors altered'
    altered = {k for k in ol if canonical(ol[k]) != canonical(nl[k])}
    assert altered == expected, ('Unexpected labels altered', altered)
assert changed == ['06_regulators_logic.kicad_sch'], changed
before, after = graph(REPORT / 'before.xml'), graph(REPORT / 'after.xml')
assert before == after, 'Component identity or net membership changed'
counts = []
for name in ['before-erc.json', 'after-erc.json']:
    erc = json.loads((REPORT / name).read_text())
    counts.append(sum(len(s['violations']) for s in erc['sheets']))
assert counts == [0, 0], counts
config = Path('C:/Users/Kartik/.codex/config.toml')
old_config = tomllib.loads(config.with_name(config.name + '.before-kicad-mcp-20261008').read_text())
new_config = tomllib.loads(config.read_text())
kicad = new_config['mcp_servers'].pop('kicad')
# codex mcp add can serialize an omitted argument list as an empty list.
for cfg in (old_config, new_config):
    cfg['mcp_servers']['node_repl'].setdefault('args', [])
assert old_config == new_config, 'Unrelated Codex configuration changed'
tools = {t['name'] for t in json.loads((REPORT / 'tool-inventory.json').read_text())['tools']}
assert set(kicad['enabled_tools']) <= tools, 'Configuration names nonexistent tools'
assert 'lint_schematic_cosmetic' not in kicad['enabled_tools'], 'Failed automatic pass still exposed'
print(json.dumps({'electrical_source_gate': 'PASS', 'original_files_unchanged': 14,
    'pilot_changed_files': changed, 'label_anchors_and_names': 'identical',
    'changed_labels': 3, 'components': len(after[0]), 'nets': len(after[1]),
    'erc_before_after': counts, 'unrelated_codex_configuration': 'unchanged',
    'enabled_mcp_tools': len(kicad['enabled_tools']),
    'visual_gate': 'Requires independent image inspection, not asserted by this script'}, indent=2))
