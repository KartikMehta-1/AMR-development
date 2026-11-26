"""Read-only C8 source-delta check against verified native backup, not a rating proof."""
import copy
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parent
REPO = BASE.parents[1]
sys.path.insert(0, str(REPO / 'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse, dump, kid, kids

NAME = 'USB_5V_Daughtercard_DRAFT'
USB = REPO / 'PCB/AMR_USB_Converter'
BACKUP = BASE / 'backup-before-c8'

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def c8_properties(doc):
    return {p[1]: p for s in kids(doc, 'symbol')
            if next(p[2] for p in kids(s, 'property') if p[1] == 'Reference') == 'C8'
            for p in kids(s, 'property')}

def normalized(doc):
    doc = copy.deepcopy(doc)
    fields = c8_properties(doc)
    for name in ('MPN', 'Datasheet', 'Procurement specification'):
        fields[name][2] = 'ONLY_THIS_HIDDEN_FIELD_MAY_DIFFER'
    return dump(doc)

before = parse((BACKUP / (NAME + '.kicad_sch')).read_text())
after = parse((USB / (NAME + '.kicad_sch')).read_text())
assert sha(BACKUP / (NAME + '.kicad_sch')) == 'fe82127a576651422ba617b88571c74552594e8d042235eef44fa5a0531c3862'
assert normalized(before) == normalized(after), 'Unexpected native graph/display/identity change'
fields = c8_properties(after)
assert fields['MPN'][2] == 'C0805C104K5RACTU'
assert fields['Datasheet'][2] == 'https://yageogroup.com/download/specsheet/C0805C104K5RACTU'
for name in ('MPN', 'Datasheet', 'Procurement specification'):
    assert kid(kid(fields[name], 'effects'), 'hide')[1] == 'yes'

def xml_graph(path):
    x = ET.parse(path).getroot()
    components = {c.attrib['ref']: c for c in x.findall('./components/comp')}
    graph = {n.attrib['name']: sorted((p.attrib['ref'], p.attrib['pin']) for p in n.findall('node'))
             for n in x.findall('./nets/net')}
    return components, graph

bc, bn = xml_graph(BACKUP / 'usb-converter.xml')
ac, an = xml_graph(BASE / 'cap-converter.xml')
assert bn == an and len(an) == 12 and len(ac) == 17 and set(bc) == set(ac)
for ref, comp in ac.items():
    for name in ('value', 'footprint', 'tstamps', 'libsource'):
        assert ET.tostring(comp.find(name)) == ET.tostring(bc[ref].find(name)), (ref, name)
    assert comp.find("./fields/field[@name='MPN']").text
assert ac['C8'].find("./fields/field[@name='MPN']").text == 'C0805C104K5RACTU'
assert sum(len(s.get('violations', [])) for s in json.loads((BASE / 'cap-converter-erc.json').read_text())['sheets']) == 0
drc = json.loads((BASE / 'cap-board-drc.json').read_text())
assert not drc['violations'] and not drc['schematic_parity'] and len(drc['unconnected_items']) == 50
assert sha(USB / (NAME + '.kicad_pcb')) == sha(BACKUP / (NAME + '.kicad_pcb')) == '76e33cea48dfcd2c92a463d55cca3d52b4f22e22c3186941928717bf26dff820'
assert sha(REPO / 'PCB/_usb_margin_20261013/OV_Revision_B/PCB_A_USB_Protection_RevB_DRAFT.kicad_sch') == 'f471189b4c27d7dc859cab7d7a87b54608ce9442cd3213a9e8f4f87256c3c711'
assert sha(REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/06_regulators_logic.kicad_sch') == '87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab'
assert sha(REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb') == '910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4'
print(json.dumps({'status': 'PASS', 'changed_reference': 'C8', 'new_MPN': 'C0805C104K5RACTU',
                  'hidden_fields_changed': 3, 'components': 17, 'nets': 12,
                  'graph_values_footprints_UUIDs_preserved': True,
                  'USB_board_RevB_main_preserved': True, 'ERC': 0, 'DRC_geometry': 0,
                  'parity': 0, 'unconnected': 50, 'schematic_sha256': sha(USB / (NAME + '.kicad_sch')),
                  'physical_qualification': 'HOLD'}, indent=2))
