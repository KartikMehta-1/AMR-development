"""Read-only delivery/reproducibility gate. JSON stdout; no native writes."""
import ast
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parent
REPO = BASE.parents[1]
DEST = REPO / 'PCB/AMR_Orin_Converter'
names = ['Orin_12V_Daughtercard_DRAFT.kicad_sch', 'Orin_12V_Daughtercard_DRAFT.kicad_pcb',
         'Orin_12V_Daughtercard_DRAFT.kicad_pro', 'Orin_Candidates.kicad_sym',
         'sym-lib-table', 'fp-lib-table']
names += [str(p.relative_to(BASE)) for p in (BASE/'Orin_Candidates.pretty').glob('*.kicad_mod')]
for name in names: assert (BASE/name).read_bytes() == (DEST/name).read_bytes(), name
assert len(names) == 8
for name in ('sym-lib-table', 'fp-lib-table'):
    text = (DEST/name).read_text()
    assert '${KIPRJMOD}/' in text and 'D:/' not in text
def graph(path):
    doc = ET.parse(path).getroot()
    return ({c.attrib['ref']: (c.findtext('value'), c.findtext('footprint'))
             for c in doc.findall('./components/comp')},
            {n.attrib['name']: {(v.attrib['ref'],v.attrib['pin']) for v in n.findall('node')}
             for n in doc.findall('./nets/net')})
assert graph(BASE/'orin-promoted.xml') == graph(BASE/'orin-candidate.xml')
erc = json.loads((BASE/'orin-promoted-erc.json').read_text())
assert not any(v for sheet in erc['sheets'] for v in sheet['violations'])
drc = json.loads((BASE/'orin-promoted-drc.json').read_text())
assert not drc['violations'] and not drc['schematic_parity']
assert len(drc['unconnected_items']) == 27
calc = json.loads(subprocess.check_output([sys.executable,str(BASE/'usb_coordination_calc.py')],text=True))
assert calc == json.loads((BASE/'usb-coordination-calculations.json').read_text())
assert calc['monitor_hysteresis_resistor_ohm'] == 2210000
assert calc['monitor_corners'] == 4096
assert any('Q6 hot off-state' in t for t in calc['excluded_qualification_terms'])
for label, endpoints in [('primary_ov_rising_V',(5.197616,5.240064)),
                         ('primary_ov_falling_V',(5.191059,5.234620))]:
    assert all(abs(a-b)<1e-6 for a,b in zip(calc[label],endpoints))
main = REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
assert hashlib.sha256((main/'AMR_Power_Safety_A.kicad_pcb').read_bytes()).hexdigest() == '910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4'
assert hashlib.sha256((main/'06_regulators_logic.kicad_sch').read_bytes()).hexdigest() == '87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab'
main_xml = ET.parse(BASE/'main-after.xml').getroot()
r45 = main_xml.find("./components/comp[@ref='R45']")
assert '33.2k' in r45.findtext('value'), r45.findtext('value')
helpers = list(BASE.glob('*.py'))
for path in helpers: ast.parse(path.read_text(encoding='utf-8'),filename=str(path))
assert not any(DEST.glob('*.lck')) and not any(BASE.glob('*.lck'))
print(json.dumps({'result':'PASS','promoted_native_library_files_byte_identical':len(names),
    'portable_tables':'PASS','promoted_graph':'PASS10parts/5nets',
    'promoted_erc':0,'promoted_drc_violations':0,'promoted_parity':0,'unconnected':27,
    'USB_model_JSON_report_numbers':'PASS4096corners/2.21M',
    'Q6_leakage':'EXCLUDED HOLD before monitor/R45 integration',
    'native_main_board_sheet06':'UNCHANGED final Oct12 boundary checkpoint',
    'native_R45':'33.2k UNCHANGED','helper_AST_checks':len(helpers),
    'fabrication_simulation_hardware':'NOT RUN / NOT RELEASED'},indent=2))
