"""Read-only guard graph and conditional interval screen; not qualification."""
import hashlib
import itertools
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parent
REPO = BASE.parents[1]
sys.path.insert(0, str(REPO / 'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse, kid, kids

path = Path(sys.argv[1]) if len(sys.argv) > 1 else BASE / 'startup.xml'
xml = ET.parse(path).getroot()
cs = {c.attrib['ref']: c for c in xml.findall('./components/comp')}
expected = {
    'REF_2V5': [('U4','3'), ('U5','5'), ('R15','1'), ('C1','1'), ('C2','1')],
    'PACK_NEG': [('U4','1'), ('U5','3'), ('R16','2'), ('C1','2'), ('C2','2')],
    'USB_ALLOW': [('U5','2'), ('X1','1')],
    'GUARDED_EN': [('U4','2'), ('U5','4'), ('R15','2'), ('R16','1'), ('U9','1')],
}
graph = {n.attrib['name'].removeprefix('/'): sorted((p.attrib['ref'], p.attrib['pin']) for p in n.findall('node')) for n in xml.findall('./nets/net')}
assert {k:graph.get(k) for k in expected} == {k:sorted(v) for k,v in expected.items()}, 'Supervisor/open-drain guard topology absent or incorrect'
assert len(graph)==5 and [v for k,v in graph.items() if k not in expected]==[[('U5','1')]], 'NC pin is not isolated'
assert set(cs) == {'U4','U5','R15','R16','C1','C2','X1','U9'}
mpns = {'U4':'TLV803EA24DCKR','U5':'74AUP1G07GW,125',
        'R15':'CRCW0805150KFKEA','R16':'CRCW0805220KFKEA',
        'C1':'C0805C104K5RACTU','C2':'C0805C104K5RACTU'}
for ref, mpn in mpns.items():
    assert cs[ref].find("./fields/field[@name='MPN']").text == mpn, ref
for ref in ('X1','U9'):
    assert cs[ref].find('property[@name="exclude_from_bom"]') is not None
    assert cs[ref].find('footprint') is None

sch = BASE / 'Startup_Detail/PCB_A_USB_Startup_DRAFT.kicad_sch'
doc = parse(sch.read_text())
libs = {str(s[1]): s for s in kids(kid(doc,'lib_symbols'),'symbol')}
maps = {'U4': {'1':('GND','power_in'),'2':('RESET_N','open_collector'),'3':('VDD','power_in')},
        'U5': {'1':('NC','no_connect'),'2':('A_ALLOW','input'),'3':('GND','power_in'),'4':('Y_OD','open_collector'),'5':('VCC','power_in')}}
fps = {'U4':'SOT-323_SC-70','U5':'SOT-353_SC-70-5'}
for sym in kids(doc,'symbol'):
    ps = {str(p[1]): str(p[2]) for p in kids(sym,'property')}
    ref = ps['Reference']
    if ref not in maps:
        continue
    lib = libs[str(kid(sym,'lib_id')[1])]
    pins = {str(kid(p,'number')[1]): (str(kid(p,'name')[1]),str(p[1])) for sub in kids(lib,'symbol') for p in kids(sub,'pin')}
    assert pins == maps[ref], (ref,pins)
    assert ps['Footprint'] == 'Package_TO_SOT_SMD:'+fps[ref]
    fp = parse((Path('C:/Program Files/KiCad/9.0/share/kicad/footprints/Package_TO_SOT_SMD.pretty')/(fps[ref]+'.kicad_mod')).read_text())
    assert sorted(str(p[1]) for p in kids(fp,'pad') if str(p[1])) == sorted(maps[ref])

# Literal boundaries come from the separate lead/maker evidence, not the builder.
high = [(v/rp-i)/(1/rp+1/rd) for v,rp,rd,i in itertools.product(
    (2.498,2.502),(147000,153000),(215600,224400),(-1.2e-6,1.2e-6))]
assert 1.353729 < min(high) < 1.353731
assert 1.618289 < max(high) < 1.618291
assert min(high) > 1.23
clamps = [(v-.3)/147000+.75e-6+.1e-6 for v in (.7,1.7)]
assert max(clamps) < 15e-6
sink = 2.502/147000+.1e-6+.35e-6
assert 17.47040 < sink*1e6 < 17.47042, 'Buffer sink upper must include allocated released-supervisor source leakage'
assert sink < 20e-6
passive = [(.7/rp+i)/(1/rp+1/rd) for rp,rd,i in itertools.product(
    (147000,153000),(215600,224400),(-.85e-6,.85e-6))]
assert .498434 < max(passive) < .498436
assert max(passive) < .54
passive_with_allocated_supervisor = [(.7/rp+i)/(1/rp+1/rd) for rp,rd,i in itertools.product(
    (147000,153000),(215600,224400),(-1.2e-6,1.2e-6))]
assert .529520 < max(passive_with_allocated_supervisor) < .529523
assert max(passive_with_allocated_supervisor) < .54
low_0V2 = [(.2/rp+i)/(1/rp+1/rd) for rp,rd,i in itertools.product(
    (147000,153000),(215600,224400),(-1.6e-6,1.6e-6))]
assert .264475 < max(low_0V2) < .264478
injection_budget = 15e-6-(1.7-.3)/147000-.1e-6
assert 5.37618e-6 < injection_budget < 5.37620e-6
preserved = {
    'PCB/_usb_margin_20261013/OV_Revision_B/PCB_A_USB_Protection_RevB_DRAFT.kicad_sch':'f471189b4c27d7dc859cab7d7a87b54608ce9442cd3213a9e8f4f87256c3c711',
    'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch':'497ff5df2f7d84ffb007317a6e938c0609674acf5f916307ce071fc180af798b',
    'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_pcb':'76e33cea48dfcd2c92a463d55cca3d52b4f22e22c3186941928717bf26dff820',
    'PCB/AMR_Orin_Converter/Orin_12V_Daughtercard_DRAFT.kicad_pcb':'25d646f55f4b71f16806ff22eef35b88dc5eaa386084111568bde67e121cbeb9',
    'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/06_regulators_logic.kicad_sch':'87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab',
    'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb':'910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4',
}
for rel,want in preserved.items():
    assert hashlib.sha256((REPO/rel).read_bytes()).hexdigest() == want, rel
erc = json.loads((BASE/'startup-erc.json').read_text())
assert sum(len(s.get('violations',[])) for s in erc['sheets']) == 0
print(json.dumps({'source_gate':'PASS','physical_components':6,'excluded_contexts':2,
    'nets':len(graph),'ERC':0,'exact_pin_net_MPN_nominal_pad_number_checks':'PASS',
    'conditional_EN_HIGH_V':[min(high),max(high)],'conditional_enable_margin_mV':(min(high)-1.23)*1000,
    'conditional_supervisor_clamp_load_uA':[i*1e6 for i in clamps],
    'conditional_buffer_OFF_load_uA':sink*1e6,'conditional_below_0V7_passive_EN_max_V':max(passive),
    'below_0V7_injection_uA_excluding_supervisor':.85,
    'conditional_below_0V7_with_allocated_supervisor_EN_max_V':max(passive_with_allocated_supervisor),
    'held_zero_buffer_plus_U9_including_additional_Ioff_screen_V':1.6e-6/(1/153000+1/224400),
    'conditional_REF_0V2_buffer_plus_U9_including_additional_Ioff_screen_V':max(low_0V2),
    'required_max_intermediate_buffer_injection_uA':injection_budget*1e6,
    'unchanged_native_sources':len(preserved),'schematic_sha256':hashlib.sha256(sch.read_bytes()).hexdigest(),
    'qualification':'HOLD: intermediate-input leakage, exact-rail supervisor leakage, low/open/backpowered rail and dynamics; RevB accuracy/ICC holds remain'},indent=2))
