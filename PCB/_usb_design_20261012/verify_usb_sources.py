"""Read-only source/placement checks. Not hardware or fabrication approval."""
import ast
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parent
REPO = BASE.parents[1]
sys.path.insert(0, str(REPO / 'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse, dump, kid, kids

USB = REPO / 'PCB/AMR_USB_Converter'
OV = BASE / 'OV_Candidate'
NAME = 'USB_5V_Daughtercard_DRAFT'

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def xml_graph(path):
    root = ET.parse(path).getroot()
    comps = {c.attrib['ref']: c for c in root.findall('./components/comp')}
    graph = {n.attrib['name']: {(v.attrib['ref'], v.attrib['pin'])
             for v in n.findall('node')} for n in root.findall('./nets/net')}
    return root, comps, graph

def pairs(text):
    return {tuple(v.split('.')) for v in text.split()}

ux, uc, ug = xml_graph(BASE / 'usb-converter.xml')
assert len(uc) == 17 and len(ug) == 12
expected_usb = {
    '/COMMON_RETURN': 'C1.2 C2.2 C3.2 C4.2 C5.2 C6.2 C7.2 C8.2 J1.2 J2.2 R3.2 R4.2 U1.7 U1.11 U1.14 U1.19 U1.20 U1.21 U1.22',
    '/VIN_FUSED': 'C1.1 C2.1 C3.1 J1.1 U1.1 U1.17 U1.18',
    '/USB_5V_LOCAL': 'C4.1 C5.1 C6.1 C7.1 C8.1 C9.1 J2.1 R1.1 U1.5 U1.9 U1.10',
    '/FB_LOCAL': 'C9.2 R2.2 R3.1 U1.8',
    'Net-(R1-Pad2)': 'R1.2 R2.1',
    'Net-(U1-CBOOT)': 'R5.2 U1.3',
    'Net-(U1-RBOOT)': 'R5.1 U1.2',
    'Net-(U1-RT)': 'R4.1 U1.12',
    'Net-(U1-SYNC_MODE)': 'U1.6 U1.15',
    'unconnected-(U1-NC-Pad16)': 'U1.16',
    'unconnected-(U1-PG-Pad13)': 'U1.13',
    'unconnected-(U1-SW-Pad4)': 'U1.4',
}
assert ug == {n: pairs(p) for n, p in expected_usb.items()}, ug
assert uc['U1'].find("./fields/field[@name='MPN']").text == 'TPSM63610RDFR'
assert uc['C1'].find("./fields/field[@name='MPN']").text == 'UPW1H101MPD'
assert sha(USB / (NAME + '.kicad_sch')) == '2b6b3e13c12718804d89445988ea15d306435d57d846427d2b2da69a8156bc07'

ox, oc, og = xml_graph(BASE / 'ov-candidate.xml')
assert len(oc) == 18 and len(og) == 15
expected_ov = {
    '/PACK_NEG': 'C1.2 C2.2 C3.2 Q6.2 R3.2 R44.2 R48.2 R5.2 U1.4 U2.2',
    '/USB_5V': 'R1.1 R43.1',
    '/USB_AUX_FUSED_POS': 'C1.1 C3.1 U1.2 U2.5',
    '/USB_EN_UVLO': 'Q6.3 R43.2 R44.1 R6.2 U2.1 U9.1',
    '/USB_OV_SENSE': 'R2.2 R3.1 U2.4',
    'Net-(Q6-G)': 'Q6.1 R47.2 R48.1',
    'Net-(R1-Pad2)': 'R1.2 R2.1',
    'Net-(U1-VOUT_2V5)': 'C2.1 R4.1 U1.6',
    'Net-(U2-IN+)': 'R4.2 R5.1 R6.1 U2.3',
    'Net-(X1-GPIO_3V3)': 'R47.1 X1.1',
}
for net, membership in expected_ov.items():
    assert og[net] == pairs(membership), (net, og[net])
assert sorted(next(iter(p))[1] for n,p in og.items() if n not in expected_ov) == ['1','3','5','7','8']
ov_source = OV / 'PCB_A_USB_OV_Candidate.kicad_sch'
assert sha(ov_source) == '4cb37f2bfa8965ea894f7c62bdab67c3c97ffd12b0246858f826d32f5cb350f7'
ov_native = parse(ov_source.read_text())
physical = []
excluded = []
for s in kids(ov_native, 'symbol'):
    ref = next(v[2] for v in kids(s,'property') if v[1] == 'Reference')
    if ref.startswith('#'): continue
    physical.append(ref) if kid(s,'on_board')[1] == 'yes' else excluded.append(ref)
    assert kid(s,'in_bom')[1] == kid(s,'on_board')[1]
assert set(physical) == {'U1','U2', *('R'+str(i) for i in range(1,7)), 'C1','C2','C3'}
assert set(excluded) == {'Q6','R43','R44','R47','R48','X1','U9'}

boardpath = USB / (NAME + '.kicad_pcb')
board = parse(boardpath.read_text())
fps = kids(board,'footprint')
refs = {next(v[2] for v in kids(fp,'property') if v[1] == 'Reference'): fp for fp in fps}
assert len(refs) == 21 and set(refs) == set(uc) | {'H1','H2','H3','H4'}
assert sum(len(kids(fp,'pad')) for fp in fps) == 70
assert len([v for v in kid(board,'layers')[1:] if v[2] == 'signal']) == 4
assert not any(kids(board,t) for t in ('segment','arc','via','zone'))
assert not (USB / (NAME + '.kicad_dru')).exists(), 'No custom clearance waivers expected'
padnets = {(r,p):n for n, members in ug.items() for r,p in members}
electrical_pad_count = 0
npth = 0
for ref, fp in refs.items():
    if ref.startswith('H'):
        assert 'board_only' in kid(fp,'attr')
    for pad in kids(fp,'pad'):
        number = str(pad[1])
        if number:
            electrical_pad_count += 1
            assert kid(pad,'net')[2] == padnets[(ref,number)], (ref, number)
        else:
            npth += 1
            assert pad[2] == 'np_thru_hole' and kid(pad,'net') is None
    if ref in uc:
        assert str(fp[1]) == uc[ref].findtext('footprint')
        schematic = parse((USB / (NAME+'.kicad_sch')).read_text())
        root_uuid = str(kid(schematic,'uuid')[1])
        assert str(kid(fp,'path')[1]).split('/') == ['', root_uuid, uc[ref].findtext('tstamps').strip('/')], (ref, kid(fp,'path'),uc[ref].findtext('tstamps'))
assert (electrical_pad_count,npth) == (62,8)
edges = kids(board,'gr_line')
assert len(edges) == 4
corners = {tuple(map(float,kid(e,k)[1:3])) for e in edges for k in ('start','end')}
assert corners == {(0.,0.),(70.,0.),(70.,95.),(0.,95.)}

landpath = USB / 'USB_Candidates.pretty/TI_RDF0022A_MakerLand_DRAFT.kicad_mod'
land = parse(landpath.read_text())
assert sha(landpath) == '2c05b003169d8f8267cabc898fc02c4cdcf39eb48403cb0d6865f0c11b5fe7bf'
assert len(kids(land,'pad')) == 22
def bare_pad(p):
    return [v for v in p if not isinstance(v,list) or v[0] not in {'net','uuid'}]
assert [bare_pad(p) for p in kids(refs['U1'],'pad')] == kids(land,'pad')
windows = [p for p in kids(land,'fp_poly') if kid(p,'layer')[1] == 'F.Paste']
assert len(windows) == 12
areas = []
for w in windows:
    points = [tuple(map(float,p[1:])) for p in kid(w,'pts')[1:]]
    areas.append(abs(sum(points[i][0]*points[(i+1)%len(points)][1] -
                         points[(i+1)%len(points)][0]*points[i][1]
                         for i in range(len(points))))/2)
paste_percent = sum(areas)/(4*3.3*1)*100
assert 81.7 < paste_percent < 82.0

before = parse((BASE / 'backup-before-usb-placement-repair' / (NAME+'.kicad_pcb')).read_text())
def normalize_placement(v):
    v = copy.deepcopy(v)
    for fp in kids(v,'footprint'):
        ref = next(p[2] for p in kids(fp,'property') if p[1] == 'Reference')
        if ref in {'J1','J2','C2','C3','C4','C5'}: kid(fp,'at')[1] = 'PLACEMENT_X'
        if ref == 'R4':
            p = next(p for p in kids(fp,'property') if p[1] == 'Reference')
            kid(p,'at')[1:] = ['FIELD_ONLY']
    return dump(v)
assert normalize_placement(before) == normalize_placement(board), 'Unexpected non-placement change'
for name in ('usb-converter-erc.json','ov-candidate-erc.json'):
    report = json.loads((BASE/name).read_text())
    assert sum(len(s.get('violations',[])) for s in report['sheets']) == 0
drc = json.loads((BASE/'usb-board-drc.json').read_text())
assert len(drc['violations']) == 0 and len(drc['schematic_parity']) == 0
assert len(drc['unconnected_items']) == 50
for path, expected in {
    'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb': '910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4',
    'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/06_regulators_logic.kicad_sch': '87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab',
    'PCB/AMR_Orin_Converter/Orin_12V_Daughtercard_DRAFT.kicad_pcb': '25d646f55f4b71f16806ff22eef35b88dc5eaa386084111568bde67e121cbeb9',
}.items():
    assert sha(REPO/path) == expected, path
for helper in BASE.glob('*.py'): ast.parse(helper.read_text(),filename=str(helper))
print(json.dumps({'status':'PASS','scope':'source/nominal placement only',
    'usb_components':len(uc),'usb_nets':len(ug),'ov_components':len(oc),
    'ov_physical':len(physical),'ov_context_excluded':len(excluded),
    'ov_nets':len(og),'board_footprints':len(fps),'numbered_pads':electrical_pad_count,
    'npth_pads':npth,'paste_coverage_percent':paste_percent,
    'drc_violations':0,'parity':0,'unconnected':50,
    'usb_board_sha256':sha(boardpath),'main_and_orin_preserved':True,
    'hardware_simulation_fabrication':'NOT RUN / NOT APPROVED'},indent=2))
