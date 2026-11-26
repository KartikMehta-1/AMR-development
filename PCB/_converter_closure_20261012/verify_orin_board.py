"""Read-only native placement/connectivity checks. JSON stdout only."""
import copy
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import pcbnew
from build_orin_candidate import parse, kid, kids, Q

BASE = Path(__file__).resolve().parent
target = Path(sys.argv[1]) if len(sys.argv) > 1 else BASE / 'Orin_12V_Daughtercard_DRAFT.kicad_pcb'
before = parse((BASE / 'Orin_12V_Daughtercard_before_primary_repair.kicad_pcb').read_text())
expected = copy.deepcopy(before)
old_name = 'Net-(U1-ON/OFF_N)'
new_name = 'Net-(U1-ON{slash}OFF_N)'
for net in kids(expected, 'net'):
    if str(net[2]) == old_name: net[2] = Q(new_name)
for fp in kids(expected, 'footprint'):
    props = {str(p[1]): p for p in kids(fp, 'property')}
    ref = str(props['Reference'][2])
    if ref in {'H1', 'H2', 'H3', 'H4'}:
        kid(fp, 'attr').append('board_only')
        if ref in {'H1', 'H2'}: kid(props['Reference'], 'at')[2] = '4'
    for pad in kids(fp, 'pad'):
        net = kid(pad, 'net')
        if net and str(net[2]) == old_name: net[2] = Q(new_name)
note = next(v for v in kids(expected, 'gr_text') if str(v[1]) == '12V ONLY / KEEP ORIN DISCONNECTED')
kid(note, 'at')[2] = '4'
assert parse(target.read_text()) == expected, 'Only intended objects may change'
board = pcbnew.LoadBoard(str(target))
fps = {fp.GetReference(): fp for fp in board.GetFootprints()}
electrical = {'J1', 'J2', 'U1', 'R1', *(f'C{i}' for i in range(1, 7))}
assert set(fps) == electrical | {'H1', 'H2', 'H3', 'H4'}
assert len(list(board.GetPads())) == 40
assert len(list(board.GetTracks())) == board.GetAreaCount() == 0
assert board.GetCopperLayerCount() == 2
# Native outline centerlines define dimensions; pcbnew's bbox includes line width.
edges = [x for x in board.GetDrawings() if x.GetLayer() == pcbnew.Edge_Cuts]
assert len(edges) == 4
points = [p for edge in edges for p in (edge.GetStart(), edge.GetEnd())]
assert (min(p.x for p in points), min(p.y for p in points)) == (0, 0)
assert round(pcbnew.ToMM(max(p.x for p in points)), 5) == 70
assert round(pcbnew.ToMM(max(p.y for p in points)), 5) == 95
xml = ET.parse(BASE / 'orin-candidate.xml').getroot()
nodes = {(p.attrib['ref'], p.attrib['pin']): n.attrib['name']
         for n in xml.findall('./nets/net') for p in n.findall('node')}
checked = 0
for ref in electrical:
    for pad in fps[ref].Pads():
        if not pad.GetNumber():
            assert pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH
            continue
        name = nodes[(ref, pad.GetNumber())]
        if name == old_name: name = new_name
        assert pad.GetNetname() == name, (ref, pad.GetNumber(), pad.GetNetname(), name)
        checked += 1
assert checked == 32  # Headers' duplicate legs retain their logical pole numbers.
for i in range(1, 5):
    fp = fps[f'H{i}']
    assert fp.GetAttributes() & pcbnew.FP_BOARD_ONLY
    assert all(p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH and not p.GetNetname() for p in fp.Pads())
    pos = fp.Reference().GetPosition()
    assert 0 < pcbnew.ToMM(pos.x) < 70 and 0 < pcbnew.ToMM(pos.y) < 95
raw = {'1': (0,12.7), '2': (0,7.62), '3': (0,0),
       '4': (20.32,0), '5': (20.32,10.16), '6': (20.32,20.32)}
origin = fps['U1'].GetPosition()
for pad in fps['U1'].Pads():
    pos = pad.GetPosition() - origin
    assert tuple(round(pcbnew.ToMM(v), 5) for v in (pos.x, pos.y)) == raw[pad.GetNumber()]
report = json.loads((BASE / 'orin-board-drc.json').read_text())
assert not report['violations'] and not report['schematic_parity']
assert len(report['unconnected_items']) == 27
print(json.dumps({'result': 'PASS', 'board_sha256': hashlib.sha256(target.read_bytes()).hexdigest(),
    'electrical_components': 10, 'mechanical_board_only_holes': 4, 'footprints': 14,
    'physical_pads': 40, 'electrical_pads': checked, 'named_nets': 5,
    'layers': 2, 'nominal_board_mm': [70,95], 'tracks_vias_zones': 0,
    'drc_violations': 0, 'schematic_parity': 0, 'unconnected': 27,
    'raw_pad_map': 'PASS nominal maker rev6 recommended TOP view',
    'before_after': 'Only net-name encoding, 2 reference positions, 4 mechanical board-only flags and 1 drawing-note position changed',
    'qualification': 'Fit/drill/joint, electrical current/thermal, carrier and fabrication HOLD'}, indent=2))
