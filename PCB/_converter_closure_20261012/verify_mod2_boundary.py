"""Independent saved-source/pad checks for the four-node MOD2 boundary."""
from pathlib import Path
import copy
import hashlib
import json
import runpy
import xml.etree.ElementTree as ET
import pcbnew

H = Path(__file__).resolve().parent
REPO = H.parents[1]
P = REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
B = P.parent / 'backup-before-converter-boundary-20261012'
L = runpy.run_path(str(REPO / 'PCB/_readability_cleanup_20261008/layout_tools.py'))
c, cs, parse = L['child'], L['children'], L['parse']
name = '06_regulators_logic.kicad_sch'
old = parse((B / name).read_text(encoding='utf-8'))
new = parse((P / name).read_text(encoding='utf-8'))
expected = copy.deepcopy(old)
syms = cs(expected, 'symbol')
mod = next(s for s in syms if L['prop'](s, 'Reference')[2] == 'MOD2')
c(mod, 'lib_id')[1] = L['Quoted']('Connector_Generic:Conn_01x04')
c(mod, 'at')[2] = '246.38'
mod[:] = [s for s in mod if not (isinstance(s, list) and s and s[0] == 'pin' and str(s[1]) in {'5', '6'})]
L['prop'](mod, 'Description')[2] = L['Quoted'](
    'Supported Orin converter interface: IN+/IN-/OUT+/OUT- only; raw i1C control pins stay on daughtercard')
expected[:] = [s for s in expected if not (isinstance(s, list) and s and s[0] == 'no_connect'
              and c(s, 'at')[1:] in (['177.8', '254'], ['177.8', '256.54']))]
for note in cs(expected, 'text'):
    note[1] = L['Quoted'](str(note[1]).replace('pins5/6 remain NC.', 'only power nodes1-4 reach PCB-A.')
                         .replace('Pins5/6 are NC placeholders, not raw module enable/power-good.',
                                  'Raw enable/trim pins belong only on the converter daughtercard.'))
assert expected == new, 'Unexpected source-object change'
for src in B.iterdir():
    if src.is_file() and src.name not in {name, 'AMR_Power_Safety_A.kicad_pcb'}:
        assert src.read_bytes() == (P / src.name).read_bytes(), src.name
for src in (B / 'AMR_Power.pretty').iterdir():
    assert src.read_bytes() == (P / 'AMR_Power.pretty' / src.name).read_bytes(), src.name
pcb_name = 'AMR_Power_Safety_A.kicad_pcb'
board_before = parse((B / pcb_name).read_text(encoding='utf-8'))
board_after = parse((P / pcb_name).read_text(encoding='utf-8'))
removed = {'unconnected-(MOD2-Pin_5-Pad5)', 'unconnected-(MOD2-Pin_6-Pad6)'}
board_before[:] = [s for s in board_before if not (isinstance(s, list) and s and s[0] == 'net' and s[2] in removed)]
assert board_before == board_after, 'Unexpected board-object change'
before_xml = ET.parse(REPO / 'PCB/_physical_closure_20261010/after.xml')
after_xml = ET.parse(H / 'main-after.xml')
def nets(doc):
    return {n.get('name'): sorted((p.get('ref'), p.get('pin')) for p in n.findall('node'))
            for n in doc.findall('./nets/net')}
old_nets, new_nets = nets(before_xml), nets(after_xml)
assert {k: v for k, v in old_nets.items() if k not in removed} == new_nets
assert old_nets['unconnected-(MOD2-Pin_5-Pad5)'] == [('MOD2', '5')]
assert old_nets['unconnected-(MOD2-Pin_6-Pad6)'] == [('MOD2', '6')]
assert len(after_xml.findall('./components/comp')) == 194 and len(new_nets) == 135
native = parse((H / 'main-native.net').read_text(encoding='utf-8'))
expected_pad = {}
for net in cs(c(native, 'nets'), 'net'):
    for endpoint in cs(net, 'node'):
        expected_pad[(str(c(endpoint, 'ref')[1]), str(c(endpoint, 'pin')[1]))] = str(c(net, 'name')[1])
board = pcbnew.LoadBoard(str(P / pcb_name))
fps = list(board.GetFootprints())
assert len(fps) == 190
npads = 0
for fp in fps:
    for pad in fp.Pads():
        npads += 1
        pin = pad.GetNumber()
        if pin:
            assert expected_pad[(fp.GetReference(), pin)] == pad.GetNetname(), (fp.GetReference(), pin)
        else:
            assert not pad.GetNetname()
assert npads == 600 and not list(board.GetTracks()) and board.GetAreaCount() == 0
erc = json.loads((H / 'main-erc.json').read_text(encoding='utf-8'))
assert sum(len(s['violations']) for s in erc['sheets']) == 0
drc = json.loads((H / 'main-drc.json').read_text(encoding='utf-8'))
assert not drc['violations']
assert len(drc['schematic_parity']) == 4
assert all(x['type'] == 'missing_footprint' for x in drc['schematic_parity'])
result = {'components': 194, 'named_nets': 135, 'physical_footprints': 190,
          'physical_pads': 600, 'existing_real_net_memberships': 'PASS unchanged',
          'all_other_source_objects_files': 'PASS unchanged',
          'all_board_objects_except_two_unused_declarations': 'PASS unchanged',
          'every_physical_pad_net': 'PASS', 'erc': 0, 'drc_violations': 0,
          'unconnected': len(drc['unconnected_items']), 'schematic_parity': 4,
          'remaining_parity': ['J7 DNP', 'J11 DNP', 'K2 DNP', 'RPRE1 DNP'],
          'routing': 'NOT STARTED', 'hardware_simulation': 'NOT RUN',
          'visual': 'PENDING separate actual image inspection',
          'board_sha256': hashlib.sha256((P / pcb_name).read_bytes()).hexdigest(),
          'sheet06_sha256': hashlib.sha256((P / name).read_bytes()).hexdigest()}
(H / 'main-boundary-verification.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
print(json.dumps(result, indent=2))
