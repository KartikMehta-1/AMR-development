"""Emit scoped MOD2 power-boundary patches; never write native files."""
from pathlib import Path
import copy
import difflib
import hashlib
import json
import runpy
import sys

REPO = Path(__file__).resolve().parents[2]
PROJECT = REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
BACKUP = PROJECT.parent / 'backup-before-converter-boundary-20261012'
L = runpy.run_path(str(REPO / 'PCB/_readability_cleanup_20261008/layout_tools.py'))
child, children, parse = L['child'], L['children'], L['parse']
raw, entries = L['load']('06_regulators_logic.kicad_sch')
source = PROJECT / '06_regulators_logic.kicad_sch'
assert source.read_bytes() == (BACKUP / source.name).read_bytes(), 'Source drift'
before = parse(raw)
lib = child(before, 'lib_symbols')
libraries = {str(s[1]): s for s in children(lib, 'symbol')}
target = next(s for _, s in entries if s[0] == 'symbol' and
              str(L['prop'](s, 'Reference')[2]) == 'MOD2')
old_pins = L['pins'](target, libraries)
assert child(target, 'lib_id')[1] == 'Connector_Generic:Conn_01x06'
assert child(target, 'at')[1:] == ['182.88', '248.92', '0']
old_uuid = str(child(target, 'uuid')[1])
child(target, 'lib_id')[1] = L['Quoted']('Connector_Generic:Conn_01x04')
child(target, 'at')[2] = '246.38'
target[:] = [s for s in target if not (isinstance(s, list) and s and
              s[0] == 'pin' and str(s[1]) in {'5', '6'})]
L['prop'](target, 'Description')[2] = L['Quoted'](
    'Supported Orin converter interface: IN+/IN-/OUT+/OUT- only; raw i1C control pins stay on daughtercard')
new_pins = L['pins'](target, libraries)
assert set(new_pins) == {'1', '2', '3', '4'}
assert all(old_pins[n] == new_pins[n] for n in new_pins), (old_pins, new_pins)
removed_nc = []
updated_entries = []
note_changes = 0
for original, node in entries:
    if node[0] == 'no_connect' and child(node, 'at')[1:] in (
            ['177.8', '254'], ['177.8', '256.54']):
        removed_nc.append(str(child(node, 'uuid')[1]))
        updated_entries.append((original, None))
    else:
        if node[0] == 'text':
            text = str(node[1])
            new = text.replace('pins5/6 remain NC.', 'only power nodes1-4 reach PCB-A.')
            new = new.replace('Pins5/6 are NC placeholders, not raw module enable/power-good.',
                              'Raw enable/trim pins belong only on the converter daughtercard.')
            if new != text:
                note_changes += 1
                node[1] = L['Quoted'](new)
        updated_entries.append((original, node))
assert len(removed_nc) == 2 and note_changes == 2
sheet_patch = L['emit'](source.name, raw, updated_entries)
pcb_path = PROJECT / 'AMR_Power_Safety_A.kicad_pcb'
pcb_raw = pcb_path.read_text(encoding='utf-8')
assert pcb_path.read_bytes() == (BACKUP / pcb_path.name).read_bytes(), 'Board drift'
pcb_lines = pcb_raw.splitlines()
drop = ['unconnected-(MOD2-Pin_5-Pad5)', 'unconnected-(MOD2-Pin_6-Pad6)']
removed_board = [line for line in pcb_lines if any(name in line for name in drop)]
assert len(removed_board) == 2
assert all(line.strip().startswith('(net ') for line in removed_board)
pcb_new = '\n'.join(line for line in pcb_lines if line not in removed_board) + '\n'
a, b = parse(pcb_raw), parse(pcb_new)
assert children(a, 'footprint') == children(b, 'footprint')
assert len(children(a, 'net')) - len(children(b, 'net')) == 2
diff = list(difflib.unified_diff(pcb_raw.splitlines(), pcb_new.splitlines(), n=2,
                               lineterm=''))[2:]
board_patch = '*** Update File: ' + pcb_path.as_posix() + '\n' + '\n'.join(
    '@@' if line.startswith('@@') else line for line in diff) + '\n'
audit = {'sheet_sha256_before': hashlib.sha256(source.read_bytes()).hexdigest(),
         'board_sha256_before': hashlib.sha256(pcb_path.read_bytes()).hexdigest(),
         'MOD2_uuid': old_uuid, 'power_pin_absolute_ends_unchanged': True,
         'removed_nc_uuids': removed_nc, 'note_nodes_changed': note_changes,
         'removed_unused_board_nets': drop, 'existing_board_footprints_unchanged': True,
         'counts_expected': {'components': 194, 'named_nets': 135, 'footprints': 190,
                             'physical_pads': 600, 'parity_warnings': 4}}
if '--audit' in sys.argv:
    print(json.dumps(audit, indent=2))
else:
    print('*** Begin Patch\n' + sheet_patch + board_patch + '*** End Patch')
