"""Emit a bounded native-board repair patch in chunks. No file writes."""
import copy
import hashlib
import sys
from pathlib import Path
from build_orin_candidate import parse, dump, kid, kids, Q

BASE = Path(__file__).resolve().parent
path = BASE / 'Orin_12V_Daughtercard_DRAFT.kicad_pcb'
backup = BASE / 'Orin_12V_Daughtercard_before_primary_repair.kicad_pcb'
assert path.read_bytes() == backup.read_bytes(), 'Unexpected concurrent native edit'
old = path.read_text(encoding='utf-8').rstrip('\n')
tree = parse(old)
assert dump(tree) == old, 'Formatting must be preserved'
expected = copy.deepcopy(tree)
rename = {'Net-(U1-ON/OFF_N)': 'Net-(U1-ON{slash}OFF_N)'}
changed_nets = 0
for net in kids(tree, 'net'):
    if str(net[2]) in rename:
        net[2] = Q(rename[str(net[2])])
        changed_nets += 1
mounts = 0
changed_pads = 0
for fp in kids(tree, 'footprint'):
    props = {str(p[1]): p for p in kids(fp, 'property')}
    ref = str(props['Reference'][2])
    if ref in {'H1', 'H2', 'H3', 'H4'}:
        attrs = kid(fp, 'attr')
        assert 'board_only' not in attrs
        attrs.append('board_only')
        if ref in {'H1', 'H2'}:
            at = kid(props['Reference'], 'at')
            assert float(at[2]) == -4.15
            at[2] = '4'
        mounts += 1
    for pad in kids(fp, 'pad'):
        net = kid(pad, 'net')
        if net and str(net[2]) in rename:
            assert ref in {'R1', 'U1'}
            net[2] = Q(rename[str(net[2])])
            changed_pads += 1
assert (changed_nets, changed_pads, mounts) == (1, 2, 4)
new = dump(tree)
patch = ('*** Begin Patch\n*** Update File: ' + path.as_posix() + '\n@@\n-'
         + old + '\n+' + new + '\n*** End Patch\n')
assert sys.argv[1] == '--chunk'
index = int(sys.argv[2])
size = 16000
if index == -1:
    print((len(patch) + size - 1) // size)
else:
    assert index >= 0 and index * size < len(patch)
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stdout.write(patch[index * size:(index + 1) * size])
