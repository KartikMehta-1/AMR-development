"""Emit one preview-annotation-only native repair; no writes."""
import hashlib
import sys
from pathlib import Path
from build_orin_candidate import parse, dump, kid, kids

BASE = Path(__file__).resolve().parent
path = BASE / 'Orin_12V_Daughtercard_DRAFT.kicad_pcb'
assert hashlib.sha256(path.read_bytes()).hexdigest() == '675adb7d7f909d4d934fab858d07713df3d60eb4da9f3218f9ca33096f445643'
old = path.read_text().rstrip('\n')
tree = parse(old)
assert dump(tree) == old
note = next(v for v in kids(tree, 'gr_text') if str(v[1]) == '12V ONLY / KEEP ORIN DISCONNECTED')
assert kid(note, 'at')[1:3] == ['35', '10']
kid(note, 'at')[2] = '4'  # Clear both connector references on the combined preview.
patch = ('*** Begin Patch\n*** Update File: ' + path.as_posix() + '\n@@\n-'
         + old + '\n+' + dump(tree) + '\n*** End Patch\n')
assert sys.argv[1] == '--chunk'
index = int(sys.argv[2])
size = 16000
sys.stdout.reconfigure(encoding='utf-8')
if index == -1: print((len(patch) + size - 1) // size)
else:
    assert index >= 0 and index * size < len(patch)
    sys.stdout.write(patch[index * size:(index + 1) * size])
