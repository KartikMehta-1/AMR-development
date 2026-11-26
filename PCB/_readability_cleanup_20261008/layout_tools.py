"""Schematic presentation helpers. Emit patches; never write native files."""
import copy
import difflib
import json
import math
import re
import runpy
import uuid
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PROJECT = REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
BACKUP = PROJECT.parent / 'backup-before-full-readability-20261008'
nodes = runpy.run_path(str(REPO / 'PCB/_review_ui_controls/inspect_schematic.py'))['nodes']

class Quoted(str):
    pass

def parse(raw):
    stack = []
    result = None
    for t in re.findall(r'"(?:\\.|[^"\\])*"|[()]|[^\s()]+', raw):
        if t == '(':
            a = []
            if stack: stack[-1].append(a)
            else: result = a
            stack.append(a)
        elif t == ')': stack.pop()
        else: stack[-1].append(Quoted(json.loads(t)) if t.startswith('"') else t)
    assert not stack
    return result

def dump(a):
    if isinstance(a, list): return '(' + ' '.join(map(dump, a)) + ')'
    if isinstance(a, Quoted): return json.dumps(str(a), ensure_ascii=False)
    return str(a)

def child(a, key):
    return next((x for x in a[1:] if isinstance(x, list) and x[0] == key), None)

def children(a, key):
    return [x for x in a[1:] if isinstance(x, list) and x[0] == key]

def prop(a, name):
    return next(x for x in children(a, 'property') if x[1] == name)

def fmt(v): return f'{float(v):.5f}'.rstrip('0').rstrip('.') or '0'

def set_at(a, x, y, angle=None):
    at = child(a, 'at')
    at[1:3] = [fmt(x), fmt(y)]
    if angle is not None:
        if len(at) == 3: at.append(fmt(angle))
        else: at[3] = fmt(angle)

def font(a, size):
    effects = child(a, 'effects')
    child(child(effects, 'font'), 'size')[1:] = [fmt(size)] * 2

def justify(a, *values):
    e = child(a, 'effects')
    e[:] = [x for x in e if not (isinstance(x, list) and x[0] == 'justify')]
    # KiCad represents centred fields by omitting justification. "center" is
    # not a valid native token and can cause a partial schematic load.
    values=tuple(v for v in values if v!='center')
    if values: e.append(['justify', *values])

def move(a, dx, dy):
    # Only drawing coordinates: do not alter embedded-library coordinates.
    for key in ('at', 'xy'):
        def walk(v):
            if not isinstance(v, list): return
            if v and v[0] == key:
                v[1:3] = [fmt(float(v[1]) + dx), fmt(float(v[2]) + dy)]
            else:
                for item in v: walk(item)
        walk(a)

def uid(): return str(uuid.uuid4())

def wire(p, q):
    return ['wire', ['pts', ['xy', *map(fmt, p)], ['xy', *map(fmt, q)]],
            ['stroke', ['width', '0'], ['type', 'default']], ['uuid', Quoted(uid())]]

def label(name, p, angle=0, size=1.0):
    return ['label', Quoted(name), ['at', *map(fmt, p), fmt(angle)],
            ['effects', ['font', ['size', fmt(size), fmt(size)]], ['justify', 'left', 'bottom']],
            ['uuid', Quoted(uid())]]

def text(content, x, y, size=1.0):
    return ['text', Quoted(content), ['exclude_from_sim', 'no'], ['at', fmt(x), fmt(y), '0'],
            ['effects', ['font', ['size', fmt(size), fmt(size)]], ['justify', 'left', 'top']],
            ['uuid', Quoted(uid())]]

def load(filename, baseline=False):
    raw = ((BACKUP if baseline else PROJECT) / filename).read_text(encoding='utf-8')
    return raw, [(n, parse(n)) for n in nodes(raw)]

def emit(filename, raw, entries, additions=()):
    updated = raw
    for original, a in entries:
        if a is None: replacement = ''
        elif parse(original) == a: continue
        else: replacement = dump(a)
        assert updated.count(original) == 1
        updated = updated.replace(original, replacement, 1)
    if additions:
        i = updated.rfind(')')
        updated = updated[:i] + '\n\t' + '\n\t'.join(map(dump, additions)) + '\n' + updated[i:]
    if updated == raw: return ''
    diff = list(difflib.unified_diff(raw.splitlines(), updated.splitlines(), n=2, lineterm=''))[2:]
    return '*** Update File: ' + (PROJECT / filename).as_posix() + '\n' + '\n'.join('@ @' if False else ('@@' if ln.startswith('@@') else ln) for ln in diff) + '\n'

def pins(symbol, libraries):
    lib = libraries[str(child(symbol, 'lib_id')[1])]
    at = child(symbol, 'at')
    x, y, angle = map(float, at[1:4])
    mirror = child(symbol, 'mirror')
    out = {}
    for unit in children(lib, 'symbol'):
        for p in children(unit, 'pin'):
            pa = child(p, 'at')
            px, py, direction = map(float, pa[1:4])
            if mirror:
                if mirror[1] == 'x': py = -py; direction = -direction
                else: px = -px; direction = 180-direction
            c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
            out[str(child(p, 'number')[1])] = (
                (round(x + px*c - py*s, 5), round(y - px*s - py*c, 5)),
                (direction + angle) % 360)
    return out

def libraries(entries):
    lib = next(a for _, a in entries if a[0] == 'lib_symbols')
    return {str(s[1]): s for s in children(lib, 'symbol')}

def normalize_labels(entries):
    for _, a in entries:
        if a and a[0] == 'label': justify(a, 'left', 'bottom')

def horizontal_field(symbol, name, x, y, size=1.0, align='left'):
    p = prop(symbol, name)
    angle = float(child(symbol, 'at')[3]) % 180
    set_at(p, x, y, angle)
    font(p, size)
    justify(p, align)

if __name__ == '__main__':
    import sys
    for filename in sys.argv[1:]:
        raw, entries = load(filename)
        lib = libraries(entries)
        print(filename)
        for _, a in entries:
            if a[0] == 'symbol':
                print(str(prop(a, 'Reference')[2]), child(a, 'at')[1:], pins(a, lib))
            elif a[0] == 'sheet':
                print('SHEET',prop(a,'Sheetname')[2],child(a,'at')[1:],len(children(a,'pin')))
            elif a[0] == 'text':
                print('NOTE', child(a,'at')[1:], str(a[1]).split('\n')[0])
