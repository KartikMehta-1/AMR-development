"""Read-only exact graph checker for exported KiCad .net evidence, never native source."""
from pathlib import Path
import json
import re
import hashlib
import sys

BASE = Path(__file__).resolve().parent
CANONICAL = BASE.parent / 'AMR_Power_Safety_A' / 'AMR_Power_Safety_A'
REFMAP = {
    'orin': {'U1': 'MOD2', **{f'C{i}': f'C{49+i}' for i in range(1, 7)}, 'R1': 'R90'},
    'usb': {'U1': 'MOD3', **{f'C{i}': f'C{55+i}' for i in range(1, 10)}, **{f'R{i}': f'R{90+i}' for i in range(1, 6)}},
}
OUTPUT_ALIASES = {
    '/Regulators Logic/ORIN_CONV_OUT_POS': '/Regulators Logic{slash}ORIN_CONV_OUT_POS',
    '/Regulators Logic/USB_5V': '/Regulators Logic{slash}USB_5V',
}

def parse_export(path):
    assert path.suffix == '.net', 'Only exported netlists may be parsed'
    tokens = re.findall(r'\(|\)|"(?:\\.|[^"\\])*"|[^()\s]+', path.read_text(encoding='utf-8'))
    stack = []
    result = None
    for token in tokens:
        if token == '(':
            node = []
            if stack:
                stack[-1].append(node)
            stack.append(node)
        elif token == ')':
            node = stack.pop()
            if not stack:
                result = node
        else:
            stack[-1].append(json.loads(token) if token.startswith('"') else token)
    assert not stack and result[0] == 'export'
    return result

def children(node, key):
    return [x for x in node[1:] if isinstance(x, list) and x and x[0] == key]

def one(node, key):
    found = children(node, key)
    return found[0] if found else [key]

def scalar(node, key):
    field = one(node, key)
    return field[1] if len(field) > 1 else ''

def fields_by_name(node):
    return {scalar(f, 'name'): f[-1] if len(f) > 2 else '' for f in children(one(node, 'fields'), 'field')}

def graph(path):
    tree = parse_export(path)
    comps = {}
    for c in children(one(tree, 'components'), 'comp'):
        ref = scalar(c, 'ref')
        assert ref not in comps, f'Duplicate reference {ref}'
        comps[ref] = c
    nets = {}
    for n in children(one(tree, 'nets'), 'net'):
        name = scalar(n, 'name')
        assert name not in nets
        nets[name] = frozenset((scalar(p, 'ref'), scalar(p, 'pin')) for p in children(n, 'node'))
    return comps, nets

def pin_net(nets, ref, pin):
    hits = [name for name, members in nets.items() if (ref, pin) in members]
    assert len(hits) == 1, (ref, pin, hits)
    return hits[0]

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def verify(graph_only=False):
    before, oldnets = graph(BASE / 'before.net')
    after, newnets = graph(BASE / 'after.net')
    if (BASE / 'post-close.net').is_file():
        post_close_components, post_close_nets = graph(BASE / 'post-close.net')
        assert after == post_close_components and newnets == post_close_nets
    assert len(before) == 194 and len(oldnets) == 135
    newrefs = set(REFMAP['orin'].values()) | set(REFMAP['usb'].values())
    assert set(after) == (set(before) - {'MOD2', 'MOD3'}) | newrefs
    assert len(after) == 215 and len(newnets) == 146, (len(after), len(newnets))
    for ref in set(before) - {'MOD2', 'MOD3'}:
        for key in ('value', 'footprint', 'fields', 'libsource', 'tstamps'):
            assert one(before[ref], key) == one(after[ref], key), (ref, key)
    # Legacy graph must be preserved exactly after removing obsolete adapter pins.
    unchanged = set(before) - {'MOD2', 'MOD3'}
    oldgroups = {frozenset(p for p in members if p[0] in unchanged) for members in oldnets.values()}
    newgroups = {frozenset(p for p in members if p[0] in unchanged) for members in newnets.values()}
    assert oldgroups - {frozenset()} == newgroups - {frozenset()}
    for name, members in oldnets.items():
        # Former sheet-local raw outputs now use explicit qualified root aliases.
        # KiCad encodes literal '/' inside a label as {slash}, independently of
        # the '/' used to delimit a real hierarchy path. Exactly two are allowed.
        expected_name = OUTPUT_ALIASES.get(name, name)
        assert expected_name in newnets, f'Unexpected legacy net rename: {name}'
        assert frozenset(p for p in members if p[0] in unchanged) == frozenset(p for p in newnets[expected_name] if p[0] in unchanged), name
    assert set(oldnets) - set(newnets) == set(OUTPUT_ALIASES)
    # Compare imported complete converter graph with only J1/J2 removed.
    for source, mapping in REFMAP.items():
        srccomps, srcnets = graph(BASE / f'{source}-source.net')
        for oldref, newref in mapping.items():
            for key in ('value', 'footprint'):
                oldfield = one(srccomps[oldref], key)
                newfield = one(after[newref], key)
                assert oldfield == newfield, (source, oldref, newref, key, oldfield, newfield)
            # Field order is not an electrical or sourcing change. Library placement
            # additionally supplies generic Description and absent Datasheet defaults.
            oldfields = fields_by_name(srccomps[oldref])
            newfields = fields_by_name(after[newref])
            for name, value in oldfields.items():
                if name == 'Description' or (name == 'Datasheet' and not value):
                    continue
                assert newfields.get(name) == value, (source, oldref, name, value, newfields.get(name))
            assert set(newfields) - set(oldfields) <= {'Description', 'Datasheet'}
        srcgroups = {frozenset((mapping[r], p) for r, p in members if r in mapping) for members in srcnets.values()}
        dstgroups = {frozenset((r, p) for r, p in members if r in mapping.values()) for members in newnets.values()}
        assert srcgroups - {frozenset()} == dstgroups - {frozenset()}, source
    # Integration endpoints and no bypasses.
    assert pin_net(newnets, 'F6', '2') == pin_net(newnets, 'MOD2', '1')
    assert pin_net(newnets, 'MOD2', '6') == pin_net(newnets, 'RSH3', '1')
    assert pin_net(newnets, 'F8', '2') == pin_net(newnets, 'MOD3', '1') == pin_net(newnets, 'MOD3', '18') == pin_net(newnets, 'MOD3', '17')
    assert pin_net(newnets, 'MOD3', '9') == pin_net(newnets, 'U9', '5') == pin_net(newnets, 'U9', '12')
    assert pin_net(newnets, 'MOD3', '9') != pin_net(newnets, 'J6', '1')
    assert newnets[pin_net(newnets, 'MOD3', '6')] == frozenset({('MOD3', '6'), ('MOD3', '15')})
    assert newnets[pin_net(newnets, 'MOD3', '8')] == frozenset({('MOD3', '8'), ('R92', '2'), ('R93', '1'), ('C64', '2')})
    returnname = pin_net(newnets, 'J1', '2')
    for ref, pins in [('MOD2', ('2', '4')), ('MOD3', ('7', '11', '14', '19', '20', '21', '22'))]:
        assert all(pin_net(newnets, ref, pin) == returnname for pin in pins), ref
    for ref, pin in [('MOD2', '5'), ('MOD3', '13'), ('MOD3', '4'), ('MOD3', '16')]:
        assert newnets[pin_net(newnets, ref, pin)] == frozenset({(ref, pin)})
    assert scalar(after['R90'], 'value') == '0R FIT = ON'
    assert scalar(after['R45'], 'value') == scalar(before['R45'], 'value')
    assert scalar(after['C63'], 'value') == '100nF 50V'
    # Compare unmodified saved files byte-for-byte. Never parse native source.
    permitted_changed = {'AMR_Power_Safety_A.kicad_sch', '06_regulators_logic.kicad_sch', 'sym-lib-table', 'fp-lib-table'}
    backup_files = [p for p in (BASE / 'backup-before').rglob('*') if p.is_file()]
    unchanged_file_count = 0
    byte_differences = {}
    for saved in backup_files:
        relative = saved.relative_to(BASE / 'backup-before')
        if relative.as_posix() not in permitted_changed:
            old_digest, current_digest = digest(saved), digest(CANONICAL / relative)
            if old_digest != current_digest:
                byte_differences[relative.as_posix()] = {'backup_sha256': old_digest,
                                                       'current_sha256': current_digest}
            else:
                unchanged_file_count += 1
    if not graph_only:
        assert not byte_differences, f'Unexpected byte changes: {byte_differences}'
        assert unchanged_file_count == 49
    board = CANONICAL / 'AMR_Power_Safety_A.kicad_pcb'
    backup = BASE / 'backup-before' / board.name
    board_unchanged = digest(board) == digest(backup)
    return {'status': 'PASS_GRAPH_ONLY' if graph_only else 'PASS', 'electrical_components': len(after), 'nets': len(newnets), 'legacy_components_preserved': 192, 'legacy_pin_graph_preserved': True, 'unchanged_legacy_net_names': 133, 'intentional_root_output_aliases': OUTPUT_ALIASES, 'converter_graphs_preserved': True, 'references': REFMAP, 'verified_backup_files': 53, 'unchanged_original_files': unchanged_file_count, 'native_byte_preservation': {'status': 'FAIL' if byte_differences else 'PASS', 'unexpected_byte_differences': byte_differences, 'allowed_intentional_original_files': sorted(permitted_changed), 'configuration_classification': 'COMPATIBILITY_HOLD; inspect post-close-metadata-diff.json' if byte_differences else 'No additional byte delta'}, 'board_unchanged': board_unchanged, 'physical_board_delta': 'NOT APPLIED' if board_unchanged else 'SEPARATE VERIFICATION REQUIRED', 'native_hashes': {p.name: digest(p) for p in CANONICAL.iterdir() if p.suffix in {'.kicad_sch', '.kicad_pcb', '.kicad_pro'}}, 'netlist_hashes': {p.name: digest(p) for p in BASE.glob('*.net')}, 'hardware_fabrication_simulation': 'NOT RUN / NOT AUTHORIZED'}

if __name__ == '__main__':
    if '--baseline' in sys.argv:
        c, n = graph(BASE / 'before.net')
        print(json.dumps({'components': len(c), 'nets': len(n), 'highest_C': max(int(r[1:]) for r in c if re.fullmatch(r'C\d+', r)), 'highest_R': max(int(r[1:]) for r in c if re.fullmatch(r'R\d+', r))}, indent=2))
    else:
        print(json.dumps(verify(graph_only='--graph-only' in sys.argv), indent=2))
