"""Read-only saved-board preservation gate; never writes KiCad source files.

The MCP's item readers do not expose every native unit/group/model/keepout
field. A complete parsed snapshot is required to catch metadata loss as well
as pose or board-outline changes. JSON reports are ordinary evidence files.
"""
import argparse
import hashlib
import json
import re
from pathlib import Path


def parse(path):
    tokens = re.findall(r'\(|\)|"(?:\\.|[^"\\])*"|[^()\s]+', path.read_text(encoding='utf-8'))
    stack = []
    tree = None
    for token in tokens:
        if token == '(':
            node = []
            if stack:
                stack[-1].append(node)
            stack.append(node)
        elif token == ')':
            node = stack.pop()
            if not stack:
                tree = node
        else:
            stack[-1].append(json.loads(token) if token.startswith('"') else token)
    assert not stack and tree[0] == 'kicad_pcb'
    return tree


def nodes(tree, key):
    return [n for n in tree[1:] if isinstance(n, list) and n and n[0] == key]


def node(tree, key):
    found = nodes(tree, key)
    return found[0] if found else []


def ref(fp):
    for p in nodes(fp, 'property'):
        if p[1] == 'Reference':
            return p[2]
    for p in nodes(fp, 'fp_text'):
        if p[1] == 'reference':
            return p[2]
    raise ValueError('Footprint without reference')


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


def snapshot(path):
    tree = parse(path)
    fps = {}
    for fp in nodes(tree, 'footprint'):
        r = ref(fp)
        assert r not in fps, f'Duplicate reference {r}'
        fps[r] = {
            'uuid': node(fp, 'uuid'), 'at': node(fp, 'at'), 'layer': node(fp, 'layer'),
            'full_digest': digest(fp), 'full_tree': fp,
            'models': nodes(fp, 'model'), 'units': nodes(fp, 'units'),
            'path': node(fp, 'path'), 'attributes': node(fp, 'attr'),
            'pad_numbers': [node(p, 'net') + [p[1]] for p in nodes(fp, 'pad')],
        }
    return {'source': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
            'footprint_count': len(fps), 'footprints': fps,
            'nonfootprint_tree': [x for x in tree[1:] if not isinstance(x, list) or x[0] != 'footprint'],
            'saved_project_sha256': hashlib.sha256(path.with_suffix('.kicad_pro').read_bytes()).hexdigest()
                if path.with_suffix('.kicad_pro').exists() else None}


def compare(before, after, changed_refs, retired_refs, new_refs):
    old, new = before['footprints'], after['footprints']
    findings = []
    missing = set(old) - set(new)
    added = set(new) - set(old)
    if missing - retired_refs:
        findings.append('Unapproved removed footprint references')
    if added - new_refs:
        findings.append('Unapproved added footprint references')
    stable = set(old) & set(new) - changed_refs
    altered = sorted(r for r in stable if old[r]['full_digest'] != new[r]['full_digest'])
    if altered:
        findings.append('Unexpected content changes in retained footprints; inspect actual deltas')
    pose_changes = sorted(r for r in set(old) & set(new)
                          if {k: old[r][k] for k in ('at', 'layer')} !=
                             {k: new[r][k] for k in ('at', 'layer')})
    if pose_changes:
        findings.append('Retained footprint poses changed; no placement authorized in this batch')
    oldroot = before['nonfootprint_tree']
    newroot = after['nonfootprint_tree']
    # Net codes and net dictionary may intentionally change on schematic sync.
    # Headers may change on native save. Keep all other board content exact.
    excluded = {'net', 'generator', 'generator_version', 'version'}
    def held(root):
        return [n for n in root if not isinstance(n, list) or n[0] not in excluded]
    root_equal = held(oldroot) == held(newroot)
    if not root_equal:
        findings.append('Board-only/root content changed; explicit classification required')
    return {'status': 'PASS_PRESERVATION' if not findings else 'FINDINGS',
            'before_sha256': before['sha256'], 'after_sha256': after['sha256'],
            'old_count': len(old), 'new_count': len(new),
            'removed_refs': sorted(missing), 'added_refs': sorted(added),
            'allowed_modified_refs': sorted(changed_refs),
            'unexpected_retained_changes': altered, 'retained_pose_changes': pose_changes,
            'board_only_root_content_identical_excluding_net_table_headers': root_equal,
            'findings': findings,
            'limits': 'Changed footprints need separate physical pad/net/model/UUID review. Project settings and netclass deltas require separate check.'}


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('board', type=Path)
    p.add_argument('--snapshot', type=Path)
    p.add_argument('--before', type=Path)
    p.add_argument('--changed', default='')
    p.add_argument('--retired', default='')
    p.add_argument('--new', default='')
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    current = snapshot(a.board)
    if a.snapshot:
        a.snapshot.write_text(json.dumps(current, indent=2), encoding='utf-8')
        print(json.dumps({k: current[k] for k in ('source', 'sha256', 'footprint_count', 'saved_project_sha256')}, indent=2))
    if a.before:
        old = json.loads(a.before.read_text(encoding='utf-8'))
        csvset = lambda s: set(filter(None, s.split(',')))
        result = compare(old, current, csvset(a.changed), csvset(a.retired), csvset(a.new))
        text = json.dumps(result, indent=2)
        if a.output:
            a.output.write_text(text + '\n', encoding='utf-8')
        print(text)
        raise SystemExit(bool(result['findings']))
