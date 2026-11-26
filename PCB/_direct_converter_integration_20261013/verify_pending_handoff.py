"""Check authored handoff inventory against exported .net, never native source."""
import json
import re
import verify_integration as v

def expand_refs(cell):
    refs = []
    for part in cell.split(','):
        match = re.fullmatch(r'([A-Z]+)(\d+)-\1(\d+)', part)
        if match:
            refs.extend(f'{match[1]}{n}' for n in range(int(match[2]), int(match[3]) + 1))
        else:
            assert re.fullmatch(r'[A-Z]+\d+', part), part
            refs.append(part)
    return refs

components, _ = v.graph(v.BASE / 'after.net')
handoff_text = (v.BASE / 'pending-physical-handoff.md').read_text(encoding='utf-8')
assert v.digest(v.BASE / 'after.net') in handoff_text, 'Stale handoff export hash'
expected = set(v.REFMAP['orin'].values()) | set(v.REFMAP['usb'].values())
seen = set()
for line in handoff_text.splitlines():
    if not line.startswith('| '):
        continue
    cells = [cell.strip() for cell in line.strip('|').split('|')]
    if cells[0] in {'PCB-A refs', '---'}:
        continue
    assert len(cells) == 5, cells
    refs = expand_refs(cells[0])
    for ref in refs:
        assert ref not in seen, ref
        seen.add(ref)
        component = components[ref]
        assert v.fields_by_name(component)['MPN'] == cells[2], (ref, 'MPN')
        assert v.scalar(component, 'value') == cells[3], (ref, 'value')
        assert v.scalar(component, 'footprint') == cells[4], (ref, 'footprint')
assert seen == expected and len(seen) == 23, (seen, expected)
assert len(seen - {'MOD2', 'MOD3'}) == 21
print(json.dumps({'status': 'PASS', 'handoff_parts': 23, 'module_replacements': 2,
                  'support_additions': 21, 'target_footprints': 190 - 2 + len(seen),
                  'actual_board_delta': 'NOT APPLIED',
                  'export_sha256': v.digest(v.BASE / 'after.net'),
                  'handoff_sha256': v.digest(v.BASE / 'pending-physical-handoff.md')}, indent=2))
