"""Export structured inventory; emit native apply_patch text, never write KiCad files."""
import copy
import json
import runpy
import sys
from collections import Counter
from pathlib import Path
import xml.etree.ElementTree as ET

OUT = Path(__file__).resolve().parent
REPO = OUT.parents[1]
H = runpy.run_path(str(REPO / 'PCB/_readability_cleanup_20261008/layout_tools.py'))
C, CS, P = H['child'], H['children'], H['prop']


def inventory():
    source_name = sys.argv[2] if len(sys.argv) > 2 else 'before.xml'
    assert source_name in ['before.xml', 'final.xml']
    inventory_date = '2026-10-09' if source_name == 'final.xml' else '2026-10-08'
    root = ET.parse(OUT / source_name)
    items = []
    for a in root.findall('./components/comp'):
        ref = a.get('ref')
        fields = {f.get('name'): f.text or '' for f in a.findall('./fields/field')}
        pins = {}
        for net in root.findall('./nets/net'):
            for node in net.findall('node'):
                if node.get('ref') == ref:
                    pins[node.get('pin')] = net.get('name')
        items.append(dict(reference=ref, sheet=a.find('sheetpath').get('names'),
                          value=a.findtext('value', ''), footprint=a.findtext('footprint', ''),
                          lib_id=a.find('libsource').get('lib') + ':' + a.find('libsource').get('part'),
                          datasheet=a.findtext('datasheet', ''), fields=fields, pins=pins,
                          properties={p.get('name'): p.get('value', '') for p in a.findall('property')}))
    counts = Counter(i['sheet'] for i in items)
    missing = sum(not i['footprint'] for i in items)
    lines = ['# PCB-A current-source component inventory', '',
             f'Generated from the fresh full-root native netlist on {inventory_date}: {source_name}.',
             'This is a schematic-symbol inventory, **not an approved purchasing BOM**.',
             'Separate coil/contact representations must be consolidated after selecting the physical relay.', '',
             f'- Exported components: {len(items)}', f'- Without assigned footprints: {missing}',
             '- Exact pin-to-net data and symbol fields: `component-inventory.json`.', '',
             '| Sheet | Exported components |', '| --- | ---: |']
    lines += [f'| {s} | {n} |' for s, n in sorted(counts.items())]
    lines += ['', '| Reference | Sheet | Current value | Current footprint |', '| --- | --- | --- | --- |']
    def esc(s):
        return s.replace('|', '\\|').replace('\n', ' / ')
    for i in items:
        lines.append('| ' + ' | '.join(esc(str(i[k])) if i[k] else '(unassigned)' for k in ['reference', 'sheet', 'value', 'footprint']) + ' |')
    data = dict(source_netlist='before.xml', date='2026-10-08', components=items,
                summary=dict(count=len(items), missing_footprints=missing, by_sheet=dict(counts)))
    board_items = [i for i in items if 'exclude_from_board' not in i['properties']]
    data['source_netlist'], data['date'] = source_name, inventory_date
    data['summary']['board_included_count'] = len(board_items)
    data['summary']['board_included_missing_footprints'] = sum(not i['footprint'] for i in board_items)
    lines.insert(9, f"- Board-included symbols: {len(board_items)}; unassigned footprints: {data['summary']['board_included_missing_footprints']}. Includes DNP/test-point reservations, not a purchasing quantity.")
    for name, content in [('component-inventory.json', json.dumps(data, indent=2)),
                          ('component-inventory.md', '\n'.join(lines))]:
        (OUT / name).write_text(content + '\n', encoding='utf-8')
    print(json.dumps(data['summary']))


def root_redraw(return_content=False):
    raw, entries = H['load']('AMR_Power_Safety_A.kicad_sch')
    placement = {'Pack Entry': (63.5, 30.48), 'Branch Fuses': (349.25, 30.48),
                 'Drive Safety': (63.5, 109.22), 'Arm Safety': (349.25, 109.22),
                 'Regulators Logic': (63.5, 187.96), 'Current Monitoring': (349.25, 187.96),
                 'Connectors': (63.5, 294.64)}
    by_basename = {}
    for net in ET.parse(OUT / 'before.xml').findall('./nets/net'):
        name = net.get('name')
        by_basename.setdefault(name.rsplit('/', 1)[-1], []).append(name.lstrip('/'))
    additions = []
    for _, a in entries:
        if a[0] == 'paper':
            a[1] = H['Quoted']('A2')
        elif a[0] in ['wire', 'junction', 'label']:
            a[:] = []
        elif a[0] == 'text':
            H['set_at'](a, 350, 313)
            H['font'](a, 1.5)
        elif a[0] == 'sheet':
            name = str(P(a, 'Sheetname')[2])
            x, y = placement[name]
            ordered = sorted(CS(a, 'pin'), key=lambda z: float(C(z, 'at')[2]))
            sides = [[], []]
            for pin in ordered:
                sides[1 if pin[2] in ['output', 'bidirectional'] else 0].append(pin)
            height = max(30.48, (max(map(len, sides)) + 2) * 5.08)
            C(a, 'at')[1:3] = list(map(H['fmt'], [x, y]))
            C(a, 'size')[1:3] = list(map(H['fmt'], [127, height]))
            for side, pins in enumerate(sides):
                for i, pin in enumerate(pins):
                    px, py = x + (127 if side else 0), y + (i + 1) * 5.08
                    H['set_at'](pin, px, py, 0 if side else 180)
                    H['font'](pin, 1.27)
                    H['justify'](pin, 'right' if side else 'left')
                    ex = px + (7.62 if side else -7.62)
                    additions.append(H['wire']((px, py), (ex, py)))
                    candidates = by_basename[str(pin[1])]
                    assert len(candidates) == 1, ('Ambiguous canonical port net', pin[1], candidates)
                    label = H['label'](candidates[0], (ex, py), 0, 1.27)
                    H['justify'](label, 'left' if side else 'right', 'bottom')
                    additions.append(label)
            H['set_at'](P(a, 'Sheetname'), x, y - 3.81, 0)
            H['font'](P(a, 'Sheetname'), 1.5)
            H['justify'](P(a, 'Sheetname'), 'left', 'bottom')
            H['set_at'](P(a, 'Sheetfile'), x, y + height + 3.81, 0)
            H['font'](P(a, 'Sheetfile'), 1.27)
            H['justify'](P(a, 'Sheetfile'), 'left', 'top')
    entries = [(old, a if a else None) for old, a in entries]
    additions.append(H['text']('PCB-A HIERARCHY - matching local labels connect sheet ports; detailed circuits remain in child sheets.', 25.4, 12.7, 1.5))
    additions.append(H['text']('Qualified labels preserve existing net names; their prefixes do not assign physical-board ownership.', 25.4, 17.78, 1.27))
    if return_content:
        updated = raw
        for old, a in entries:
            if a is None:
                updated = updated.replace(old, '', 1)
            elif H['parse'](old) != a:
                updated = updated.replace(old, H['dump'](a), 1)
        i = updated.rfind(')')
        return updated[:i] + '\n\t' + '\n\t'.join(map(H['dump'], additions)) + '\n' + updated[i:]
    print('*** Begin Patch\n' + H['emit']('AMR_Power_Safety_A.kicad_sch', raw, entries, additions) + '*** End Patch')


def candidate():
    path = OUT / 'candidate-v3/AMR_Power_Safety_A.kicad_sch'
    assert not path.exists(), 'Do not overwrite a completed candidate'
    content = root_redraw(return_content=True)
    print('*** Begin Patch\n*** Add File: ' + path.as_posix())
    print('\n'.join('+' + line for line in content.splitlines()))
    print('*** End Patch')


def root_chunk():
    import difflib
    import hashlib
    before = (H['PROJECT'] / 'AMR_Power_Safety_A.kicad_sch').read_text(encoding='utf-8')
    assert before == (OUT / 'baseline/AMR_Power_Safety_A.kicad_sch').read_text(encoding='utf-8'), 'Live source no longer matches backup'
    after = (OUT / 'candidate-v3/AMR_Power_Safety_A.kicad_sch').read_text(encoding='utf-8')
    verification = json.loads((OUT / 'candidate-v3-verification.json').read_text())
    assert verification['electrical_identity'] == 'PASS' and verification['erc']['after'] == 0
    assert hashlib.sha256(after.encode()).hexdigest() == verification['native_source_hashes']['AMR_Power_Safety_A.kicad_sch'], 'Candidate changed after verification'
    diff = list(difflib.unified_diff(before.splitlines(), after.splitlines(), n=2, lineterm=''))[2:]
    diff = ['@@' if line.startswith('@@') else line for line in diff]
    patch = '*** Begin Patch\n*** Update File: ' + (H['PROJECT'] / 'AMR_Power_Safety_A.kicad_sch').as_posix() + '\n' + '\n'.join(diff) + '\n*** End Patch'
    index, size = int(sys.argv[2]), 12000
    print(json.dumps(dict(index=index, parts=(len(patch) + size - 1) // size,
                          digest=hashlib.sha256(patch.encode()).hexdigest(), content=patch[index*size:(index+1)*size])))


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    {'inventory': inventory, 'root': root_redraw, 'candidate': candidate, 'root-chunk': root_chunk}[sys.argv[1]]()
