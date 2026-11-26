"""Read-only label repair evidence check; parse exports/MCP JSON, hash native bytes."""
import json
import sys
from pathlib import Path
import verify_integration as v

def payload(response):
    assert not response.get('isError', False), response
    return json.loads(next(item['text'] for item in response['content'] if item['type'] == 'text'))

old_components, old_nets = v.graph(v.BASE / 'before-label-repair.net')
new_components, new_nets = v.graph(v.BASE / 'after.net')
assert old_components == new_components and old_nets == new_nets
post_close_components, post_close_nets = v.graph(v.BASE / 'post-close.net')
assert new_components == post_close_components and new_nets == post_close_nets
repairs = [('orin', 'ORIN_CONV_FUSED_POS', 60.96, 66.04, 93.98),
           ('usb', 'USB_AUX_FUSED_POS', 48.26, 53.34, 66.04)]
readback = {}
for stem, net, old_x, new_x, y in repairs:
    before = json.loads((v.BASE / f'{stem}-label-repair-before-mcp.json').read_text())
    after = json.loads((v.BASE / f'{stem}-label-repair-after-mcp.json').read_text())['readback']
    assert payload(before['wires']) == payload(after['wires']), stem
    assert payload(before['comps']) == payload(after['comps']), stem
    expected = payload(before['labels'])['labels']
    assert len([x for x in expected if x['net'] == net]) == 2
    matches = [x for x in expected if x['net'] == net and x['type'] == 'NetLabel'
               and x['x'] == old_x and x['y'] == y]
    assert len(matches) == 1, stem
    matches[0]['x'] = new_x
    observed = payload(after['labels'])['labels']
    key = lambda x: json.dumps(x, sort_keys=True)
    assert sorted(expected, key=key) == sorted(observed, key=key), stem
    readback[stem] = {'label_anchor_mm': [new_x, y],
                     'wire_UUIDs_preserved': payload(after['wires'])['count'],
                     'all_components_and_flags_unchanged': True,
                     'hierarchical_labels_unchanged': True}

manifest = json.loads((v.BASE / 'label-repair-backup-manifest.json').read_text())
allowed = {'08_orin_converter.kicad_sch', '09_usb_converter.kicad_sch'}
changed = set()
checked = 0
for entry in manifest['entries']:
    relative = Path(entry['relative'])
    backup = Path(manifest['backup']) / relative
    assert v.digest(backup) == entry['sha256'], relative
    if relative.name.endswith('.lck'):
        continue  # Live-editor lock lifecycle is not protected design content.
    current = v.CANONICAL / relative
    assert current.is_file(), relative
    if v.digest(current) != entry['sha256']:
        changed.add(relative.as_posix())
    checked += 1
if '--graph-only' not in sys.argv:
    assert changed == allowed and checked == 55, (changed, checked)
result = {'status': 'PASS_LABEL_GRAPH_ONLY' if '--graph-only' in sys.argv else 'PASS', 'exported_graph_and_component_UUIDs_unchanged': True,
          'electrical_components': len(new_components), 'nets': len(new_nets),
          'native_files_checked': checked, 'exact_changed_native_files': sorted(changed),
          'native_byte_preservation': 'PASS' if changed == allowed else 'FAIL_EXTRA_METADATA_DELTA',
          'extra_changes': sorted(changed - allowed),
          'configuration_classification': 'COMPATIBILITY_HOLD' if changed != allowed else 'Unchanged',
          'label_readback': readback,
          'native_hashes': {p.name: v.digest(p) for p in v.CANONICAL.iterdir()
                            if p.suffix in {'.kicad_sch', '.kicad_pcb', '.kicad_pro'}},
          'after_export_sha256': v.digest(v.BASE / 'after.net')}
print(json.dumps(result, indent=2))
