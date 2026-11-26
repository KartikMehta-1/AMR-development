"""Verify generated MCP JSON and native exported .net evidence, not KiCad source."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / '_direct_converter_integration_20261013'))
from verify_integration import graph, scalar


def assert_same(expected, actual, context):
    if isinstance(expected, (float, int)) and not isinstance(expected, bool):
        assert isinstance(actual, (float, int)) and abs(expected - actual) <= 0.000002, (context, expected, actual)
    elif isinstance(expected, dict):
        assert isinstance(actual, dict) and set(expected) == set(actual), (context, 'keys')
        for key in expected:
            assert_same(expected[key], actual[key], f'{context}.{key}')
    elif isinstance(expected, list):
        assert isinstance(actual, list) and len(expected) == len(actual), (context, 'length')
        for index, (left, right) in enumerate(zip(expected, actual)):
            assert_same(left, right, f'{context}[{index}]')
    else:
        assert expected == actual, (context, expected, actual)


def calls(report, name):
    result = []
    for record in report['records']:
        params = record['request'].get('params', {})
        if params.get('name') == name:
            response = record['response']['result']
            assert not response.get('isError'), (name, response)
            result.append((params['arguments'], json.loads(response['content'][0]['text'])))
    return result


def geometry_layer(layer):
    return {key: layer.get(key) for key in ['shape', 'size', 'corner_rounding_ratio',
            'custom_anchor_shape', 'custom_polygons'] if layer.get(key) is not None}


def polygon_graphic(item):
    # This native query exposes shape/points but not fill/stroke; do not invent them.
    if 'kind' in item:
        assert item['kind'] == 'polygon' and item['outlines'] == 1 and item['holes'] == 0
    else:
        assert item['type'] == 'poly' and item['fill'] == 'solid' and item['stroke_width_mm'] == 0
    return {key: item[key] for key in ['layer', 'points']}


def physical_pad_snapshot(result):
    result = json.loads(json.dumps(result))
    result['pads'].sort(key=lambda p: p['uuid'])
    for pad in result['pads']:
        # Native save initializes inactive defaults, not actual drill or copper geometry.
        drill = pad.get('drill')
        if pad['pad_type'] == 'smd' and drill and drill['size'] == {'x': 0., 'y': 0.}:
            pad['drill'] = None
        for layer in pad['copper_layers']:
            if layer['shape'] not in {'chamfered_rect', 'chamferedrect'}:
                layer.pop('chamfer_ratio', None)
            if layer['shape'] != 'roundrect':
                layer.pop('corner_rounding_ratio', None)
    return result


def verify(apply_path, net_path, reopened_path=None, parking_path=None):
    report = json.loads(Path(apply_path).read_text(encoding='utf-8'))
    assert report['failure'] is None and report['process_exit'] == 0
    assert report['before']['canonical'] == report['after']['canonical']
    assert report['before']['binary'] == report['after']['binary']
    plans = calls(report, 'update_pcb_from_schematic')
    plan, applied = plans[0][1], plans[1][1]
    assert plan['status'] == 'ready' and applied['status'] == 'applied'
    assert not plan['diagnostics']
    additions = {c['reference'] for c in plan['changes'] if c['kind'] == 'add'}
    assert additions == {'MOD2', 'MOD3'} | {f'C{i}' for i in range(50, 65)} | {f'R{i}' for i in range(90, 96)}
    inventories = calls(report, 'get_component_list')
    before = {c['reference']: c for c in inventories[0][1]['components']}
    after = {c['reference']: c for c in inventories[1][1]['components']}
    assert len(before) == 188 and len(after) == 211 and set(after) == set(before) | additions
    updates = {c['reference']: c for c in plan['changes'] if c['kind'] == 'update'}
    assert set(updates) == {'C30', 'R43', 'R45', 'RSH3', 'TP14', 'U9'}
    for reference, component in before.items():
        expected = dict(component)
        if reference in updates:
            expected['value'] = updates[reference]['value']
        assert_same(expected, after[reference], reference)

    pads = calls(report, 'get_component_pads')
    before_pads = {a['reference']: p for a, p in pads[:188]}
    after_pads = {a['reference']: p for a, p in pads[188:]}
    assert set(before_pads) == set(before) and set(after_pads) == set(after)
    reassigned = []
    for reference, old in before_pads.items():
        new = after_pads[reference]
        expected = json.loads(json.dumps(old))
        old_by_uuid = {p['uuid']: p for p in expected['pads']}
        assert set(old_by_uuid) == {p['uuid'] for p in new['pads']}, (reference, 'pad UUID')
        for pad in new['pads']:
            old_pad = old_by_uuid[pad['uuid']]
            if old_pad['net'] != pad['net']:
                assert reference in updates and updates[reference]['pad_nets'][pad['number']] == pad['net']
                reassigned.append([reference, pad['number'], old_pad['net'], pad['net']])
                old_pad['net'] = pad['net']
        expected['pads'].sort(key=lambda p: p['uuid'])
        comparable = dict(new, pads=sorted(new['pads'], key=lambda p: p['uuid']))
        assert_same(expected, comparable, f'{reference} retained pads')
    assert len(reassigned) == 7, reassigned

    components, nets = graph(Path(net_path))
    _, approved_nets = graph(ROOT.parent / '_direct_converter_integration_20261013/after.net')
    assert nets == approved_nets and len(components) == 215 and len(nets) == 146
    expected_nets = {pin: name for name, members in nets.items() for pin in members}
    checked = 0
    for reference, pad_result in after_pads.items():
        assert pad_result['source'] == 'ipc'
        assert after[reference]['value'] == scalar(components[reference], 'value')
        for pad in pad_result['pads']:
            if not pad['number']:
                assert pad['net'] == ''
                continue
            key = (reference, pad['number'])
            assert key in expected_nets, ('missing schematic pin', key)
            assert pad['net'] == expected_nets[key], (key, pad['net'], expected_nets[key])
            checked += 1

    sources = {a['footprint_path'].split(':')[0]: p for a, p in calls(report, 'get_footprint_info')}
    for reference, library in [('MOD2', 'Orin_Candidates'), ('MOD3', 'USB_Candidates')]:
        source = sources[library]
        live = {p['number']: p for p in after_pads[reference]['pads']}
        assert len(live) == source['pad_count']
        for pad in source['pads']:
            placed = live[pad['number']]
            assert_same(pad['size'], placed['size'], f'{reference}.{pad["number"]} size')
            assert pad['pad_type'] == placed['pad_type'] and pad['shape'] == placed['shape']
            # Staging plan is front-side, unrotated; no layout optimization was approved.
            assert after[reference]['rotation'] == 0
            assert_same(after[reference]['x'] + pad['x'], placed['x'], f'{reference} x')
            assert_same(after[reference]['y'] + pad['y'], placed['y'], f'{reference} y')
            expected_layer = geometry_layer(pad['copper_layers'][0])
            for layer in placed['copper_layers']:
                assert_same(expected_layer, geometry_layer(layer), f'{reference}.{pad["number"]} copper')
            if reference == 'MOD3':
                assert_same(.05, placed['front_solder_mask_margin_mm'], f'{reference} mask')
            else:
                assert_same(pad['drill']['size'], placed['drill']['size'], f'{reference} drill')
        if reference == 'MOD3':
            assert {n for n, p in live.items() if p['shape'] == 'custom'} == {'1', '9', '10', '18'}

    graphics = {a['reference']: p for a, p in calls(report, 'list_board_footprint_graphics')}
    paste_source = [polygon_graphic(g) for g in sources['USB_Candidates']['graphics'] if g['layer'] == 'F.Paste']
    paste_actual = [polygon_graphic(g) for g in graphics['MOD3']['graphics'] if g['layer'] == 'F.Paste']
    assert len(paste_source) == len(paste_actual) == 12
    assert_same(sorted(paste_source, key=lambda g: json.dumps(g['points'])),
                sorted(paste_actual, key=lambda g: json.dumps(g['points'])), 'paste windows')
    if reopened_path:
        reopened = json.loads(Path(reopened_path).read_text(encoding='utf-8'))
        assert reopened['failure'] is None
        final_inventory = calls(reopened, 'get_component_list')[-1][1]
        expected_inventory = json.loads(json.dumps(after))
        expected_pads = json.loads(json.dumps(after_pads))
        if parking_path:
            parking = json.loads(Path(parking_path).read_text(encoding='utf-8'))['placements']
            assert set(parking) == additions
            for reference, (x, y) in parking.items():
                component = expected_inventory[reference]
                dx, dy = x - component['x'], y - component['y']
                component['x'], component['y'] = x, y
                for pad in expected_pads[reference]['pads']:
                    pad['x'], pad['y'] = pad['x'] + dx, pad['y'] + dy
        assert_same(expected_inventory, {c['reference']: c for c in final_inventory['components']}, 'reopened inventory')
        final_pads = {a['reference']: p for a, p in calls(reopened, 'get_component_pads')}
        assert_same({r: physical_pad_snapshot(p) for r, p in expected_pads.items()},
                    {r: physical_pad_snapshot(p) for r, p in final_pads.items()}, 'saved/reopened physical pads')
        final_graphics = {a['reference']: p for a, p in calls(reopened, 'list_board_footprint_graphics')}
        for reference in graphics:
            # Native save may reorder graphics; preserve stable identities and returned properties.
            graphics[reference]['graphics'].sort(key=lambda g: g['uuid'])
            final_graphics[reference]['graphics'].sort(key=lambda g: g['uuid'])
        assert_same(graphics, final_graphics, 'saved/reopened graphics')
        final_plan = calls(reopened, 'update_pcb_from_schematic')[0][1]
        assert final_plan['status'] in {'ready', 'noop'} and not final_plan['changes'] and not final_plan['diagnostics']
    return {'status': 'PASS', 'footprints': 211, 'retained': 188, 'additions': 23,
            'pads_checked': checked, 'net_reassignments': reassigned, 'custom_power_pads': 4,
            'paste_windows': 12, 'schematic_nets': 146, 'save_reopen_verified': bool(reopened_path),
            'geometry_tolerance_mm': .000002, 'paste_query_limit': 'fill/stroke absent from graphic query; native export required',
            'scope': 'integration evidence, not layout/fabrication readiness'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('apply')
    parser.add_argument('netlist')
    parser.add_argument('--reopened')
    parser.add_argument('--parking')
    args = parser.parse_args()
    print(json.dumps(verify(args.apply, args.netlist, args.reopened, args.parking), indent=2))
