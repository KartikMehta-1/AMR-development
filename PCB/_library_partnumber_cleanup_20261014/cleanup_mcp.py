"""Task-local pinned MCP caller. Native changes are MCP-only, exact copy first.

Reads generated audit/plan/evidence JSON and hashes native files; never parses
or writes native KiCad source. Fixed paths prevent accidental project switching.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading

ROOT = Path(__file__).resolve().parent
COPY = ROOT / 'copy/PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
MAIN = ROOT.parent / 'AMR_Power_Safety_A/AMR_Power_Safety_A'
CONFIG = ROOT.parent / '_konnect_identity_repair_20261014/isolated-konnect.toml'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_inventory(inventory, expected=211):
    refs = [c['reference'] for c in inventory['components']]
    if inventory['count'] != expected or len(refs) != expected or len(set(refs)) != expected:
        raise RuntimeError('Incomplete or ambiguous native inventory')
    return set(refs)


def check_plan(plan, operation, revision, selected, snapshot=None):
    if plan.get('status') != 'ready' or plan.get('diagnostics'):
        raise RuntimeError('Native plan not ready or has diagnostics')
    if plan.get('plan_revision') != revision:
        raise RuntimeError('Native plan revision changed')
    if not {c['reference'] for c in plan['changes']} <= selected:
        raise RuntimeError('Unreviewed native reference')
    if operation == 'source' and any(c.get('kind') != 'update' or c.get('replace_footprint')
                                   for c in plan['changes']):
        raise RuntimeError('Metadata cleanup cannot add/remove/rebind a footprint')
    if operation == 'source':
        if snapshot is None:
            raise RuntimeError('Source cleanup requires current native preimage')
        inventory = {c['reference']: c for c in snapshot['inventory']['components']}
        for change in plan['changes']:
            ref = change['reference']
            if change['value'] != inventory[ref]['value']:
                raise RuntimeError('Source cleanup cannot change component value')
            nets = {}
            for pad in snapshot['pads'][ref]['pads']:
                if not pad['number']:
                    continue
                if pad['number'] in nets and nets[pad['number']] != pad['net']:
                    raise RuntimeError('Ambiguous existing logical pad net')
                nets[pad['number']] = pad['net']
            if {n: v for n, v in change['pad_nets'].items() if v} != {n: v for n, v in nets.items() if v}:
                raise RuntimeError('Source cleanup cannot change pad nets')
            preserve = change.get('preserve')
            if preserve is not None and (preserve['position'] != {'x': inventory[ref]['x'], 'y': inventory[ref]['y']}
                    or preserve['rotation'] != inventory[ref]['rotation']
                    or preserve['layer'] != inventory[ref]['layer']):
                raise RuntimeError('Source plan placement differs from current native board')


def qualify(proof, action, selected, binary_sha, copy_sha, plan_sha, input_sha, copy_output):
    if (action not in proof.get('qualified_actions', {})
            or proof.get('status') != 'PASS' or not proof.get('save_reopen_verified')
            or proof.get('binary_sha256') != binary_sha or proof.get('saved_copy_sha256') != copy_sha
            or proof.get('metadata_plan_sha256') != plan_sha
            or proof.get('input_manifest_sha256') != input_sha
            or proof.get('copy_output_manifest') != copy_output
            or set(proof.get('qualified_actions', {}).get(action, [])) != selected):
        raise RuntimeError('Canonical batch lacks bound copy qualification/preimage')


def validate_metadata_plan(plan):
    allowed = {'MPN', 'Manufacturer Part Number', 'Manufacturer', 'Datasheet',
               'Selection Status', 'Procurement Specification', 'Variant Constraint'}
    seen = set()
    for sheet in plan:
        if sheet['sheet'] not in {f'{i:02}_{name}' for i, name in enumerate([
                'pack_entry', 'branch_fuses', 'drive_safety', 'arm_safety', 'current_monitoring',
                'regulators_logic', 'connectors', 'orin_converter', 'usb_converter'], 1)}:
            raise RuntimeError('Metadata plan names an unreviewed sheet')
        for edit in sheet['edits']:
            if set(edit) != {'reference', 'fields'} or not set(edit['fields']) <= allowed:
                raise RuntimeError('Unexpected field outside cleanup scope')
            if edit['reference'] in seen or edit['reference'] in {'MOD1', 'K2', 'RPRE1', 'J7', 'J11'} or edit['reference'].startswith('TP'):
                raise RuntimeError('Ambiguous or excluded metadata reference')
            seen.add(edit['reference'])
            if any(not isinstance(v, str) for v in edit['fields'].values()):
                raise RuntimeError('Metadata values must be strings')
            fields = edit['fields']
            if 'MPN' in fields and 'Manufacturer Part Number' in fields and fields['MPN'] != fields['Manufacturer Part Number']:
                raise RuntimeError('Conflicting MPN aliases')


def manifest_hashes(manifest, copy=False):
    base = ROOT / 'copy' if copy else ROOT.parent.parent
    out = {}
    for row in manifest:
        relative = Path(row['relative'])
        if relative.is_absolute() or '..' in relative.parts or relative.parts[0] != 'PCB':
            raise RuntimeError('Manifest path outside bounded project')
        out[row['relative']] = digest(base / relative)
    return out


def verify_schematic_preservation(before, after, edits):
    import copy
    expected = copy.deepcopy(before)
    for edit in edits:
        copies = [c for c in expected['components'] if c['reference'] == edit['reference']]
        if not copies:
            raise RuntimeError('Metadata target absent from preimage')
        for component in copies:
            component['properties'].update(edit['fields'])
    if expected != after:
        raise RuntimeError('Schematic properties/placements changed outside metadata request')


def collect(call, board):
    inventory = call('get_component_list', {'board': str(board)})
    refs = check_inventory(inventory)
    info = call('get_board_info', {'board': str(board)})
    if info.get('source') != 'ipc':
        raise RuntimeError('Live board authority not proven')
    pads, graphics = {}, {}
    for ref in sorted(refs):
        pads[ref] = call('get_component_pads', {'board': str(board), 'reference': ref})
        if pads[ref].get('source') != 'ipc':
            raise RuntimeError('Live pad authority not proven')
        graphics[ref] = call('list_board_footprint_graphics', {'board': str(board), 'reference': ref})
    if sum(p['pad_count'] for p in pads.values()) != 638:
        raise RuntimeError('Physical-pad coverage changed')
    return {'inventory': inventory, 'info': info, 'pads': pads, 'graphics': graphics}


def verify_physical(before, after):
    sys.path.insert(0, str(ROOT.parent / '_konnect_identity_repair_20261014'))
    from verify_copy_evidence import assert_same, physical_pad_snapshot
    left = {c['reference']: c for c in before['inventory']['components']}
    right = {c['reference']: c for c in after['inventory']['components']}
    assert_same(left, right, 'footprint identity/placement/value')
    for ref in left:
        assert_same(physical_pad_snapshot(before['pads'][ref]),
                    physical_pad_snapshot(after['pads'][ref]), ref)
        def physical_graphics(snapshot):
            result = []
            for item in snapshot['graphics'][ref]['graphics']:
                if item['layer'].endswith('.Cu') or item['layer'] in {'F.Mask', 'B.Mask', 'F.Paste', 'B.Paste'}:
                    result.append({k: v for k, v in item.items() if k not in {'uuid', 'editable'}})
            return sorted(result, key=lambda g: (g['layer'], g.get('kind', g.get('type', '')),
                          round(min(p['x'] for p in g['points']), 4),
                          round(min(p['y'] for p in g['points']), 4)))
        assert_same(physical_graphics(before), physical_graphics(after), ref + '.copper/mask/paste graphics')


def run(args):
    binary = Path(args.binary).resolve(strict=True)
    if digest(binary) != args.expected_binary_sha256.lower():
        raise RuntimeError('Candidate binary hash mismatch')
    project = MAIN if args.canonical else COPY
    board, schematic = project / 'AMR_Power_Safety_A.kicad_pcb', project / 'AMR_Power_Safety_A.kicad_sch'
    mutating = args.action in {'metadata', 'save', 'library-apply', 'source-apply'}
    if mutating and args.action != 'metadata' and not args.references:
        raise RuntimeError('Board mutation requires exact explicit reference scope')
    plan_sha = digest(ROOT / 'metadata-plan.json')
    input_path = Path(args.input_manifest) if args.input_manifest else ROOT / 'native-input-manifest.json'
    input_sha = digest(input_path)
    manifest = json.loads(input_path.read_text(encoding='utf-8'))
    if mutating:
        if args.expected_metadata_plan_sha256 != plan_sha or args.expected_input_manifest_sha256 != input_sha:
            raise RuntimeError('Mutation requires literal reviewed metadata/input hashes')
        expected = {r['relative']: r['canonical_sha256' if args.canonical else 'copy_sha256'] for r in manifest}
        if manifest_hashes(manifest, copy=not args.canonical) != expected:
            raise RuntimeError('Native source/library preimage changed')
    metadata_plan = json.loads((ROOT / 'metadata-plan.json').read_text(encoding='utf-8'))
    validate_metadata_plan(metadata_plan)
    selected_metadata = {e['reference'] for s in metadata_plan for e in s['edits']
                         if not args.references or e['reference'] in args.references}
    if args.action == 'metadata' and args.references and selected_metadata != set(args.references):
        raise RuntimeError('Requested metadata reference is not in reviewed plan')
    selected = selected_metadata if args.action == 'metadata' else set(args.references or [])
    if args.canonical and mutating:
        proof_path = ROOT / 'copy-qualification.json'
        if args.expected_qualification_sha256 != digest(proof_path):
            raise RuntimeError('Canonical requires literal reviewed qualification hash')
        proof = json.loads(proof_path.read_text(encoding='utf-8'))
        qualify(proof, args.action, selected, digest(binary), digest(COPY / board.name), plan_sha,
                input_sha, manifest_hashes(manifest, copy=True))
    watched = {'binary': digest(binary), 'board': digest(board), 'canonical': digest(MAIN / board.name)}
    env = dict(os.environ, KONNECT_STATE_DIR=str(ROOT / 'candidate-mcp-state'))
    proc = subprocess.Popen([str(binary), '--config', str(CONFIG)],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            text=True, encoding='utf-8', env=env, cwd=ROOT)
    lines, errors, records = queue.Queue(), [], []

    def out_reader():
        for line in proc.stdout:
            lines.put(line)
        lines.put(None)

    def err_reader():
        for line in proc.stderr:
            errors.append(line.rstrip())

    threading.Thread(target=out_reader, daemon=True).start()
    threading.Thread(target=err_reader, daemon=True).start()

    def rpc(method, params, ident):
        req = {'jsonrpc': '2.0', 'method': method, 'params': params}
        if ident is not None:
            req['id'] = ident
        record = {'request': req, 'response': None}
        if ident is not None:
            records.append(record)  # Preserve attempted request even if the response times out.
        proc.stdin.write(json.dumps(req) + '\n')
        proc.stdin.flush()
        if ident is None:
            return None
        while True:
            line = lines.get(timeout=60)
            if line is None:
                raise RuntimeError('MCP exited without response')
            res = json.loads(line)
            if res.get('id') == ident:
                record['response'] = res
                if 'error' in res:
                    raise RuntimeError(str(res['error']))
                return res['result']

    def call(name, arguments):
        result = rpc('tools/call', {'name': name, 'arguments': arguments}, len(records) + 10)
        body = json.loads(result['content'][0]['text'])
        if result.get('isError') or body.get('errors'):
            raise RuntimeError(f'{name} incomplete/refused: {body}')
        return body

    failure, result, snapshots = None, None, {}
    try:
        rpc('initialize', {'protocolVersion': '2024-11-05', 'capabilities': {},
                          'clientInfo': {'name': 'AMR bounded library cleanup', 'version': '1'}}, 1)
        rpc('notifications/initialized', {}, None)
        call('list_toolboxes', {})
        call('load_toolset', {'name': ['project', 'sch_export', 'sch_components', 'sch_batch',
                                     'pcb_components', 'pcb_board', 'library']})
        if args.action == 'metadata':
            for sheet in metadata_plan:
                edits = [e for e in sheet['edits'] if not args.references or e['reference'] in args.references]
                if not edits:
                    continue
                path = project / (sheet['sheet'] + '.kicad_sch')
                prior = call('list_schematic_components', {'schematic': str(path)})
                call('batch_edit_schematic_components', {'schematic': str(path),
                                                        'create_missing': True, 'edits': edits})
                readback = call('list_schematic_components', {'schematic': str(path)})
                verify_schematic_preservation(prior, readback, edits)
            result = {'status': 'source_metadata_read_back'}
        else:
            opened = call('open_project', {'path': str(board)})
            if not opened.get('requested_open') or opened.get('open_board_count') != 1:
                raise RuntimeError('Exact sole live board not proven')
            snapshots['before'] = collect(call, board)
            refs = check_inventory(snapshots['before']['inventory'])
            if args.action == 'snapshot':
                result = {'status': 'inspected'}
            elif args.action == 'save':
                result = call('save_project', {})
            else:
                operation = 'library' if args.action.startswith('library') else 'source'
                tool = 'update_footprints_from_library' if operation == 'library' else 'update_pcb_from_schematic'
                toolargs = {'board': str(board), 'dry_run': True}
                selected = set(args.references) if args.references else refs
                if operation == 'library':
                    toolargs['references'] = sorted(selected)
                else:
                    toolargs['schematic'] = str(schematic)
                result = call(tool, toolargs)
                if args.action.endswith('apply'):
                    if not args.revision:
                        raise RuntimeError('Apply requires independently reviewed exact revision')
                    check_plan(result, operation, args.revision, selected, snapshots['before'])
                    result = call(tool, toolargs | {'dry_run': False, 'expected_plan_revision': args.revision})
                    if result.get('status') != 'applied':
                        raise RuntimeError('Native tool did not complete apply')
                    snapshots['after'] = collect(call, board)
                    verify_physical(snapshots['before'], snapshots['after'])
                    if args.save:
                        call('save_project', {})
    except Exception as exc:
        failure = f'{type(exc).__name__}: {exc}'
    finally:
        try:
            proc.stdin.close()
        except BrokenPipeError:
            errors.append('MCP stdin closed after early process exit')
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=10)
    after = {'binary': digest(binary), 'board': digest(board), 'canonical': digest(MAIN / board.name)}
    report = {'scope': 'canonical' if args.canonical else 'disposable copy', 'action': args.action,
              'before': watched, 'after': after, 'result': result, 'snapshots': snapshots,
              'records': records, 'stderr': errors, 'failure': failure, 'process_exit': proc.returncode}
    report['metadata_plan_sha256'] = plan_sha
    report['input_manifest_sha256'] = input_sha
    report['native_output_manifest'] = manifest_hashes(manifest, copy=not args.canonical)
    Path(args.output).write_text(json.dumps(report, indent=2), encoding='utf-8')
    if watched['binary'] != after['binary'] or (not args.canonical and watched['canonical'] != after['canonical']):
        raise RuntimeError('Watched candidate/canonical changed')
    if failure:
        raise RuntimeError(failure)
    print(json.dumps({'status': result.get('status'), 'plan_revision': result.get('plan_revision'),
                      'changes': len(result.get('changes', [])), 'evidence': args.output}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', required=True)
    parser.add_argument('--expected-binary-sha256', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--action', required=True, choices=['snapshot', 'metadata', 'save',
                        'library-preview', 'library-apply', 'source-preview', 'source-apply'])
    parser.add_argument('--references', nargs='+')
    parser.add_argument('--revision')
    parser.add_argument('--save', action='store_true')
    parser.add_argument('--canonical', action='store_true')
    parser.add_argument('--input-manifest')
    parser.add_argument('--expected-input-manifest-sha256')
    parser.add_argument('--expected-metadata-plan-sha256')
    parser.add_argument('--expected-qualification-sha256')
    run(parser.parse_args())
