"""Pinned Konnect MCP client: exact disposable copy, or qualified canonical PCB-A.

No arbitrary board paths, file edits or automatic wiring.
Apply requires the literal revision from a separately reviewed dry run.
Canonical use requires the fixed saved/reopened copy qualification evidence.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import queue
import subprocess
import threading

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT / 'live-copy/PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
BOARD = PROJECT / 'AMR_Power_Safety_A.kicad_pcb'
SCHEMATIC = PROJECT / 'AMR_Power_Safety_A.kicad_sch'
CANONICAL = ROOT.parent / 'AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb'
ADDITIONS = {'MOD2', 'MOD3', 'R90', 'R91', 'R92', 'R93', 'R94', 'R95'} | {f'C{i}' for i in range(50, 65)}


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def qualify_canonical(verifier):
    evidence = verifier()
    if evidence.get('status') != 'PASS':
        raise RuntimeError('Canonical copy qualification failed')
    if not evidence.get('save_reopen_verified'):
        raise RuntimeError('Canonical requires copy save/reopen proof')


def collect_snapshot(call, board=BOARD):
    """Read-only, live-authoritative evidence for every placed component."""
    inventory = call('get_component_list', {'board': str(board)})
    info = call('get_board_info', {'board': str(board)})
    if info.get('source') != 'ipc':
        raise RuntimeError('Live board authority not proven')
    references = [c['reference'] for c in inventory['components']]
    if len(references) != inventory['count'] or len(set(references)) != len(references):
        raise RuntimeError('Ambiguous component inventory')
    for reference in sorted(references):
        pads = call('get_component_pads', {'board': str(board), 'reference': reference})
        if pads.get('source') != 'ipc':
            raise RuntimeError('Live board authority not proven for pads')
    for reference in ['MOD2', 'MOD3']:
        if reference in references:
            call('list_board_footprint_graphics', {'board': str(board), 'reference': reference})
    return {'status': 'inspected', 'count': len(references)}


def run(args):
    project, board, schematic = PROJECT, BOARD, SCHEMATIC
    if args.qualified_canonical:
        from verify_copy_evidence import verify
        qualify_canonical(lambda: verify(ROOT / 'custom-pad-copy-staging-apply.json',
                          ROOT / 'custom-pad-copy-current.net', ROOT / 'custom-pad-copy-staging-reopened.json',
                          ROOT / 'converter-parking.json'))
        reopened = json.loads((ROOT / 'custom-pad-copy-staging-reopened.json').read_text(encoding='utf-8'))
        if digest(BOARD) != reopened['after']['board']:
            raise RuntimeError('Qualified copy saved bytes changed')
        manifest = json.loads((ROOT / 'live-copy-manifest.json').read_text(encoding='utf-8'))
        for entry in manifest['files']:
            if Path(entry['source']).suffix in {'.kicad_pcb', '.kicad_pro', '.kicad_prl'}:
                continue
            if digest(entry['source']) != entry['sha256']:
                raise RuntimeError('Qualified native source or library changed')
        project, board = CANONICAL.parent, CANONICAL
        schematic = project / 'AMR_Power_Safety_A.kicad_sch'
    binary = Path(args.binary).resolve(strict=True)
    if digest(binary) != args.expected_binary_sha256.lower():
        raise RuntimeError('Unexpected candidate binary')
    before = {'binary': digest(binary), 'board': digest(board), 'canonical': digest(CANONICAL)}
    env = dict(os.environ, KONNECT_STATE_DIR=str(ROOT / 'custom-pad-probe-state'))
    proc = subprocess.Popen([str(binary), '--config', str(ROOT / 'isolated-konnect.toml')],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            text=True, encoding='utf-8', env=env, cwd=ROOT)
    lines = queue.Queue()
    errors, records = [], []

    def read_out():
        for line in proc.stdout:
            lines.put(line)
        lines.put(None)

    def read_err():
        for line in proc.stderr:
            errors.append(line.rstrip())

    threading.Thread(target=read_out, daemon=True).start()
    threading.Thread(target=read_err, daemon=True).start()

    def rpc(method, params, request_id):
        request = {'jsonrpc': '2.0', 'method': method, 'params': params}
        if request_id is not None:
            request['id'] = request_id
        proc.stdin.write(json.dumps(request) + '\n')
        proc.stdin.flush()
        if request_id is None:
            return None
        while True:
            line = lines.get(timeout=60)
            if line is None:
                raise RuntimeError('MCP exited without response')
            response = json.loads(line)
            if response.get('id') == request_id:
                records.append({'request': request, 'response': response})
                if 'error' in response:
                    raise RuntimeError(str(response['error']))
                return response['result']

    def call(name, arguments):
        result = rpc('tools/call', {'name': name, 'arguments': arguments}, len(records) + 10)
        body = json.loads(result['content'][0]['text'])
        if result.get('isError'):
            raise RuntimeError(f'{name} refused: {body}')
        return body

    failure = None
    result = None
    try:
        rpc('initialize', {'protocolVersion': '2024-11-05', 'capabilities': {},
                          'clientInfo': {'name': 'AMR custom-pad copy qualification', 'version': '1'}}, 1)
        rpc('notifications/initialized', {}, None)
        call('list_toolboxes', {})
        call('load_toolset', {'name': ['project', 'sch_export', 'pcb_components', 'pcb_board', 'library']})
        opened = call('open_project', {'path': str(board)})
        if not opened.get('requested_open') or opened.get('open_board_count') != 1:
            raise RuntimeError('Exact sole disposable board not proven open')
        inventory = call('get_component_list', {'board': str(board)})
        if args.apply_revision and inventory.get('count') != 188:
            raise RuntimeError('Apply requires the unchanged 188-footprint copy')
        info = call('get_board_info', {'board': str(board)})
        if info.get('source') != 'ipc':
            raise RuntimeError('Live board authority not proven')
        plan = call('update_pcb_from_schematic', {'board': str(board), 'schematic': str(schematic), 'dry_run': True})
        result = plan
        if args.inspect_only:
            result = collect_snapshot(call, board)
        elif args.apply_revision:
            additions = {c['reference'] for c in plan.get('changes', []) if c.get('kind') == 'add'}
            # Tool versions may serialize the tag as "type" instead of "kind".
            if not additions:
                additions = {c['reference'] for c in plan.get('changes', []) if c.get('type') == 'add'}
            if plan.get('status') != 'ready' or plan.get('diagnostics') or additions != ADDITIONS:
                raise RuntimeError('Copy plan is not the exact reviewed 23-part addition')
            if plan.get('plan_revision') != args.apply_revision:
                raise RuntimeError('Copy plan revision changed; no apply attempted')
            for component in inventory['components']:
                call('get_component_pads', {'board': str(board), 'reference': component['reference']})
            for footprint in ['Orin_Candidates:TDK_i1C_6Pin_TOP_rev6_DRAFT', 'USB_Candidates:TI_RDF0022A_MakerLand_DRAFT']:
                call('get_footprint_info', {'footprint_path': footprint, 'project': str(project / 'AMR_Power_Safety_A.kicad_pro'),
                     'include_pads': True, 'include_graphics': True})
            result = call('update_pcb_from_schematic', {'board': str(board), 'schematic': str(schematic),
                          'dry_run': False, 'expected_plan_revision': args.apply_revision})
            if result.get('status') != 'applied':
                raise RuntimeError('Transfer not confirmed applied')
            after_inventory = call('get_component_list', {'board': str(board)})
            if after_inventory.get('count') != 211:
                raise RuntimeError('Live transfer inventory is not 211; not saved')
            by_reference = {c['reference']: c for c in after_inventory['components']}
            reviewed_values = {c['reference']: c['value'] for c in plan['changes'] if c['kind'] == 'update'}
            for component in inventory['components']:
                expected = dict(component)
                if component['reference'] in reviewed_values:
                    expected['value'] = reviewed_values[component['reference']]
                if by_reference.get(component['reference']) != expected:
                    raise RuntimeError('Retained component pose/library/value changed; not saved')
            for reference in sorted(by_reference):
                call('get_component_pads', {'board': str(board), 'reference': reference})
            for reference in ['MOD2', 'MOD3']:
                call('list_board_footprint_graphics', {'board': str(board), 'reference': reference})
            if not args.defer_save:
                call('save_project', {})
            call('get_component_list', {'board': str(board)})
            call('get_board_info', {'board': str(board)})
    except Exception as exc:
        failure = f'{type(exc).__name__}: {exc}'
    finally:
        proc.stdin.close()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=10)
    after = {'binary': digest(binary), 'board': digest(board), 'canonical': digest(CANONICAL)}
    report = {'scope': 'qualified canonical' if args.qualified_canonical else 'exact disposable copy',
              'native_transport': 'actual Konnect MCP', 'before': before, 'after': after,
              'records': records, 'stderr': errors, 'failure': failure, 'process_exit': proc.returncode}
    Path(args.output).write_text(json.dumps(report, indent=2), encoding='utf-8')
    if before['binary'] != after['binary'] or (not args.qualified_canonical and before['canonical'] != after['canonical']):
        raise RuntimeError('Candidate or canonical bytes changed')
    if not args.apply_revision and before['board'] != after['board']:
        raise RuntimeError('Dry run changed saved board')
    if failure:
        raise RuntimeError(failure)
    print(json.dumps({'status': result.get('status'), 'plan_revision': result.get('plan_revision'),
                      'count': result.get('count'),
                      'changes': len(result.get('changes', [])), 'coverage': result.get('coverage'),
                      'evidence': args.output}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', required=True)
    parser.add_argument('--expected-binary-sha256', required=True)
    parser.add_argument('--output', required=True)
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--apply-revision')
    action.add_argument('--inspect-only', action='store_true')
    parser.add_argument('--defer-save', action='store_true', help='Leave an applied copy unsaved for independent readback checks')
    parser.add_argument('--qualified-canonical', action='store_true', help='Require the fixed saved/reopened copy proof before binding canonical PCB-A')
    run(parser.parse_args())
