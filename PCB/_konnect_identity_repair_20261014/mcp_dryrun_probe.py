"""Exercise actual Konnect stdio dispatch, restricted to the isolated copy.

This is a validation client, not an alternative native-file editor. It cannot
apply a sync, save a board, invoke automatic wiring or target canonical PCB-A.
"""
import argparse
from collections import Counter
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


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def probe(binary, output, expected_binary_sha256):
    # The only targets are fixed here. No target/apply options are accepted.
    board_hash = digest(BOARD)
    binary = Path(binary).resolve(strict=True)
    binary_before = digest(binary)
    if binary_before != expected_binary_sha256.lower():
        raise RuntimeError('Candidate bytes differ from the approved probe identity')
    env = dict(os.environ)
    env['KONNECT_STATE_DIR'] = str(ROOT / 'probe-state')
    proc = subprocess.Popen(
        [str(binary), '--config', str(ROOT / 'isolated-konnect.toml')],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True, encoding='utf-8', env=env, cwd=ROOT,
    )
    lines = queue.Queue()
    errors = []
    records = []

    def read_stdout():
        for line in proc.stdout:
            lines.put(line)
        lines.put(None)

    def read_stderr():
        for line in proc.stderr:
            errors.append(line.rstrip())

    stdout_reader = threading.Thread(target=read_stdout, daemon=True)
    stderr_reader = threading.Thread(target=read_stderr, daemon=True)
    stdout_reader.start()
    stderr_reader.start()

    def rpc(method, params, request_id):
        message = {'jsonrpc': '2.0', 'method': method, 'params': params}
        if request_id is not None:
            message['id'] = request_id
        proc.stdin.write(json.dumps(message) + '\n')
        proc.stdin.flush()
        if request_id is None:
            return
        while True:
            line = lines.get(timeout=60)
            if line is None:
                raise RuntimeError('MCP exited before responding')
            response = json.loads(line)
            if response.get('id') == request_id:
                records.append({'request': message, 'response': response})
                if 'error' in response:
                    raise RuntimeError(f'MCP protocol error: {response["error"]}')
                return response['result']

    failure = None
    try:
        rpc('initialize', {
            'protocolVersion': '2024-11-05', 'capabilities': {},
            'clientInfo': {'name': 'AMR isolated sync validation', 'version': '1'},
        }, 1)
        rpc('notifications/initialized', {}, None)
        rpc('tools/call', {'name': 'list_toolboxes', 'arguments': {}}, 2)
        rpc('tools/call', {'name': 'load_toolset', 'arguments': {'name': 'sch_export'}}, 3)
        rpc('tools/call', {'name': 'update_pcb_from_schematic', 'arguments': {
            'board': str(BOARD), 'schematic': str(SCHEMATIC), 'dry_run': True,
        }}, 4)
    except Exception as exc:
        failure = f'{type(exc).__name__}: {exc}'
    finally:
        proc.stdin.close()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=10)
        stdout_reader.join(timeout=2)
        stderr_reader.join(timeout=2)

    final_hash = digest(BOARD)
    binary_after = digest(binary)
    report = {
        'binary': str(binary), 'binary_sha256': binary_before,
        'binary_sha256_before': binary_before, 'binary_sha256_after': binary_after,
        'binary_byte_preserved': binary_before == binary_after,
        'board': str(BOARD), 'schematic': str(SCHEMATIC),
        'board_sha256_before': board_hash, 'board_sha256_after': final_hash,
        'board_byte_preserved': board_hash == final_hash,
        'records': records, 'stderr': errors, 'failure': failure,
        'process_exit': proc.returncode,
        'scope': 'actual served MCP; isolated board; dry run only',
    }
    Path(output).write_text(json.dumps(report, indent=2), encoding='utf-8')
    if failure or board_hash != final_hash or binary_before != binary_after:
        raise RuntimeError(f'Probe failed or board/candidate bytes changed: {failure}')
    result = records[-1]['response']['result']
    body = json.loads(result['content'][0]['text'])
    print(json.dumps({
        'status': body.get('status'),
        'diagnostic_counts': dict(Counter(item.get('code', 'unknown') for item in body.get('diagnostics', []))),
        'coverage': body.get('coverage'), 'source': body.get('source'),
        'isError': result.get('isError'), 'changes': len(body.get('changes', [])),
        'board_byte_preserved': True, 'evidence': str(output),
    }, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', required=True)
    parser.add_argument('--expected-binary-sha256', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    probe(args.binary, args.output, args.expected_binary_sha256)
