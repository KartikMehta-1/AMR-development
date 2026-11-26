"""Read-only final artifact audit; generates evidence, not native design edits."""
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def body(name):
    report = json.loads((ROOT / name).read_text(encoding='utf-8-sig'))
    result = report['records'][-1]['response']['result']
    return report, json.loads(result['content'][0]['text'])


manifest = json.loads((ROOT / 'live-copy-manifest.json').read_text(encoding='utf-8-sig'))
changed_sources = [item['source'] for item in manifest['files'] if sha(item['source']) != item['sha256']]
assert not changed_sources, changed_sources
installed, old = body('installed-live-copy-dryrun.json')
initial, first = body('candidate-live-copy-dryrun.json')
pinned, last = body('pinned-candidate-after-adapter-removal-dryrun.json')
assert len(old['diagnostics']) == 190
assert {d['code'] for d in old['diagnostics']} == {'reference_identity_conflict'}
assert {d['reference'] for d in first['diagnostics']} == {'MOD2', 'MOD3'}
assert len(first['diagnostics']) == 2 and first['changes'] == []
assert len(last['diagnostics']) == 1 and last['changes'] == []
assert last['diagnostics'][0]['code'] == 'unsupported_library_footprint'
assert last['diagnostics'][0]['reference'] == 'MOD3'
assert 'custom-shape pads' in last['diagnostics'][0]['message']
assert pinned['binary_byte_preserved'] and pinned['board_byte_preserved']
assert pinned['binary_sha256'] == 'ba88c2139824e7d38a0271e5348957b8ade1dedc0e8b90074f7f3a3cc6b594e2'
assert sha(pinned['binary']) == pinned['binary_sha256']
assert all(r['scope'].endswith('dry run only') for r in (installed, initial, pinned))
source = ROOT / 'konnect-src/crates/konnect-core/src/tools/pcb_sync.rs'
assert sha(source) == '19969d379cc6a972d01d70518efd357a3df7d897feb18d8b7217666666c0282a'
transcript = (ROOT / 'konnect-src/target/workspace-tests.log').read_text(encoding='utf-8', errors='replace')
rows = re.findall(r'test result: (\w+)\. (\d+) passed; (\d+) failed; (\d+) ignored', transcript)
counts = [sum(int(r[i]) for r in rows) for i in (1, 2, 3)]
assert len(rows) == 39 and all(r[0] == 'ok' for r in rows) and counts == [2293, 0, 45]
canonical = ROOT.parent / 'AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb'
assert sha(canonical) == '910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4'
installed_exe = Path('C:/Users/Kartik/.codex/tools/konnect/konnect.exe')
assert sha(installed_exe) == '09969ec5f05600039e206acedb0b6b785528f1bced2dbe2c7f426483013e4f2c'
report = {
    'status': 'PASS_IDENTITY_REPAIR_WITH_TRANSFER_HOLD',
    'canonical_and_source_libraries_unchanged': True,
    'source_files_verified': len(manifest['files']),
    'installed_connector_unchanged': True,
    'source_sha256': sha(source),
    'candidate_sha256': pinned['binary_sha256'],
    'candidate_path': pinned['binary'],
    'full_workspace': {'summaries': 39, 'passed': counts[0], 'failed': counts[1], 'ignored': counts[2]},
    'focused_coordinator_rerun': {'passed': 21, 'failed': 0, 'ignored': 0},
    'strict_clippy': 'FAIL: pre-existing Windows dead-code constant at router/meta_tools.rs:862; no suppression',
    'independent_source_review': 'No confirmed production findings; eligibility for pinned copy previews only',
    'old_preview_identity_conflicts': 190,
    'repaired_preview_remaining_identity_conflicts': ['MOD2', 'MOD3'],
    'repaired_preview_false_conflicts_removed': 188,
    'copy_only_removals': ['MOD2 obsolete adapter', 'MOD3 obsolete adapter'],
    'copy_only_retained_list_entries_preserved': 188,
    'copy_backup': 'before-adapter-removal.kicad_pcb',
    'final_pinned_preview': last['diagnostics'],
    'sync_applied_on_any_board': False,
    'canonical_board_footprints': 190,
    'copy_board_footprints_after_test_removals': 188,
    'integration_target_footprints_not_applied': 211,
    'release': 'NOT INSTALLED / NOT CANONICAL INTEGRATION / NOT FABRICATION OR HARDWARE READY',
    'superseded_probe': 'candidate-after-adapter-removal-dryrun.json used mutable shared debug output; pinned result is authoritative',
    'limitations': [
        'No live successful sync/apply/save/reopen through candidate; positive mutation tests use mock IPC',
        '45 ignored tests and non-Windows platforms not claimed validated',
        'Existing project-configuration compatibility hold remains separate',
        'USB custom-pad creation is a separate capability limitation, not bypassed or simplified',
    ],
}
(ROOT / 'final-audit.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps({k: report[k] for k in ('status', 'source_files_verified', 'full_workspace', 'repaired_preview_false_conflicts_removed', 'release')}, indent=2))
