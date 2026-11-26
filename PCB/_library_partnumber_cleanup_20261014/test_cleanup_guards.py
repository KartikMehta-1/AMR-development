"""Software-only tests of cleanup refusal boundaries; no editor or native writes."""
import unittest
from cleanup_mcp import check_plan, check_inventory, verify_physical, qualify, validate_metadata_plan


class CleanupGuards(unittest.TestCase):
    def test_accepts_exact_ready_library_selection(self):
        check_plan({'status': 'ready', 'diagnostics': [], 'plan_revision': 'reviewed',
                    'changes': [{'reference': 'C1'}]}, 'library', 'reviewed', {'C1'})

    def test_conflicted_and_stale_plans_never_qualify(self):
        for change in [{'status': 'conflict'}, {'diagnostics': ['unsupported']},
                       {'plan_revision': 'other'}]:
            plan = {'status': 'ready', 'diagnostics': [], 'plan_revision': 'reviewed',
                    'changes': [{'reference': 'C1'}]} | change
            with self.assertRaises(RuntimeError):
                check_plan(plan, 'library', 'reviewed', {'C1'})

    def test_unreviewed_library_reference_never_qualifies(self):
        with self.assertRaises(RuntimeError):
            check_plan({'status': 'ready', 'diagnostics': [], 'plan_revision': 'reviewed',
                        'changes': [{'reference': 'U9'}]}, 'library', 'reviewed', {'C1'})

    def test_metadata_sync_rejects_new_or_rebound_footprint(self):
        for change in [{'kind': 'add', 'reference': 'C1'},
                       {'kind': 'update', 'reference': 'C1', 'replace_footprint': True}]:
            with self.assertRaises(RuntimeError):
                check_plan({'status': 'ready', 'diagnostics': [], 'plan_revision': 'reviewed',
                            'changes': [change]}, 'source', 'reviewed', {'C1'})

    def test_inventory_rejects_duplicate_and_incomplete_reference_evidence(self):
        for inventory in [{'count': 2, 'components': [{'reference': 'C1'}, {'reference': 'C1'}]},
                          {'count': 2, 'components': [{'reference': 'C1'}]}]:
            with self.assertRaises(RuntimeError):
                check_inventory(inventory, expected=2)

    def test_source_guard_rejects_changed_value_and_pad_nets_before_mutation(self):
        snapshot = {'inventory': {'components': [{'reference': 'C1', 'value': '100nF',
                     'x': 1, 'y': 2, 'rotation': 0, 'layer': 'F.Cu'}]},
                    'pads': {'C1': {'pads': [{'number': '1', 'net': '5V'}]}}}
        for mutation in [{'value': '1uF'}, {'pad_nets': {'1': 'GND'}}]:
            change = {'kind': 'update', 'reference': 'C1', 'value': '100nF',
                      'pad_nets': {'1': '5V'}} | mutation
            with self.assertRaises(RuntimeError):
                check_plan({'status': 'ready', 'diagnostics': [], 'plan_revision': 'reviewed',
                            'changes': [change]}, 'source', 'reviewed', {'C1'}, snapshot)

    def test_unconnected_native_pads_and_exported_sparse_map_are_equivalent(self):
        snapshot = {'inventory': {'components': [{'reference': 'C1', 'value': '100nF'}]},
                    'pads': {'C1': {'pads': [{'number': '1', 'net': '5V'}, {'number': '2', 'net': ''}]}}}
        check_plan({'status': 'ready', 'diagnostics': [], 'plan_revision': 'reviewed',
                    'changes': [{'kind': 'update', 'reference': 'C1', 'value': '100nF',
                                 'pad_nets': {'1': '5V'}}]}, 'source', 'reviewed', {'C1'}, snapshot)

    def test_lost_paste_window_is_not_hidden_by_equal_pad_geometry(self):
        snapshot = {'inventory': {'components': [{'reference': 'MOD3'}]},
                    'pads': {'MOD3': {'pads': []}},
                    'graphics': {'MOD3': {'graphics': [{'uuid': 'one', 'kind': 'polygon',
                       'layer': 'F.Paste', 'outlines': 1, 'holes': 0,
                       'points': [{'x': 0, 'y': 0}, {'x': 1, 'y': 0}, {'x': 0, 'y': 1}]}]}}}
        changed = snapshot | {'graphics': {'MOD3': {'graphics': []}}}
        with self.assertRaises(AssertionError):
            verify_physical(snapshot, changed)

    def test_c1_only_proof_cannot_authorize_a_whole_board_batch(self):
        proof = {'status': 'PASS', 'save_reopen_verified': True, 'binary_sha256': 'bin',
                 'saved_copy_sha256': 'board', 'metadata_plan_sha256': 'plan',
                 'input_manifest_sha256': 'input', 'copy_output_manifest': {'a': 'out'},
                 'qualified_actions': {'library-apply': ['C1']}}
        with self.assertRaises(RuntimeError):
            qualify(proof, 'library-apply', {'C1', 'U9'}, 'bin', 'board', 'plan', 'input', {'a': 'out'})

    def test_cleanup_fields_cannot_change_component_value(self):
        with self.assertRaises(RuntimeError):
            validate_metadata_plan([{'sheet': '01_pack_entry',
                'edits': [{'reference': 'C1', 'fields': {'Value': '1uF'}}]}])

    def test_absent_action_with_empty_selection_is_not_qualification(self):
        proof = {'status': 'PASS', 'save_reopen_verified': True, 'binary_sha256': 'bin',
                 'saved_copy_sha256': 'board', 'metadata_plan_sha256': 'plan',
                 'input_manifest_sha256': 'input', 'copy_output_manifest': {'a': 'out'},
                 'qualified_actions': {'library-apply': ['C1']}}
        with self.assertRaises(RuntimeError):
            qualify(proof, 'source-apply', set(), 'bin', 'board', 'plan', 'input', {'a': 'out'})


if __name__ == '__main__':
    unittest.main()
