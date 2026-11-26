"""Software-only tests for the evidence collector; no KiCad process or files."""
import unittest
from mcp_custom_pad_copy import collect_snapshot, qualify_canonical


class SnapshotTests(unittest.TestCase):
    def test_records_every_pad_and_both_converter_artworks(self):
        calls = []

        def call(name, args):
            calls.append((name, args))
            if name == 'get_component_list':
                return {'count': 3, 'components': [{'reference': r} for r in ['R90', 'MOD2', 'MOD3']]}
            if name == 'get_board_info':
                return {'source': 'ipc'}
            return {'source': 'ipc', 'reference': args['reference']}

        result = collect_snapshot(call)
        self.assertEqual(result['count'], 3)
        self.assertEqual([a['reference'] for n, a in calls if n == 'get_component_pads'], ['MOD2', 'MOD3', 'R90'])
        self.assertEqual([a['reference'] for n, a in calls if n == 'list_board_footprint_graphics'], ['MOD2', 'MOD3'])
        self.assertFalse(any(n == 'save_project' for n, _ in calls))

    def test_refuses_saved_file_fallback(self):
        def call(name, args):
            if name == 'get_component_list':
                return {'count': 0, 'components': []}
            return {'source': 'file'}

        with self.assertRaisesRegex(RuntimeError, 'Live board authority'):
            collect_snapshot(call)

    def test_refuses_duplicate_references(self):
        def call(name, args):
            if name == 'get_component_list':
                return {'count': 2, 'components': [{'reference': 'MOD2'}, {'reference': 'MOD2'}]}
            return {'source': 'ipc'}

        with self.assertRaisesRegex(RuntimeError, 'inventory'):
            collect_snapshot(call)

    def test_canonical_requires_verified_save_reopen(self):
        with self.assertRaisesRegex(RuntimeError, 'save/reopen'):
            qualify_canonical(lambda: {'status': 'PASS', 'save_reopen_verified': False})

    def test_canonical_refuses_failed_copy(self):
        with self.assertRaisesRegex(RuntimeError, 'copy qualification'):
            qualify_canonical(lambda: {'status': 'FAIL', 'save_reopen_verified': True})


if __name__ == '__main__':
    unittest.main()
