"""Software-only checks of evidence comparison, never native KiCad files."""
import unittest
from verify_copy_evidence import assert_same, physical_pad_snapshot


class ComparisonTests(unittest.TestCase):
    def test_nanometre_normalization_allowed(self):
        assert_same({'x': 5.95}, {'x': 5.949999}, 'position')

    def test_real_geometry_change_refused(self):
        with self.assertRaises(AssertionError):
            assert_same({'polygon': [{'x': .7}]}, {'polygon': [{'x': .6}]}, 'copper')

    def test_net_or_uuid_change_refused(self):
        for field in ['net', 'uuid']:
            with self.assertRaises(AssertionError):
                assert_same({field: 'old'}, {field: 'new'}, field)

    def test_inactive_native_defaults_and_pad_order_normalized(self):
        first = {'pads': [{'uuid': 'b', 'pad_type': 'smd', 'drill': {'size': {'x': 0., 'y': 0.}, 'shape': None},
                          'copper_layers': [{'shape': 'custom', 'chamfer_ratio': None, 'corner_rounding_ratio': None}]},
                         {'uuid': 'a', 'pad_type': 'thru_hole', 'drill': {'size': {'x': 1., 'y': 1.}}, 'copper_layers': []}]}
        second = {'pads': [first['pads'][1], {'uuid': 'b', 'pad_type': 'smd',
                          'drill': {'size': {'x': 0., 'y': 0.}, 'shape': 'circle', 'start_layer': 'F.Cu'},
                          'copper_layers': [{'shape': 'custom', 'chamfer_ratio': .2, 'corner_rounding_ratio': .25}]}]}
        assert_same(physical_pad_snapshot(first), physical_pad_snapshot(second), 'native defaults')

    def test_active_roundrect_and_real_drill_change_not_normalized(self):
        first = {'pads': [{'uuid': 'a', 'pad_type': 'thru_hole', 'drill': {'size': {'x': 1., 'y': 1.}},
                          'copper_layers': [{'shape': 'roundrect', 'corner_rounding_ratio': .2}]}]}
        second = {'pads': [{'uuid': 'a', 'pad_type': 'thru_hole', 'drill': {'size': {'x': 2., 'y': 2.}},
                           'copper_layers': [{'shape': 'roundrect', 'corner_rounding_ratio': .25}]}]}
        with self.assertRaises(AssertionError):
            assert_same(physical_pad_snapshot(first), physical_pad_snapshot(second), 'active geometry')


if __name__ == '__main__':
    unittest.main()
