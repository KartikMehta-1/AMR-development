"""Isolated MCP junction regression tests; no native files are opened/written."""
import sys, unittest
sys.path.insert(0, 'C:/Users/Kartik/.codex/tools/kicad-mcp/python')
import sexpdata
from commands.wire_manager import WireManager

class JunctionTests(unittest.TestCase):
    def fixture(self, root=False, arms=3):
        ends=[(-5,0),(5,0),(0,5),(0,-5)][:arms]
        wires=' '.join(f'(wire (pts (xy 0 0) (xy {x} {y})) (stroke (width 0) (type default)) (uuid "wire{i}"))' for i,(x,y) in enumerate(ends))
        return sexpdata.loads('(kicad_sch '+wires+(' (sheet_instances (path "/" (page "1")))' if root else '')+')')
    def test_child_t_junction_and_idempotency(self):
        data=self.fixture()
        self.assertEqual(WireManager.sync_junctions(data),(1,0))
        self.assertEqual(WireManager.sync_junctions(data),(0,0))
        dots=[a for a in data if isinstance(a,list) and str(a[0])=='junction']
        self.assertEqual(len(dots),1)
        self.assertEqual(next(a for a in dots[0] if isinstance(a,list) and str(a[0])=='at')[1:],[0.0,0.0])
    def test_root_t_junction_still_before_instances(self):
        data=self.fixture(root=True)
        self.assertEqual(WireManager.sync_junctions(data),(1,0))
        self.assertEqual(str(data[-1][0]),'sheet_instances')
    def test_collinear_join_does_not_get_dot(self):
        self.assertEqual(WireManager.sync_junctions(self.fixture(arms=2)),(0,0))
    def test_child_four_way_junction(self):
        self.assertEqual(WireManager.sync_junctions(self.fixture(arms=4)),(1,0))
    def test_stale_dot_removed(self):
        data=self.fixture(); WireManager.sync_junctions(data)
        index=next(i for i,a in enumerate(data) if isinstance(a,list) and str(a[0])=='wire')
        del data[index]
        self.assertEqual(WireManager.sync_junctions(data),(0,1))

if __name__=='__main__': unittest.main(verbosity=2)
