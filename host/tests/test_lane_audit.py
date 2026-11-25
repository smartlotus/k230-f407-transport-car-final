"""lane_audit: measured field-mask clearances must match field.json (M1-9)."""
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from host.tools import gen_config
from host.tools.lane_audit import measure_edges, measure_turns, _edge_endpoints, \
    _judge, _node_positions, _leaf, TOLERANCE_MM


class LaneAuditTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = gen_config.load()
        cls.judge = _judge(cls.config)
        cls.edges = _edge_endpoints(cls.config)
        cls.positions = _node_positions(cls.config)
        cls.edge_clear = measure_edges(cls.judge, cls.edges)
        cls.turn_clear = measure_turns(cls.judge, cls.positions)

    def test_check_mode_passes(self):
        result = subprocess.run(
            [sys.executable, "-B", "-m", "host.tools.lane_audit", "--check"],
            cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("all clearances within", result.stdout)

    def test_edge_clearances_match_config(self):
        want = [float(v) for v in _leaf(self.config, "field", "lane_clearance_mm")]
        self.assertEqual(len(want), len(self.edge_clear))
        for i, (got, w) in enumerate(zip(self.edge_clear, want)):
            self.assertLessEqual(abs(got - w), TOLERANCE_MM,
                                 "edge %d: %.3f vs %.3f" % (i + 1, got, w))

    def test_turn_clearances_match_config(self):
        want = [float(v) for v in _leaf(self.config, "field", "turn_clearance_mm")]
        self.assertEqual(len(want), len(self.turn_clear))
        for i, (got, w) in enumerate(zip(self.turn_clear, want)):
            self.assertLessEqual(abs(got - w), TOLERANCE_MM,
                                 "node %d: %.3f vs %.3f" % (i, got, w))

    def test_lane_minimum_meets_acceptance(self):
        # M1-9 acceptance: simulated lane clearance must stay >= 45 mm.
        self.assertGreaterEqual(min(self.edge_clear), 45.0)

    def test_turn_clearance_blocks_forbidden_nodes(self):
        # Nodes 3 and 6 sit on forbidden ground: rotating in place there must
        # measure negative so turn_min_clearance_mm excludes them.
        minimum = float(_leaf(self.config, "field", "turn_min_clearance_mm"))
        self.assertLess(self.turn_clear[3], minimum)
        self.assertLess(self.turn_clear[6], minimum)
        for i, clr in enumerate(self.turn_clear):
            if i not in (3, 6):
                self.assertGreaterEqual(clr, minimum, "node %d" % i)


if __name__ == "__main__":
    unittest.main()
