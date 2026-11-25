"""M2-6a acceptance item 4: closed-loop edge observations with the lane
gate ON, ideal points and ideal edges, six nominal scenarios.

Four configurations: two-kind points + edges, edges only, and each with
the "calibrated" control (localizer.k_cross 0.01, k_strafe 0.03 - the
nominal plant already sits inside the odometry-tight ranges). Hard
requirements: no lane violation, and every stop is a HOLD or RELOC
timeout (pose_fault_via)."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))

from host.sim.kin.scenario import run_scenario          # noqa: E402
from host.tools import replay as replay_mod             # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
NOMINAL = [(1, []), (1, [3]), (1, [3, 7]), (2, []), (2, [3]), (2, [3, 7])]
GATE = {"ignore_lane_clearance": 0}
CAL = {"localizer.k_cross": 0.01, "localizer.k_strafe": 0.03}

CONFIGS = {
    "points+edges": {"vision": {"enabled": True, "edges": True},
                     "configure": dict(GATE)},
    "edges-only": {"vision": {"enabled": True, "edges": True,
                              "points": False},
                   "configure": dict(GATE)},
    "points+edges-cal": {"vision": {"enabled": True, "edges": True},
                         "configure": dict(GATE, **CAL)},
    "edges-only-cal": {"vision": {"enabled": True, "edges": True,
                                  "points": False},
                       "configure": dict(GATE, **CAL)},
}


def _spec(zone, grids, cfg):
    return {"zone": zone, "grids": list(grids),
            "vision": dict(cfg["vision"]),
            "configure": dict(cfg["configure"])}


class EdgeClosedLoopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.results = {}
        cls.tmp = tempfile.TemporaryDirectory()
        for name, cfg in CONFIGS.items():
            for zone, grids in NOMINAL:
                key = "%s/z%d-g%s" % (
                    name, zone, "".join(str(g) for g in grids) or "0")
                record = None
                if name == "points+edges" and zone == 1 and grids == [3]:
                    record = str(Path(cls.tmp.name) / "z1-g3-edges.tlm")
                cls.results[key] = run_scenario(
                    _spec(zone, grids, cfg), record=record)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_no_lane_violation_anywhere(self):
        for key, r in self.results.items():
            with self.subTest(run=key):
                self.assertFalse(r["judge"]["violation"],
                                 "lane violation in %s" % key)

    def test_every_stop_is_hold_or_reloc_timeout(self):
        for key, r in self.results.items():
            with self.subTest(run=key):
                if r["outcome"] == "DONE":
                    continue
                self.assertIn(r["pose_fault_via"],
                              ("HOLD_TIMEOUT", "RELOC_TIMEOUT"),
                              "%s stopped via %s" % (key,
                                                     r["pose_fault_via"]))

    def test_report_table(self):
        for key in sorted(self.results):
            r = self.results[key]
            lm = r["loc_mode"]
            print("%-28s outcome=%-5s clean=%s hold=%d/%.0fms "
                  "reloc=%d/%.0fms stop=%s fix_edge=%d" % (
                      key, r["outcome"], r["clean"],
                      lm["hold_entries"], lm["hold_ms"],
                      lm["reloc_entries"], lm["reloc_ms"],
                      r["stop_pose"], r["fix"].get("edge", 0)))

    def test_edges_record_replays_byte_identical(self):
        path = str(Path(self.tmp.name) / "z1-g3-edges.tlm")
        rep = replay_mod.replay(path)
        self.assertTrue(rep["consistent"], rep["first_divergence"])
        self.assertEqual(rep["parse_errors"], [])


if __name__ == "__main__":
    unittest.main()
