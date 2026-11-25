"""Audit the C return planner with nominal routes and independent footprint checks."""
import math
import subprocess
import unittest

from tools import hostcc
from host.sim.kin.judge import Judge
from host.sim.kin.mask import FieldMask
from host.tools.lane_audit import _leaf, _node_positions
from host.tools.gen_config import load


BOARD = hostcc.ROOT / "firmware" / "board"


def read_plan(output):
    result = {"FORWARD": {}, "FROM": {}, "RETURN": {}, "TRACE": {}}
    for line in output.splitlines():
        key, slot, *values = line.split()
        parts = tuple(float(v) for v in values)
        if key in ("FORWARD", "RETURN"):
            result[key].setdefault(int(slot), []).append(parts)
        elif key in ("FROM", "TRACE"):
            result[key][int(slot)] = parts
        else:
            result[key] = (int(slot), *parts)
    return result


class ReturnPathTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.exe = hostcc.build([hostcc.TESTS_C / "return_host.c", BOARD / "car_config.c",
                                *hostcc.core_sources("nav/Navigation.c", "nav/path_plan.c",
                                                     "motion/follower.c", "motion/profile.c")],
                               "return-host", includes=[BOARD, *hostcc.core_includes()])
        cls.cfg = load()
        cls.mask = FieldMask.load()
        cls.turn_positions = {
            pos for pos, clearance in zip(_node_positions(cls.cfg),
                                          _leaf(cls.cfg, "field", "turn_clearance_mm"))
            if clearance >= _leaf(cls.cfg, "field", "turn_min_clearance_mm")}

    def plan(self, zone, stage, grids=0, offset=0, fault="-", simulate=False):
        p = subprocess.run([str(self.exe), str(zone), str(stage), str(grids), str(offset),
                            fault, str(int(simulate))], capture_output=True, text=True, check=False)
        self.assertEqual(p.returncode, 0, p.stdout[-800:] + p.stderr)
        return read_plan(p.stdout)

    def test_each_dock_reverses_original_xy_and_fixed_headings(self):
        for zone in (1, 2):
            for grids in (0, 1, 2):
                for dock in range(7):
                    with self.subTest(zone=zone, grids=grids, dock=dock):
                        result = self.plan(zone, dock, grids)
                        self.assertEqual(result["BUDGET"][0], dock + 1)
                        initial = result["INITIAL"][1:]
                        self.assertEqual(result["RETURN"][dock][-1], initial)
                        for index, stage in enumerate(reversed(range(dock + 1))):
                            start = initial if stage == 0 else result["FORWARD"][stage - 1][-1]
                            forward = [start, *result["FORWARD"][stage]]
                            backward = [result["FROM"][index], *result["RETURN"][index]]
                            self.assertEqual(backward[0], forward[-1])
                            self.assertEqual(backward[-1], forward[0])
                            original_translations = [(b[:2], a[:2], b[2]) for a, b in
                                                     zip(forward, forward[1:]) if a[:2] != b[:2]]
                            reverse_translations = [(a[:2], b[:2], b[2]) for a, b in
                                                    zip(backward, backward[1:]) if a[:2] != b[:2]]
                            self.assertEqual(reverse_translations, original_translations[::-1])
                            for a, b in zip(backward, backward[1:]):
                                if abs(math.remainder(b[2] - a[2], 360)) > 0.01:
                                    self.assertEqual(a[:2], b[:2])
                                    self.assertIn(a[:2], self.turn_positions)
                                    self.assertLessEqual(abs(math.remainder(b[2] - a[2], 360)), 95)

    def test_nominal_follower_paths_park_inside_home_before_estimate(self):
        hw = _leaf(self.cfg, "vehicle", "chassis", "envelope_width_mm") / 2.0
        hl = _leaf(self.cfg, "vehicle", "chassis", "length_mm") / 2.0
        for zone in (1, 2):
            for grids in (0, 1, 2):
                with self.subTest(zone=zone, grids=grids):
                    result = self.plan(zone, 6, grids, simulate=True)
                    judge = Judge(self.mask, hw, hl, zone)
                    for ms, pose in result["TRACE"].items():
                        judge.observe(ms, 7, *pose)
                    elapsed, *final = result["END"]
                    judge.observe(elapsed, 7, *final)
                    self.assertLess(elapsed, result["BUDGET"][1])
                    self.assertEqual(judge.out_ticks, 0, judge.first_out)
                    summary = judge.summary()
                    self.assertGreater(summary["park_margin_mm"], 0.0, summary)
                    print("return zone=%s grids=%s elapsed_ms=%s eta_ms=%s lane_mm=%.3f parking_mm=%.3f" %
                          (zone, grids, elapsed, result["BUDGET"][1],
                           summary["lane_min_clearance_mm"], summary["park_margin_mm"]))

    def test_retains_safe_measured_raw_offset_approach(self):
        result = self.plan(1, 2, grids=1, offset=42)
        raw_dock = result["FORWARD"][1][-1]
        self.assertEqual(raw_dock[:2], (1242.0, 340.0))
        self.assertEqual(result["RETURN"][0][-1], raw_dock)
        self.assertEqual(result["FROM"][1], raw_dock)
        self.assertEqual(result["RETURN"][1][0], (1200.0, 340.0, raw_dock[2]))

    def test_refuses_unreachable_or_untrustworthy_return(self):
        for fault in ("wrong-dock", "moving-heading", "nonfinite", "missing-stage", "distinct-park",
                      "wrong-zone", "zero-speed", "overflow", "half-turn", "finished", "stale-route",
                      "unaudited"):
            with self.subTest(fault=fault):
                result = self.plan(1, 4, fault=fault)
                self.assertEqual(result["REJECT"][:2], (0, 0.0))
                self.assertNotIn("BUDGET", result)
                if fault == "unaudited":
                    self.assertGreater(result["REJECT"][2], 0)


if __name__ == "__main__":
    unittest.main()
