"""Mission clock and audited return through Car_Step, judge and exact replay."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from host.sim.kin.scenario import run_scenario
from host.tools.replay import replay
from host.tools.telemetry import S_NAMES, frame_dict, parse_stream


def spec(zone, limit):
    return {"zone": zone, "vision": {"enabled": True}, "configure": {
        "time_limit_ms": limit, "time_budget.transfer_ms": 12000,
        "time_budget.reserve_ms": 2500, "time_budget.speed_mm_s": 300,
    }}


class TimeBudgetReturnTests(unittest.TestCase):
    def test_both_starts_return_before_new_pick_without_crossing_lane(self):
        for zone in (1, 2):
            with self.subTest(zone=zone), TemporaryDirectory() as tmp:
                path = Path(tmp) / "return.tlm"
                result = run_scenario(spec(zone, 42000), record=path)
                self.assertEqual(result["outcome"], "DONE", result)
                self.assertEqual(result["scored_picks"], 0)
                self.assertLessEqual(result["elapsed_ms"], 42000)
                self.assertFalse(result["judge"]["violation"])
                self.assertGreaterEqual(result["judge"]["park_margin_mm"], 0.0)
                check = replay(path)
                self.assertTrue(check["consistent"], check)
                print(f"zone {zone}: {result['elapsed_ms']} ms, "
                      f"park {result['judge']['park_margin_mm']} mm, replay {check['steps']} steps")

    def test_budget_checks_next_leg_and_keeps_earned_score(self):
        for zone in (1, 2):
            with self.subTest(zone=zone):
                result = run_scenario(spec(zone, 58000))
                self.assertEqual(result["outcome"], "DONE", result)
                self.assertEqual((result["scored_picks"], result["scored_places"]), (3, 0))
                self.assertLessEqual(result["elapsed_ms"], 58000)
                self.assertFalse(result["judge"]["violation"])
                self.assertGreaterEqual(result["judge"]["park_margin_mm"], 0.0)
                print(f"after raw, zone {zone}: {result['elapsed_ms']} ms, retained 3 picks")

    def test_hard_deadline_stops_even_before_a_dock(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "stop.tlm"
            result = run_scenario(spec(1, 10000), record=path)
            self.assertEqual(result["mission_fault"], "TIMEOUT", result)
            self.assertEqual(result["scored_picks"], 0)
            frames, errors = parse_stream(path.read_bytes())
            self.assertFalse(errors)
            state = S_NAMES.index("state")
            elapsed = S_NAMES.index("elapsed_ms")
            first_fault = next(frame_dict(f) for f in frames if f.type == "S"
                               and int(frame_dict(f)["s_fields"][state]) == 4)
            stamp = int(first_fault["s_fields"][elapsed])
            self.assertGreaterEqual(stamp, 10000)
            self.assertLessEqual(stamp, 10050)
            for frame in frames:
                if frame.type == "O" and frame.step >= first_fault["step"]:
                    out = frame_dict(frame)
                    self.assertEqual((out["kind"], out["w"]), (1, [0.0] * 4))
            self.assertTrue(replay(path)["consistent"])
            print(f"hard stop first recorded at {stamp} ms")


if __name__ == "__main__":
    unittest.main()
