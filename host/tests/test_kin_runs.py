"""Kin scenario / monte-carlo / cli tests (slow: real Car_Step rounds)."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))

from host.sim.kin import cli
from host.sim.kin.montecarlo import run_mc, sample_spec
from host.sim.kin.scenario import run_scenario

AUDIT = [(1, []), (1, [3]), (1, [3, 7]), (2, []), (2, [3]), (2, [3, 7])]
# M1-9: new route geometry, constant-heading strategy, cruise 400 / accel 800.
EXPECTED_MS_MACOS = {(1, ()): 70340, (1, (3,)): 76460, (1, (3, 7)): 86170,
                     (2, ()): 70310, (2, (3,)): 70520, (2, (3, 7)): 75260}
# glibc and macOS libm differ by ~1 ulp; the closed loop amplifies that into a
# small elapsed difference on some combos (same platform split as the golden
# step sequence in test_default_step_sequence_unchanged). Linux values are
# filled in from the container run; absent a measured difference the macOS
# numbers stand.
EXPECTED_MS = EXPECTED_MS_MACOS


def _key(zone, grids):
    return (zone, tuple(grids))


class ScenarioTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.results = {}
        for zone, grids in AUDIT:
            cls.results[_key(zone, grids)] = run_scenario(
                {"zone": zone, "grids": list(grids)})

    def test_nominal_six_combos_done_clean_exact_time(self):
        for (zone, grids), result in self.results.items():
            with self.subTest(zone=zone, grids=grids):
                self.assertEqual(result["outcome"], "DONE")
                self.assertEqual((result["picks"], result["places"]), (24, 24))
                self.assertTrue(result["clean"], result["judge"])
                self.assertEqual(result["elapsed_ms"], EXPECTED_MS[_key(zone, grids)])
                # M1-9 acceptance: no start/stop-zone edge contact on nominal runs.
                self.assertEqual(result["judge"]["zone_edge_ticks"], 0)
                # M1-9 acceptance: cumulative net-turn peak stays <= 95 deg.
                self.assertLessEqual(result["timing"]["turn_net_peak_deg"], 95.0)

    def test_other_zone_pixels_reported_honestly(self):
        # M1-9: other-zone pixel counts are recorded, not hidden. The zone-1
        # [3,7] detour presses into zone 2's blue area; the nominal zone-2
        # empty-grid route does the mirror-image thing.
        self.assertEqual(self.results[_key(1, ())]["judge"]["other_zone_px_max"], 0)
        self.assertEqual(self.results[_key(1, (3,))]["judge"]["other_zone_px_max"], 0)
        self.assertGreater(self.results[_key(1, (3, 7))]["judge"]["other_zone_px_max"], 500)
        self.assertGreater(self.results[_key(2, ())]["judge"]["other_zone_px_max"], 500)
        self.assertEqual(self.results[_key(2, (3,))]["judge"]["other_zone_px_max"], 0)
        self.assertEqual(self.results[_key(2, (3, 7))]["judge"]["other_zone_px_max"], 0)

    def test_lane_min_clearance_bands(self):
        # M1-9 per-edge clearances bottom out at 51.25 mm; the car tracks the
        # lane centreline so the simulated minimum sits just under that.
        for zone, grids in AUDIT:
            r = self.results[_key(zone, grids)]
            lane = r["judge"]["lane_min_clearance_mm"]
            self.assertTrue(50.0 <= lane <= 52.0, ((zone, grids), lane))
            self.assertEqual(r["judge"]["lane_min_at"]["group"], "yellow")

    def test_zone1_grids37_enters_other_zone(self):
        r = self.results[_key(1, (3, 7))]
        self.assertGreater(r["judge"]["other_zone_px_max"], 0)

    def test_error_max_excludes_prestart_pose(self):
        # m1-6b: max_* accumulate only once round_id != 0; nominal estimate
        # error stays sub-mm.
        for key in ((1, (3,)), (2, (3,))):
            with self.subTest(key=key):
                err = self.results[key]["error"]
                self.assertLess(err["max_mm"], 1.0)
                self.assertLess(err["max_deg"], 0.1)

    def test_turn_accounting_nominal_regression(self):
        # m1-5c nominal six-combo regression values (macOS reference; the
        # closed loop amplifies libm 1-ulp differences, so the tolerance is
        # loose enough for platform noise but catches accounting breakage).
        # M1-9 constant-heading route: eight 90 deg dock-heading changes per
        # round (180 deg reversals split into two 90 deg turns), cumulative
        # net-turn peak exactly 90 deg.
        expected = {
            (1, ()): (720.005, 90.000),
            (1, (3,)): (720.000, 90.000),
            (1, (3, 7)): (719.995, 90.000),
            (2, ()): (720.037, 90.012),
            (2, (3,)): (720.035, 90.004),
            (2, (3, 7)): (720.045, 90.007),
        }
        for key, result in self.results.items():
            with self.subTest(key=key):
                timing = result["timing"]
                self.assertIn("turn_total_deg", timing)
                self.assertIn("turn_net_peak_deg", timing)
                total, peak = expected[key]
                self.assertAlmostEqual(timing["turn_total_deg"], total,
                                       delta=1.0)
                self.assertAlmostEqual(timing["turn_net_peak_deg"], peak,
                                       delta=1.0)

    def test_start_delay_postpones_start(self):
        base = self.results[_key(1, (3,))]
        delayed = run_scenario({"zone": 1, "grids": [3],
                                "start_delay_ms": 3000})
        self.assertEqual(delayed["outcome"], "DONE")
        self.assertAlmostEqual(delayed["start_ms"] - base["start_ms"],
                               3000, delta=10)
        self.assertLessEqual(abs(delayed["elapsed_ms"] - base["elapsed_ms"]),
                             50)
        self.assertNotEqual(delayed["trace_sha256"], base["trace_sha256"])
        self.assertEqual(delayed["timing"]["turn_total_deg"],
                         base["timing"]["turn_total_deg"])

    def test_bias_dps1_heading_stays_accurate(self):
        """M1-9 §2.6: with a 1 deg/s gyro bias and no start delay, the bias must
        be learned before READY so the whole round stays under 0.3 deg."""
        r = run_scenario({"imu": {"bias_dps": 1.0}, "start_delay_ms": 0})
        self.assertEqual(r["outcome"], "DONE")
        self.assertLess(r["error"]["max_deg"], 0.3)
        self.assertIsNotNone(r["ready_at"])
        self.assertGreaterEqual(r["ready_at"], 3000,
                                "READY at %s ms, before bias_ready_ms" % r["ready_at"])

    def test_noisy_gyro_never_reaches_ready(self):
        """M1-9 §2.6: a gyro that never settles must keep the car out of READY."""
        r = run_scenario({"imu": {"noise_dps": 50.0}, "max_ms": 20000})
        self.assertIsNone(r["ready_at"], "car reached READY on a noisy gyro")
        self.assertNotEqual(r["outcome"], "DONE")
        self.assertEqual(r["picks"], 0)

    def test_lane_gate_no_lost_during_startup(self):
        # m1-5c: the localizer reset must not report LOST while fresh sensor
        # samples are still valid. The pre-fix transient was two LOST ticks at
        # ~50-60 ms; the lane gate itself legitimately stops the run later
        # (sigma grows with distance and 3*sigma crosses the clearance
        # threshold — the same physics as the M1-6 D-table, ~1.1 s here with
        # start_sigma_mm=3), so the assertion covers only the startup window.
        result = run_scenario({"zone": 1, "grids": [3],
                               "configure": {"ignore_lane_clearance": 0,
                                             "start_sigma_mm": 3}})
        first = result["first_lost_any_ms"]
        self.assertTrue(first is None or first > 500,
                        "LOST tick at %s ms during startup" % first)

    def test_same_spec_twice_identical(self):
        again = run_scenario({"zone": 1, "grids": [3]})
        self.assertEqual(again, self.results[_key(1, (3,))])

    def test_unknown_keys_raise(self):
        with self.assertRaises(ValueError):
            run_scenario({"bogus_key": 1})
        with self.assertRaises(ValueError):
            run_scenario({"plant": {"bogus": 1}})
        with self.assertRaises(ValueError):
            run_scenario({"imu": {"bogus": 1}})

    def test_radius_scale_common_105_violates_in_stage0(self):
        # M1-9 lane clearances (~51 mm) absorb the old 1.03 perturbation; 1.05
        # is the smallest common-radius factor that still violates.
        r = run_scenario({"zone": 1, "grids": [3],
                          "plant": {"radius_scale_common": 1.05}})
        self.assertEqual(r["outcome"], "DONE")
        self.assertTrue(r["judge"]["violation"])
        self.assertFalse(r["clean"])
        fo = r["judge"]["first_out"]
        self.assertEqual(fo["stage"], 0)
        self.assertEqual(fo["group"], "yellow")
        self.assertEqual(r["loc_at_first_out"], "OK")
        self.assertAlmostEqual(fo["ms"], 10930, delta=400)
        self.assertAlmostEqual(fo["pose"][0], 1141, delta=25)
        self.assertAlmostEqual(fo["pose"][1], 1252, delta=25)

    def test_radius_scale_common_1005_stays_clean(self):
        r = run_scenario({"zone": 1, "grids": [3],
                          "plant": {"radius_scale_common": 1.005}})
        self.assertTrue(r["clean"])


class MonteCarloTests(unittest.TestCase):
    PROFILE = {"base": {"zone": 1, "grids": []},
               "vary": {"plant.forward_eff": ["uniform", 0.98, 1.0],
                        "imu.noise_dps": ["const", 0.05],
                        "plant.radius_scale_wheel": ["uniform", 0.995, 1.005]}}

    @classmethod
    def setUpClass(cls):
        cls.r_jobs1 = run_mc(cls.PROFILE, 6, seed=11, jobs=1)
        cls.r_jobs3 = run_mc(cls.PROFILE, 6, seed=11, jobs=3)
        cls.r_seed12 = run_mc(cls.PROFILE, 6, seed=12, jobs=3)

    def test_jobs_do_not_change_digest(self):
        self.assertEqual(self.r_jobs1["digest"], self.r_jobs3["digest"])
        self.assertEqual(len(self.r_jobs1["results"]), 6)

    def test_different_seed_different_digest(self):
        self.assertNotEqual(self.r_jobs1["digest"], self.r_seed12["digest"])

    def test_round_i_reproduces_batch_trace(self):
        spec, drawn = sample_spec(self.PROFILE, 2, 11)
        solo = run_scenario(spec)
        self.assertEqual(solo["trace_sha256"],
                         self.r_jobs1["results"][2]["trace_sha256"])
        self.assertEqual(drawn["imu.noise_dps"], 0.05)
        self.assertEqual(len(drawn["plant.radius_scale_wheel"]), 4)

    def test_aggregate_counts_sum_to_runs(self):
        counts = self.r_jobs1["aggregate"]["counts"]
        self.assertEqual(sum(counts.values()), 6)


class SampleSpecTests(unittest.TestCase):
    """sample_spec must be a pure function of (profile, round, seed)."""

    PROFILE = {"base": {"zone": 1, "grids": []},
               "vary": {"plant.forward_eff": ["uniform", 0.98, 1.0],
                        "imu.noise_dps": ["const", 0.05],
                        "plant.radius_scale_wheel": ["uniform", 0.995, 1.005]}}

    def test_sample_spec_is_repeatable_per_round(self):
        first = sample_spec(self.PROFILE, 2, 11)
        self.assertEqual(first, sample_spec(self.PROFILE, 2, 11))
        other = sample_spec(self.PROFILE, 3, 11)
        self.assertNotEqual(first[0]["seed"], other[0]["seed"])
        self.assertNotEqual(first[1], other[1])


class CliTests(unittest.TestCase):
    def test_kin_nominal_exit_zero(self):
        self.assertEqual(cli.kin([]), 0)

    def test_kin_radius_violation_exit_nonzero(self):
        self.assertNotEqual(
            cli.kin(["--set", "plant.radius_scale_common=1.05"]), 0)

    def test_audit_exit_zero(self):
        self.assertEqual(cli.audit([]), 0)


if __name__ == "__main__":
    unittest.main()
