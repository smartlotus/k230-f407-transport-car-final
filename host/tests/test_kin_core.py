"""Kin mask/judge/plant/imu unit tests (stdlib only)."""
import hashlib
import math
import random
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))

from host.sim.kin.judge import Judge
from host.sim.kin.mask import FieldMask
from host.sim.kin.plant import Plant
from host.sim.kin.rig import Rig, _leaf
from host.sim.kin.scenario import TurnMeter
from host.sim.kin.sensors import ImuModel

ROOT = Path(__file__).resolve().parents[2]

EXPECTED_HIST = {0: 326880, 1: 57600, 2: 11408, 3: 12800, 6: 912, 255: 230400}
POINT_QUERIES = [
    (150, 150, 3), (150, 2250, 3), (1200, 1200, 0), (776, 776, 1),
    (2395, 920, 2), (1200, 2395, 2), (2325, 1200, 2), (-10, 1200, 255),
    (2399.9, 0.1, 0), (0.1, 0.1, 3), (551.0, 776, 0), (551.5, 776, 1),
    (1848.5, 776, 1), (1849.0, 776, 0),
]
KNOWN_POSES = [
    ((150, 150, 0), {3: 5772}, 2.5, "outside"),
    ((150, 2250, 0), {3: 5772}, 2.5, "outside"),
    ((2000, 700, 180), {0: 5925}, 11.25, "yellow"),
    ((1840, 700, 0), {0: 2765, 1: 3160}, -148.75, "yellow"),
    ((1200, 2030, 45), {0: 5883}, 16.707, "station"),
    ((1200, 2030, 43.5), {0: 5876}, 16.638, "station"),
    ((2000, 1200, 45), {0: 5883}, 46.707, "station"),
    ((1200, 1200, 0), {0: 5772}, 77.962, "yellow"),
    ((1200, 1200, 45), {0: 5828}, 133.575, "yellow"),
    ((275, 2060, 0), {0: 4649, 3: 1276}, 135.0, "outside"),
    ((1200, 2250, 90), {0: 2886, 2: 2594, 6: 292}, -140.0, "station"),
    ((2300, 1200, 0), {0: 1872, 2: 2828, 6: 292, 255: 858}, -150.0, "station"),
    ((140, 1200, 0), {}, 0.0, "outside"),
    ((139, 1200, 0), {}, -1.0, "outside"),
]
EXPECTED_RECTS = [
    (551.25, 551.25, 1001.25, 1001.25, "yellow"),
    (1398.75, 551.25, 1848.75, 1001.25, "yellow"),
    (551.25, 1398.75, 1001.25, 1848.75, "yellow"),
    (1398.75, 1398.75, 1848.75, 1848.75, "yellow"),
    (2250.0, 911.25, 2400.0, 1488.75, "station"),
    (911.25, 2250.0, 1488.75, 2400.0, "station"),
]
# Recorded Plant.step sequence (300 steps, seed 7). Pulses and times are
# exact. Quantize truth and yaw rate to 1e-8 to absorb platform libm rounding.
PLANT_REF_SHA = "881a2e0675feb44aaecb91ace6fc7c38e4871fe54d779a2883a337563ea47f60"


def run_drill(n, plant_kwargs=None):
    cfg = {"drill": n}
    rig = Rig(configure=cfg, plant_kwargs=plant_kwargs)
    rig.plant.reset_pose(0.0, 0.0, 0.0)

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
    rig.on_tick = press
    st = rig.run()
    return rig, st


class MaskTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mask = FieldMask.load()

    def test_dimensions_and_histogram(self):
        self.assertEqual((self.mask.width, self.mask.height), (800, 800))
        self.assertEqual(self.mask.histogram(), EXPECTED_HIST)

    def test_point_queries(self):
        for x, y, want in POINT_QUERIES:
            with self.subTest(point=(x, y)):
                self.assertEqual(self.mask.klass(x, y), want)

    def test_forbidden_rects_area_and_shape(self):
        hist = self.mask.histogram()
        forbidden_px = sum(v for k, v in hist.items() if k not in (0, 3))
        rects = self.mask.forbidden_rects()
        area = sum((r[2] - r[0]) * (r[3] - r[1]) for r in rects)
        self.assertAlmostEqual(area, forbidden_px * 3.75 * 3.75, places=6)
        for want in EXPECTED_RECTS:
            self.assertIn(want, [(round(r[0], 2), round(r[1], 2), round(r[2], 2),
                                  round(r[3], 2), r[4]) for r in rects])

    def test_config_landmarks_and_nodes_on_mask(self):
        nodes = _leaf("field", "nodes_mm")
        for x, y in nodes[1:]:
            self.assertEqual(self.mask.klass(x, y), 0, "node (%s,%s)" % (x, y))
        for zone in ("zone1_initial", "zone2_initial"):
            pose = _leaf("field", "start_zones", zone)
            self.assertEqual(self.mask.klass(pose[0], pose[1]), 3, zone)


class JudgeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.judge = Judge(FieldMask.load(), 140.0, 147.5, 1)

    def test_known_poses(self):
        for (x, y, yaw), exp_px, exp_clr, exp_grp in KNOWN_POSES:
            with self.subTest(pose=(x, y, yaw)):
                px = self.judge.pixels(x, y, yaw)
                for klass, want in exp_px.items():
                    got = px.get(klass, 0)
                    if want == 0:
                        self.assertEqual(got, 0)
                    else:
                        self.assertLessEqual(abs(got - want), max(2, 0.02 * want))
                clr, grp = self.judge.clearance(x, y, yaw)
                self.assertLessEqual(abs(clr - exp_clr), 0.011)
                self.assertEqual(grp, exp_grp)

    def test_single_violation_tick_is_recorded(self):
        j = Judge(FieldMask.load(), 140.0, 147.5, 1)
        j.observe(1000, 0, 1840.0, 700.0, 0.0)   # inside the yellow block
        s = j.summary()
        self.assertTrue(s["violation"])
        self.assertEqual(s["out_ticks"], 1)
        self.assertIsNotNone(s["first_out"])
        self.assertEqual(s["first_out"]["group"], "yellow")
        self.assertEqual(s["first_out"]["stage"], 0)
        self.assertLess(s["first_out"]["clearance_mm"], 0.0)

    def test_lane_and_zone_classification(self):
        j = Judge(FieldMask.load(), 140.0, 147.5, 1)
        j.observe(0, 0, 150.0, 150.0, 0.0)     # inside start zone -> zone tick
        j.observe(10, 0, 1200.0, 1200.0, 0.0)  # lane tick
        s = j.summary()
        self.assertIsNotNone(s["zone_min_clearance_mm"])
        self.assertIsNotNone(s["lane_min_clearance_mm"])
        self.assertEqual(s["lane_min_at"]["stage"], 0)
        self.assertEqual(s["zone_min_at"]["stage"], 0)
        parked = Judge(FieldMask.load(), 140.0, 147.5, 1)
        parked.observe(0, 0, 150.0, 150.0, 0.0)
        self.assertAlmostEqual(parked.summary()["park_margin_mm"], 2.5, places=2)


class JudgeEdgeTests(unittest.TestCase):
    """m1-6b: start/stop-zone edge contact is separate from lane violation."""

    @classmethod
    def setUpClass(cls):
        cls.mask = FieldMask.load()

    def _judge(self, zone):
        return Judge(self.mask, 140.0, 147.5, zone)

    def test_zone_edge_vs_lane_violation(self):
        # (150,146) dips 1.5 mm past the y=0 field edge while still covering
        # own-zone pixels: edge contact for zone 1, lane violation for zone 2.
        j = self._judge(1)
        j.observe(0, 0, 150.0, 146.0, 0.0)
        s = j.summary()
        self.assertFalse(s["violation"])
        self.assertEqual(s["out_ticks"], 0)
        self.assertEqual(s["zone_edge_ticks"], 1)
        self.assertAlmostEqual(s["zone_edge_min_mm"], -1.5, places=2)
        self.assertEqual(s["first_zone_edge"]["stage"], 0)
        self.assertIn("pose", s["first_zone_edge"])
        self.assertIn("ms", s["first_zone_edge"])

        j = self._judge(2)
        j.observe(0, 0, 150.0, 146.0, 0.0)
        s = j.summary()
        self.assertTrue(s["violation"])
        self.assertEqual(s["out_ticks"], 1)
        self.assertEqual(s["first_out"]["group"], "outside")
        self.assertEqual(s["zone_edge_ticks"], 0)

        # Mirror case at the top edge for zone 2.
        j = self._judge(2)
        j.observe(0, 0, 150.0, 2254.0, 0.0)
        s = j.summary()
        self.assertFalse(s["violation"])
        self.assertEqual(s["zone_edge_ticks"], 1)
        self.assertAlmostEqual(s["zone_edge_min_mm"], -1.5, places=2)
        j = self._judge(1)
        j.observe(0, 0, 150.0, 2254.0, 0.0)
        s = j.summary()
        self.assertTrue(s["violation"])
        self.assertEqual(s["first_out"]["group"], "outside")

    def test_outside_without_zone_pixels_is_violation(self):
        for zone in (1, 2):
            j = self._judge(zone)
            j.observe(0, 0, 139.0, 1200.0, 0.0)  # crosses x=0, no START px
            s = j.summary()
            self.assertTrue(s["violation"], zone)
            self.assertEqual(s["first_out"]["group"], "outside")
            self.assertEqual(s["zone_edge_ticks"], 0)

    def test_yellow_still_lane_violation(self):
        j = self._judge(1)
        j.observe(0, 0, 1840.0, 700.0, 0.0)
        s = j.summary()
        self.assertTrue(s["violation"])
        self.assertEqual(s["first_out"]["group"], "yellow")
        self.assertEqual(s["zone_edge_ticks"], 0)

    def test_first_out_group_is_deepest_penetration(self):
        # Both poses overlap station and outside rects; the deeper SAT
        # penetration decides first_out.group.
        j = self._judge(1)
        j.observe(0, 0, 2410.0, 1200.0, 0.0)
        s = j.summary()
        self.assertTrue(s["violation"])
        self.assertEqual(s["first_out"]["group"], "outside")
        self.assertAlmostEqual(s["first_out"]["clearance_mm"], -150.0,
                               places=2)

        j = self._judge(1)
        j.observe(0, 0, 2380.0, 1200.0, 0.0)
        s = j.summary()
        self.assertTrue(s["violation"])
        self.assertEqual(s["first_out"]["group"], "station")
        self.assertAlmostEqual(s["first_out"]["clearance_mm"], -150.0,
                               places=2)


class TurnMeterTests(unittest.TestCase):
    def test_unwrap_and_peaks(self):
        m = TurnMeter()
        for yaw in (179.0, -179.0, 179.0, -170.0):
            m.feed(yaw)
        self.assertAlmostEqual(m.total_deg, 15.0, places=6)
        self.assertAlmostEqual(m.net_deg, 11.0, places=6)
        self.assertAlmostEqual(m.net_peak_deg, 11.0, places=6)

    def test_first_feed_sets_baseline(self):
        m = TurnMeter()
        m.feed(30.0)
        self.assertEqual(m.total_deg, 0.0)
        m.feed(35.0)
        self.assertAlmostEqual(m.total_deg, 5.0)
        m.feed(10.0)
        self.assertAlmostEqual(m.net_deg, -20.0, places=6)
        self.assertAlmostEqual(m.net_peak_deg, 20.0, places=6)


class PlantImuTests(unittest.TestCase):
    def test_default_step_sequence_unchanged(self):
        p = Plant()
        rng = random.Random(7)
        acc = hashlib.sha256()
        for now in range(10, 3001, 10):
            rpm = [rng.uniform(-3000, 3000) for _ in range(4)]
            pulses, yr = p.step(rpm, 0.01, now)
            if now == 10:
                self.assertEqual(tuple(pulses), (0, 0, 0, 0))
            quantized = [round(value * 10**8) for value in (yr, *p.truth())]
            acc.update(struct.pack("<i4i4q", now, *pulses, *quantized))
        self.assertEqual(acc.hexdigest(), PLANT_REF_SHA)

    def test_radius_scale_scales_truth_not_estimate(self):
        rig, st = run_drill(1, {"radius_scale": [1.01] * 4})
        self.assertEqual(st["state"], "DONE")
        tx, ty, tyaw = rig.truth()
        ep = st["pose"]
        self.assertAlmostEqual(ty, 1010.0, delta=15.0)
        self.assertAlmostEqual(float(ep[1]), 1000.0, delta=15.0)

    def test_lateral_eff_scales_sideways_truth(self):
        rig, st = run_drill(2, {"lateral_eff": 0.9})
        self.assertEqual(st["state"], "DONE")
        tx, ty, tyaw = rig.truth()
        self.assertAlmostEqual(tx, 900.0, delta=15.0)
        self.assertAlmostEqual(float(st["pose"][0]), 1000.0, delta=15.0)

    def test_yaw_eff_and_half_span_scale(self):
        rig, st = run_drill(4, {"yaw_eff": 0.9})
        self.assertEqual(st["state"], "DONE")
        _tx, _ty, tyaw = rig.truth()
        est_yaw = math.degrees(float(st["pose"][2])) % 360.0
        self.assertLess(abs(tyaw - est_yaw), 12.0)
        rig, st = run_drill(4, {"half_span_scale": 1.1})
        self.assertEqual(st["state"], "DONE")
        _tx, _ty, tyaw = rig.truth()
        self.assertLess(abs(tyaw - est_yaw), 12.0)

    def test_imu_model_bias_residual_scale_noise(self):
        rng = random.Random(3)
        imu = ImuModel(rng, bias_dps=1.0, residual_bias_dps=0.5,
                       scale=1.01, noise_dps=0.0)
        base = imu.sample(0.5, False)
        self.assertAlmostEqual(base, 0.5 * 1.01 + math.radians(1.0), places=6)
        with_res = imu.sample(0.5, True)
        self.assertAlmostEqual(with_res - base, math.radians(0.5), places=6)
        # noise: same seed gives the same sequence; noise is nonzero
        m1 = ImuModel(random.Random(9), noise_dps=0.1)
        m2 = ImuModel(random.Random(9), noise_dps=0.1)
        s1 = [m1.sample(0.3, True) for _ in range(20)]
        s2 = [m2.sample(0.3, True) for _ in range(20)]
        self.assertEqual(s1, s2)
        self.assertTrue(any(abs(v - 0.3) > 1e-6 for v in s1))


if __name__ == "__main__":
    unittest.main()
