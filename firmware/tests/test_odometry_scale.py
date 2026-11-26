"""RB-3 odometry scale parameters: a plant disturbance paired with the matching
core scale leaves the drill closure unchanged (brief m1-8-prep part A.4)."""
import math
import random
import unittest

from host.sim.kin.rig import Rig
from host.sim.kin.sensors import ImuModel


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def run_drill(n, configure=None, plant_kwargs=None, imu=None):
    cfg = {"drill": n}
    cfg.update(configure or {})
    rig = Rig(configure=cfg, plant_kwargs=plant_kwargs, imu=imu)
    rig.plant.reset_pose(0.0, 0.0, 0.0)

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
    rig.on_tick = press
    st = rig.run()
    believed = rig.car.status()["pose"]
    return rig, st, believed


def closure(believed, truth):
    """Position (mm) and heading (deg) error of believed pose vs plant truth."""
    return (math.hypot(believed[0] - truth[0], believed[1] - truth[1]),
            abs(wrap_deg(math.degrees(believed[2]) - truth[2])))


class OdometryScaleTests(unittest.TestCase):
    def test_lateral_scale_cancels_lateral_eff(self):
        """drill 2 is a single +X leg: eff 0.9 with core scale 0.9 closes like
        the ideal pair; the unscaled core lands ~100 mm short (drill 7's
        symmetric square would cancel the two lateral legs against each
        other and show nothing)."""
        rig_m, st_m, bel_m = run_drill(2, configure={"wheels.lateral_scale": 0.9},
                                     plant_kwargs={"lateral_eff": 0.9})
        rig_u, st_u, bel_u = run_drill(2, configure={"wheels.lateral_scale": 1.0},
                                     plant_kwargs={"lateral_eff": 0.9})
        self.assertEqual(st_m["state"], "DONE")
        self.assertEqual(st_u["state"], "DONE")
        dm, am = closure(bel_m, rig_m.truth())
        du, au = closure(bel_u, rig_u.truth())
        self.assertLess(dm, 5.0, "matched pair position closure %.2f" % dm)
        self.assertLess(am, 0.5, "matched pair heading closure %.3f" % am)
        self.assertGreater(du, 80.0, "mismatched pair should miss: %.2f" % du)
        print("drill 2 lateral: matched err=%.2f mm/%.3f deg, unscaled err=%.2f mm/%.3f deg"
              % (dm, am, du, au))

    def test_gyro_scale_cancels_imu_scale(self):
        """drill 6 turns at four corners; IMU scale 0.98 with core scale
        1/0.98 keeps believed==actual; the unscaled core overshoots each
        turn and the closure opens."""
        rig_m, st_m, bel_m = run_drill(6, configure={"localizer.gyro_scale": 1.0 / 0.98},
                                     imu=ImuModel(random.Random(0), scale=0.98))
        rig_u, st_u, bel_u = run_drill(6, configure={"localizer.gyro_scale": 1.0},
                                     imu=ImuModel(random.Random(0), scale=0.98))
        self.assertEqual(st_m["state"], "DONE")
        self.assertEqual(st_u["state"], "DONE")
        dm, am = closure(bel_m, rig_m.truth())
        du, au = closure(bel_u, rig_u.truth())
        self.assertLess(dm, 5.0, "matched pair position closure %.2f" % dm)
        self.assertLess(am, 0.5, "matched pair heading closure %.3f" % am)
        self.assertGreater(du + au, 1.0, "mismatched pair should miss: %.2f/%.3f" % (du, au))
        print("drill 6 gyro: matched err=%.2f mm/%.3f deg, unscaled err=%.2f mm/%.3f deg"
              % (dm, am, du, au))

    def test_invalid_scales_rejected(self):
        for key, bad in (("wheels.lateral_scale", 0.4),
                         ("wheels.lateral_scale", 1.6),
                         ("localizer.gyro_scale", 0.85),
                         ("localizer.gyro_scale", 1.15)):
            with self.subTest(key=key, value=bad):
                rig = Rig(configure={key: bad, "drill": 1})
                rig.plant.reset_pose(0.0, 0.0, 0.0)
                rig.on_tick = lambda r, st: r.buttons.__setitem__("start", 1) \
                    if st["state"] == "READY" else None
                st = rig.run()
                self.assertEqual(st["state"], "BOOT", "%s=%s was accepted" % (key, bad))
                self.assertEqual(st["stop"], "CONFIG")


if __name__ == "__main__":
    unittest.main()
