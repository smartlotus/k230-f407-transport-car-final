"""calib_odometry.py end-to-end in the kin rig: inject plant/IMU errors,
record drills at level 2, fit through the real core, check recovery."""
import json
import math
import random
import shutil
import tempfile
import unittest
from pathlib import Path

from host.sim.kin.rig import Rig
from host.sim.kin.sensors import ImuModel
from host.tools.calib_odometry import calibrate, CalibError, main
from host.tools.telemetry_recorder import TelemetryRecorder

PLANT = {"radius_scale": [1.012] * 4, "lateral_eff": 0.93,
         "half_span_scale": 1.02}
IMU_SCALE = 0.99


def record_drill(directory, name, drill, plant_kwargs=None, imu=None,
                 configure=None, tick_fn=None):
    """Run one drill at telemetry level 2, return (tlm path, truth pose)."""
    cfg = {"drill": drill, "telemetry_level": 2}
    cfg.update(configure or {})
    rig = Rig(configure=cfg, plant_kwargs=plant_kwargs or {}, imu=imu)
    rig.plant.reset_pose(0.0, 0.0, 0.0)
    rec = TelemetryRecorder(directory / name, meta={
        "source": "host", "configure": dict(cfg)})
    rig.telemetry_sink = rec.feed

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
        if tick_fn:
            tick_fn(r, st)
    rig.on_tick = press
    st = rig.run()
    rec.finish()
    return directory / name, rig.truth(), st


def runs_json(directory, entries):
    path = Path(directory) / "runs.json"
    path.write_text(json.dumps({"runs": entries}))
    return str(path)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class CalibOdometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = Path(tempfile.mkdtemp(prefix="calib-odom-"))
        cls.records = {}
        for rep in ("a", "b"):
            for d in range(1, 8):
                name = "drill%d-%s.tlm" % (d, rep)
                path, truth, st = record_drill(
                    cls.dir, name, d, plant_kwargs=PLANT,
                    imu=ImuModel(random.Random(d), scale=IMU_SCALE))
                cls.records[name] = (truth, st)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir, ignore_errors=True)

    def _full_runs(self, noise=None):
        entries = []
        for name, (truth, st) in sorted(self.records.items()):
            m = {"x_mm": truth[0], "y_mm": truth[1], "yaw_deg": truth[2]}
            if noise:
                m["x_mm"] += noise.uniform(-1.0, 1.0)
                m["y_mm"] += noise.uniform(-1.0, 1.0)
                m["yaw_deg"] += noise.uniform(-0.3, 0.3)
            entries.append({"tlm": name, "measured": m})
        return runs_json(self.dir, entries)

    def test_recovers_injected_errors(self):
        report = calibrate(self._full_runs())
        est = report["estimated"]
        # radius scale 1.012 within 0.1%: factor on the 34 mm wheel.
        self.assertAlmostEqual(est["radius_scale"]["factor"], 1.012, delta=0.001)
        self.assertAlmostEqual(est["lateral_scale"]["factor"], 0.93,
                               delta=0.003)
        self.assertAlmostEqual(est["gyro_scale"]["factor"], 1.0 / IMU_SCALE,
                               delta=0.001)
        hs = est.get("half_span_scale")
        ne = {n["parameter"]: n["reason"] for n in report["not_estimated"]}
        if hs is not None:
            self.assertAlmostEqual(hs["factor"], 1.02, delta=0.005)
        else:
            self.assertIn("half_span_scale", ne)
        print("fit:", {k: round(v["factor"], 5) for k, v in est.items()},
              "not_estimated:", ne)
        print("rms %.3f -> %.3f" % (report["rms_before"], report["rms_after"]))

    def test_recovers_with_tape_noise(self):
        report = calibrate(self._full_runs(noise=random.Random(7)))
        est = report["estimated"]
        self.assertAlmostEqual(est["radius_scale"]["factor"], 1.012, delta=0.003)
        self.assertAlmostEqual(est["lateral_scale"]["factor"], 0.93,
                               delta=0.006)
        self.assertAlmostEqual(est["gyro_scale"]["factor"], 1.0 / IMU_SCALE,
                               delta=0.003)

    def test_patch_closes_drills(self):
        report = calibrate(self._full_runs())
        pw = report["patch"]["vehicle"]["wheels"]
        cfg = {"wheels.radius_mm": pw["radius_mm"]["value"],
               "wheels.lateral_scale": pw["lateral_scale"]["value"],
               "localizer.gyro_scale":
                   report["patch"]["vehicle"]["imu"]["gyro_scale"]["value"]}
        for drill in (6, 7):
            before = self._closure(drill, {})
            after = self._closure(drill, cfg)
            print("drill %d closure %.2f mm/%.3f deg -> %.2f mm/%.3f deg"
                  % (drill, before[0], before[1], after[0], after[1]))
            self.assertLess(after[0], 3.0)
            self.assertLess(after[1], 0.3)

    def _closure(self, drill, configure):
        cfg = {"drill": drill}
        cfg.update(configure)
        rig = Rig(configure=cfg, plant_kwargs=PLANT,
                  imu=ImuModel(random.Random(drill), scale=IMU_SCALE))
        rig.plant.reset_pose(0.0, 0.0, 0.0)

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
        rig.on_tick = press
        rig.run()
        believed = rig.car.status()["pose"]
        truth = rig.truth()
        return (math.hypot(believed[0] - truth[0], believed[1] - truth[1]),
                abs(wrap_deg(math.degrees(believed[2]) - truth[2])))

    def test_drill1_only_lateral_and_gyro_not_estimated(self):
        name = "drill1-a.tlm"
        truth = self.records[name][0]
        rj = runs_json(self.dir, [{"tlm": name, "measured": {
            "x_mm": truth[0], "y_mm": truth[1], "yaw_deg": truth[2]}}])
        report = calibrate(rj)
        ne = {n["parameter"] for n in report["not_estimated"]}
        self.assertIn("lateral_scale", ne)
        self.assertIn("gyro_scale", ne)
        self.assertIn("half_span_scale", ne)
        self.assertIn("radius_scale", report["estimated"])

    def test_bad_records_exit_2(self):
        tmp = Path(tempfile.mkdtemp(prefix="calib-odom-bad-"))
        try:
            meas = {"x_mm": 0.0, "y_mm": 0.0, "yaw_deg": 0.0}
            # corrupt bytes
            bad = tmp / "corrupt.tlm"
            bad.write_bytes(b"\x00\xff garbage not a tlm \xde\xad")
            rj = runs_json(tmp, [{"tlm": "corrupt.tlm", "measured": meas}])
            self.assertEqual(main([rj]), 2)
            # level-1 record
            lvl1, _t, _s = record_drill(tmp, "lvl1.tlm", 1,
                                        configure={"telemetry_level": 1})
            rj = runs_json(tmp, [{"tlm": "lvl1.tlm", "measured": meas}])
            self.assertEqual(main([rj]), 2)
            # drill that never reaches DONE (estop held)
            def stop(r, st):
                if st["now_ms"] > 2000:
                    r.buttons["estop"] = 1
            fail, _t, _s = record_drill(tmp, "fault.tlm", 1, tick_fn=stop)
            rj = runs_json(tmp, [{"tlm": "fault.tlm", "measured": meas}])
            self.assertEqual(main([rj]), 2)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
