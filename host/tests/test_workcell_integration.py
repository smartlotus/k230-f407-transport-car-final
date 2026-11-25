"""Exercise raw grasp and process confirmation together in the same car round."""

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from host.ref.arm_kin import tcp
from host.ref.camera import body_to_pixel
from host.sim.kin.features import LandmarkFeatures, vision_configure
from host.sim.kin.rig import Rig
from host.tests.test_visual_pickup import CAMERA_ARM, GEOM, GRASP_MM, LIFT_MM
from host.tests.test_visual_pickup import TOP_MM as RAW_TOP_MM
from host.tests.test_visual_placement import INSPECT_MM, SLOTS
from host.tests.test_visual_placement import TOP_MM as PROCESS_TOP_MM
from host.tools.replay import replay
from host.tools.telemetry import frame_dict, parse_stream


class WorkcellIntegrationTests(unittest.TestCase):
    def test_two_rounds_with_both_vision_gates_and_exact_replay(self):
        for zone, task in ((1, "521+231+125+312"), (2, "152+312+215+123")):
            with self.subTest(zone=zone):
                self.run_round(zone, task)

    def run_round(self, zone, task):
        config = vision_configure()
        model = {key: config["camera." + key] for key in ("fx", "fy", "cx", "cy", "k1", "k2")}
        model["mount"] = [config[f"camera.mount{i}"] for i in range(9)]
        config.update({
            "raw_pickup.enabled": 1, "raw_pickup.top_z_mm": RAW_TOP_MM,
            "raw_pickup.grasp_z_mm": GRASP_MM, "raw_pickup.settle_ms": 80,
            "raw_pickup.clamp_tol_mm": 2,
            "process_place.enabled": 1, "process_place.top_z_mm": PROCESS_TOP_MM,
            "process_place.inspect_lift_mm": INSPECT_MM, "process_place.settle_ms": 80,
            "process_place.tolerance_mm": 1.5, "process_place.frames": 3,
            "telemetry_level": 2,
            **{"arm_geom." + name: value for name, value in GEOM.items()},
            **{"camera_arm." + name: value for name, value in CAMERA_ARM.items()},
        })
        for i, (x, y) in enumerate(SLOTS, 1):
            config[f"process_place.slot{i}_x_mm"] = x
            config[f"process_place.slot{i}_y_mm"] = y
        rig = Rig(zone=zone, task=task, configure=config)
        rig.features = LandmarkFeatures(rig)
        original_detect = rig.detector.detect
        record = bytearray()
        inspected = set()

        def detect(mode, frame, target_id=None, station=None):
            obs = original_detect(mode, frame, target_id, station)
            if mode != "COLOR":
                return obs
            status = rig.status()
            transfer, _, _, _, slot, _, pick, carrier = status["transfer"]
            if station == "RAW":
                point = tcp(GEOM, math.radians(-85), 18.0)
                plane = RAW_TOP_MM
            elif station == "PROCESS" and status["grip_stage"] == "VERIFY" and not pick and not carrier:
                inspected.add(transfer)
                x, y = SLOTS[slot - 1]
                dx, dy, dock_yaw = status["base_target"]
                px, py, yaw = status["pose"]
                dock_yaw = math.radians(dock_yaw)
                dx += x * math.cos(dock_yaw) - y * math.sin(dock_yaw) - px
                dy += x * math.sin(dock_yaw) + y * math.cos(dock_yaw) - py
                point = (math.cos(yaw) * dx + math.sin(yaw) * dy,
                         -math.sin(yaw) * dx + math.cos(yaw) * dy)
                plane = PROCESS_TOP_MM
            else:
                return obs
            actual = rig.car.arm_feedback()["actual"]
            view = dict(theta_rad=math.radians(actual["yaw_deg"]), height_mm=actual["lift_mm"])
            u, v, inside = body_to_pixel(model, CAMERA_ARM, view, *point, plane)
            self.assertTrue(inside)
            obs.update(u_px=u, v_px=v)
            return obs

        def press(rig, status):
            if status["state"] == "READY":
                rig.press_start()

        rig.detector.detect = detect
        rig.on_tick = press
        rig.telemetry_sink = record.extend
        status = rig.run(max_iterations=7400)
        self.assertEqual(status["state"], "DONE", status)
        self.assertEqual((status["picks"], status["places"]), (12, 12))
        self.assertEqual(rig.counts(), (24, 24))
        frames, errors = parse_stream(bytes(record))
        self.assertFalse(errors)
        lowers = {c["id"] for c in (frame_dict(f) for f in frames if f.type == "C")
                  if c["axes"] == 2 and abs(c["lift"] - LIFT_MM) < 0.1}
        self.assertEqual(len(lowers), 6)
        confirmations = {e["checked_transfer"] for e in (frame_dict(f) for f in frames if f.type == "E")
                         if e["flags"] & 2 and e["target_frame_id"] and e["checked_transfer"] in inspected}
        self.assertEqual(len(inspected), 6)
        self.assertEqual(confirmations, inspected)
        with TemporaryDirectory() as scratch:
            path = Path(scratch) / "combined.tlm"
            path.write_bytes(record)
            path.with_suffix(".tlm.json").write_text(json.dumps({"configure": config}), encoding="utf-8")
            report = replay(path)
        self.assertTrue(report["consistent"], report)
        print(f"zone {zone}: elapsed={status['elapsed_ms']} ms, steps={report['steps']}, SHA256={report['sha256']}")


if __name__ == "__main__":
    unittest.main()
