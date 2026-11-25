"""Opt-in workcell projection and grasp through the real K230/F407 wire path."""

import json
import math
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
for entry in (str(ROOT), str(ROOT / "k230")):
    if entry not in sys.path:
        sys.path.insert(0, entry)

from host.ref.arm_kin import tcp
from host.ref.camera import body_to_pixel
from host.sim.kin.features import LandmarkFeatures, vision_configure
from host.sim.kin.rig import Rig, TASK
from host.tools.replay import replay
from host.tools.telemetry import frame_dict, parse_stream

TOP_MM = 175.0
GRASP_MM = 145.0
LIFT_MM = GRASP_MM + 100.0
GEOM = dict(pivot_x_mm=79.05, pivot_y_mm=33.0, r_cam_mm=180.0,
            tcp_out_mm=0.0, tcp_lat_mm=0.0)
CAMERA_ARM = dict(pivot_x_mm=79.05, pivot_y_mm=33.0, radius_mm=180.0, lateral_mm=0.0)


def run_pickup(fault="", record=False, *, full_round=False, zone=1, task=TASK, retry=False):
    config = vision_configure()
    model = {name: config["camera." + name] for name in ("fx", "fy", "cx", "cy", "k1", "k2")}
    model["mount"] = [config[f"camera.mount{i}"] for i in range(9)]
    config.update({
        "raw_pickup.enabled": 1,
        "raw_pickup.top_z_mm": TOP_MM,
        "raw_pickup.grasp_z_mm": GRASP_MM,
        "raw_pickup.settle_ms": 80,
        "launch.start_fix_required": 0,
        "telemetry_level": 2,
        **{"arm_geom." + key: value for key, value in GEOM.items()},
        **{"camera_arm." + key: value for key, value in CAMERA_ARM.items()},
    })
    if retry:
        config.update({"raw_pickup.clamp_tol_mm": 2, "raw_pickup.close_reaim_limit_mm": 4})
    physical_fault = fault if fault in ("no-contact", "slip") else ""
    rig = Rig(fault=physical_fault, configure=config, zone=zone, task=task)
    rig.features = LandmarkFeatures(rig)
    original = rig.detector.detect
    frames = bytearray()
    rig.telemetry_sink = frames.extend
    admitted_frame = None
    first_aim_id = None

    def inspect(r, st):
        if st["state"] == "READY":
            r.press_start()

    def detect(mode, frame, target_id=None, station=None):
        nonlocal admitted_frame, first_aim_id
        obs = original(mode, frame, target_id, station)
        if mode != "COLOR" or station != "RAW":
            return obs
        st = rig.status()
        fb = rig.car.arm_feedback()
        joints = fb["actual"]
        # The material target moves once after the initial aim has started.
        if st["grip_stage"] == "AIM" and abs(joints["slide_mm"] - 18.0) < 0.2:
            first_aim_id = fb["applied_id"]
        if admitted_frame is None:
            admitted_frame = frame["frame_id"]
        if fault == "repeated" and first_aim_id is not None:
            obs["frame_id"] = admitted_frame
        yaw, slide = (-85.0, 23.0) if first_aim_id is not None else (-90.0, 18.0)
        if fault == "loss-after-lower" and st["grip_stage"] == "CLAMP":
            obs.update(status="NOT_FOUND", stable=False, u_px=None, v_px=None,
                       coord_frame="NONE", reason="OCCLUDED")
            return obs
        if st["grip_stage"] == "CLAMP":
            if fault == "contradiction-after-lower":
                yaw, slide = -80.0, 25.0
            elif fault == "small-close-shift":
                slide += 3.0
            elif fault == "persistent-close-conflict":
                slide = joints["slide_mm"] + 3.0
        if fault == "unreachable":
            slide = 75.0
        target = tcp(GEOM, math.radians(yaw), slide)
        view = dict(theta_rad=math.radians(joints["yaw_deg"]), height_mm=joints["lift_mm"])
        u, v, inside = body_to_pixel(model, CAMERA_ARM, view, *target, TOP_MM)
        if not inside:
            raise AssertionError("fixture target outside the arm camera")
        obs.update(u_px=u, v_px=v)
        return obs

    rig.detector.detect = detect
    rig.on_tick = inspect
    if not full_round:
        rig.stop_when = lambda st: st["picks"] == 1
    status = rig.run(max_iterations=7000 if full_round else 2200)
    decoded, errors = parse_stream(bytes(frames))
    if errors:
        raise AssertionError(errors[:3])
    commands = {}
    evidence = {}
    for frame in decoded:
        if frame.type == "E":
            e = frame_dict(frame)
            evidence[e["step"]] = e
        if frame.type == "C":
            c = frame_dict(frame)
            commands.setdefault(c["id"], c)
    arm_feedback = [frame_dict(f) for f in decoded if f.type == "A"]
    result = dict(status=status, counts=rig.counts(), commands=list(commands.values()),
                  evidence=evidence, arm_feedback=arm_feedback)
    if record:
        with TemporaryDirectory() as scratch:
            path = Path(scratch) / "pickup.tlm"
            path.write_bytes(frames)
            path.with_name(path.name + ".json").write_text(json.dumps({"configure": config}),
                                                           encoding="utf-8")
            result["replay"] = replay(path)
    return result


class VisualPickupTests(unittest.TestCase):
    def test_target_motion_reaims_then_grasps_and_replays(self):
        result = run_pickup(record=True)
        self.assertEqual(result["status"]["picks"], 1, result["status"])
        # The public score counts the pickup after deposit into the carrier.
        self.assertEqual(result["counts"], (1, 1))
        commands = result["commands"]
        aims = [c for c in commands if c["axes"] == 5]
        self.assertGreaterEqual(len(aims), 3)
        self.assertAlmostEqual(aims[0]["yaw"], -90, delta=0.05)
        self.assertAlmostEqual(aims[1]["yaw"], -85, delta=0.05)
        self.assertNotEqual(aims[0]["id"], aims[1]["id"])
        lower = next(c for c in commands if c["axes"] == 2 and abs(c["lift"] - LIFT_MM) < 0.1)
        clamp = next(c for c in commands if c["close"])
        opened = next(c for c in commands if c["axes"] == 8 and not c["close"])
        for previous, command in ((opened, lower), (lower, clamp)):
            self.assertTrue(result["evidence"][command["step"]]["flags"] & 1)
            ids = {e["alignment_frame_id"] for step, e in result["evidence"].items()
                   if previous["step"] < step <= command["step"] and e["alignment_frame_id"]}
            self.assertGreaterEqual(len(ids), 3)
        proof = next(c for c in commands if c["axes"] == 2 and LIFT_MM < c["lift"] < 300)
        self.assertLess(lower["step"], clamp["step"])
        self.assertLess(clamp["step"], proof["step"])
        self.assertTrue(result["replay"]["consistent"], result["replay"])

    def test_repeated_or_unreachable_target_cannot_lower(self):
        for fault in ("repeated", "unreachable"):
            with self.subTest(fault=fault):
                result = run_pickup(fault)
                self.assertEqual(result["status"]["state"], "FAULT", result["status"])
                self.assertEqual(result["status"]["stage"], 1, result["status"])
                expected = "TIMEOUT" if fault == "unreachable" else "TOOL"
                self.assertEqual(result["status"]["mission_fault"], expected, result["status"])
                self.assertEqual(result["counts"], (0, 0))
                self.assertFalse(any(c["close"] or c["axes"] == 2 and c["lift"] < 300
                                     for c in result["commands"]))

    def test_view_loss_or_disagreement_after_lower_cannot_clamp(self):
        for fault in ("loss-after-lower", "contradiction-after-lower"):
            with self.subTest(fault=fault):
                result = run_pickup(fault)
                self.assertEqual(result["status"]["state"], "FAULT", result["status"])
                self.assertEqual(result["counts"], (0, 0))
                self.assertTrue(any(c["axes"] == 2 and abs(c["lift"] - LIFT_MM) < 0.1
                                    for c in result["commands"]))
                self.assertFalse(any(c["close"] for c in result["commands"]))

    def test_small_close_disagreement_lifts_before_reaiming_and_replays(self):
        result = run_pickup("small-close-shift", record=True, retry=True)
        self.assertEqual(result["counts"], (1, 1), result["status"])
        commands = result["commands"]
        lower1, lower2 = [c for c in commands if c["axes"] == 2 and abs(c["lift"] - LIFT_MM) < 0.1]
        retry_actions = [c for c in commands if lower1["step"] < c["step"] < lower2["step"]]
        self.assertEqual([c["axes"] for c in retry_actions], [2, 5])
        lift, aim = retry_actions
        self.assertGreater(lift["lift"], LIFT_MM + 100)
        ack = next(a for a in reversed(result["arm_feedback"]) if a["step"] <= aim["step"])
        self.assertEqual(ack["applied_id"], lift["id"])
        self.assertAlmostEqual(ack["lift"], lift["lift"], delta=0.05)
        self.assertFalse(ack["flags"] & 2)
        self.assertAlmostEqual(retry_actions[1]["slide"], 24.5, delta=0.05)
        clamp = next(c for c in commands if c["close"])
        for previous, command in ((retry_actions[1], lower2), (lower2, clamp)):
            self.assertTrue(result["evidence"][command["step"]]["flags"] & 1)
            votes = {e["alignment_frame_id"] for step, e in result["evidence"].items()
                     if previous["step"] < step <= command["step"] and e["alignment_frame_id"]}
            self.assertGreaterEqual(len(votes), 3)
        self.assertTrue(result["replay"]["consistent"], result["replay"])

    def test_close_retry_cannot_bypass_interlocks(self):
        for fault, retry, descents in (("small-close-shift", False, 1),
                                       ("contradiction-after-lower", True, 1),
                                       ("persistent-close-conflict", True, 2)):
            with self.subTest(fault=fault, retry=retry):
                result = run_pickup(fault, retry=retry)
                self.assertEqual(result["status"]["grip_fault"], "INTERLOCK", result["status"])
                self.assertEqual(result["counts"], (0, 0))
                lowers = [c for c in result["commands"] if c["axes"] == 2 and abs(c["lift"] - LIFT_MM) < 0.1]
                self.assertEqual(len(lowers), descents)
                self.assertFalse(any(c["close"] for c in result["commands"]))

    def test_no_load_or_failed_proof_does_not_score(self):
        for fault, expected in (("no-contact", "NO_CONTACT"), ("slip", "LOAD_LOST")):
            with self.subTest(fault=fault):
                result = run_pickup(fault)
                self.assertEqual(result["status"]["grip_fault"], expected, result["status"])
                self.assertEqual(result["status"]["picks"], 0)
                self.assertEqual(result["counts"], (0, 0))

    def test_all_six_raw_pickups_in_each_host_round(self):
        for zone, task in ((1, TASK), (2, "152+312+215+123")):
            with self.subTest(zone=zone, task=task):
                result = run_pickup(full_round=True, zone=zone, task=task)
                status = result["status"]
                self.assertEqual(status["state"], "DONE", status)
                self.assertEqual((status["picks"], status["places"]), (12, 12))
                self.assertEqual(result["counts"], (24, 24))
                lowers = [c for c in result["commands"]
                          if c["axes"] == 2 and abs(c["lift"] - LIFT_MM) < 0.1]
                self.assertEqual(len(lowers), 6)
                self.assertEqual(len({result["evidence"][c["step"]]["checked_transfer"]
                                      for c in lowers}), 6)


if __name__ == "__main__":
    unittest.main()
