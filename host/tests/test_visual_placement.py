"""M4-5 first-layer verification through v2 UART and the real C mission."""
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

from host.ref.camera import body_to_pixel
from host.sim.kin.features import LandmarkFeatures, vision_configure
from host.sim.kin.rig import Rig
from host.tools.replay import replay
from host.tools.telemetry import frame_dict, parse_stream


TOP_MM = 63.0
INSPECT_MM = 250.0
SETTLE_MS = 80
SLOTS = ((288.05, 33.0), (292.05, 33.0), (296.05, 33.0))
CAMERA_ARM = dict(pivot_x_mm=79.05, pivot_y_mm=33.0, radius_mm=180.0, lateral_mm=0.0)


def run_drop(fault="", *, record=False, full_round=False, zone=1):
    config = vision_configure()
    model = {name: config["camera." + name] for name in ("fx", "fy", "cx", "cy", "k1", "k2")}
    model["mount"] = [config[f"camera.mount{i}"] for i in range(9)]
    config.update({
        "process_place.enabled": 1,
        "process_place.top_z_mm": TOP_MM,
        "process_place.inspect_lift_mm": INSPECT_MM,
        "process_place.tolerance_mm": 1.5,
        "process_place.settle_ms": SETTLE_MS,
        "process_place.frames": 3,
        "telemetry_level": 2,
        **{"camera_arm." + name: value for name, value in CAMERA_ARM.items()},
    })
    for i, (x, y) in enumerate(SLOTS, start=1):
        config[f"process_place.slot{i}_x_mm"] = x
        config[f"process_place.slot{i}_y_mm"] = y
    rig = Rig(configure=config, zone=zone)
    rig.features = LandmarkFeatures(rig)
    original = rig.detector.detect
    captures = []
    frames = bytearray()
    rig.telemetry_sink = frames.extend
    before_release_id = None
    inspect_since = None
    first_fresh_id = None
    verify_status = []
    total_placements = set()

    def inspect(r, st):
        if st["state"] == "READY":
            r.press_start()
        if st["stage"] == 2 and st["grip_stage"] == "VERIFY" and not st["transfer"][7]:
            verify_status.append((st["operation"], st["process"], st["cargo"], st["places"],
                                  st["holding"], st["may_hold"]))

    def detect(mode, frame, target_id=None, station=None):
        nonlocal before_release_id, inspect_since, first_fresh_id
        obs = original(mode, frame, target_id, station)
        if station != "PROCESS":
            return obs
        st = rig.status()
        transfer, _, _, color, slot, _, pick, carrier = st["transfer"]
        if not pick and not carrier and mode == "RING":
            before_release_id = obs["frame_id"]
        if mode != "COLOR" or st["grip_stage"] != "VERIFY" or pick or carrier:
            return obs
        total_placements.add(transfer)
        joints = rig.car.arm_feedback()["actual"]
        if abs(joints["lift_mm"] - INSPECT_MM) < 0.1 and inspect_since is None:
            inspect_since = st["now_ms"]
        if fault == "stale":
            self_id = before_release_id
            if self_id is None:
                raise AssertionError("fixture did not observe the ring before release")
            obs["frame_id"] = self_id
        if fault == "repeated":
            if inspect_since is None or st["now_ms"] - inspect_since <= SETTLE_MS + 40:
                obs.update(status="NOT_FOUND", stable=False, u_px=None, v_px=None, coord_frame="NONE")
                return obs
            first_fresh_id = first_fresh_id or obs["frame_id"]
            obs["frame_id"] = first_fresh_id
        if fault == "missing":
            obs.update(status="NOT_FOUND", stable=False, u_px=None, v_px=None, coord_frame="NONE")
            return obs
        if fault == "wrong-color":
            obs["target_id"] = color % 6 + 1
        if fault == "unstable":
            obs["stable"] = False
        observed_slot = slot % 3 + 1 if fault == "wrong-slot" else slot
        bx, by = SLOTS[observed_slot - 1]
        dx, dy, dd = st["base_target"]
        px, py, theta = st["pose"]
        heading = math.radians(dd)
        x_world = dx + math.cos(heading) * bx - math.sin(heading) * by
        y_world = dy + math.sin(heading) * bx + math.cos(heading) * by
        x, y = x_world - px, y_world - py
        body = (math.cos(theta) * x + math.sin(theta) * y, -math.sin(theta) * x + math.cos(theta) * y)
        view = dict(theta_rad=math.radians(joints["yaw_deg"]), height_mm=joints["lift_mm"])
        u, v, inside = body_to_pixel(model, CAMERA_ARM, view, *body, TOP_MM)
        if not inside:
            raise AssertionError("fixture slot outside the inspection camera")
        captures.append((st["now_ms"], obs["frame_id"], transfer,
                         joints["lift_mm"], observed_slot, obs["target_id"]))
        obs.update(u_px=u, v_px=v)
        return obs

    rig.detector.detect = detect
    rig.on_tick = inspect
    if not full_round:
        rig.stop_when = lambda st: st["places"] == 1
    status = rig.run(max_iterations=7200 if full_round else 3400)
    decoded, errors = parse_stream(bytes(frames))
    if errors:
        raise AssertionError(errors[:3])
    commands = {}
    confirmations = []
    for frame in decoded:
        if frame.type == "E":
            fields = frame_dict(frame)
            if fields["flags"] & 2:
                confirmations.append(fields)
        elif frame.type == "C":
            fields = frame_dict(frame)
            commands.setdefault(fields["id"], fields)
    result = dict(status=status, counts=rig.counts(), captures=captures, during=verify_status,
                  commands=list(commands.values()), confirmations=confirmations,
                  transfers=total_placements)
    if record:
        with TemporaryDirectory() as scratch:
            path = Path(scratch) / "placement.tlm"
            path.write_bytes(frames)
            path.with_name(path.name + ".json").write_text(json.dumps({"configure": config}),
                                                           encoding="utf-8")
            result["replay"] = replay(path)
    return result


class VisualPlacementTests(unittest.TestCase):
    def test_drop_then_inspect_and_commit_once_after_three_new_frames(self):
        result = run_drop(record=True)
        status = result["status"]
        self.assertEqual(status["places"], 1, status)
        self.assertEqual(status["process"], [0, 5, 0])
        self.assertEqual(status["cargo"], [0, 2, 1])
        self.assertTrue(result["during"])
        self.assertTrue(all(operation == 1 and process == [0, 0, 0] and cargo == [0, 2, 1] and
                            places == 0 and holding and may_hold
                            for operation, process, cargo, places, holding, may_hold in result["during"]))
        transfer = min(result["transfers"])
        inspection = next(c for c in result["commands"] if c["axes"] == 2 and c["lift"] == INSPECT_MM)
        confirmation = next(c for c in result["confirmations"] if c["checked_transfer"] == transfer)
        self.assertLess(inspection["step"], confirmation["step"])
        captured = [frame for _, frame, _, lift, _, _ in result["captures"] if lift == INSPECT_MM]
        self.assertIn(confirmation["target_frame_id"], captured)
        self.assertGreaterEqual(len({frame for frame in captured
                                     if frame <= confirmation["target_frame_id"]}), 3)
        self.assertEqual(sum(c["checked_transfer"] == transfer for c in result["confirmations"]), 1)
        self.assertTrue(result["replay"]["consistent"], result["replay"])

    def test_old_duplicate_wrong_and_absent_evidence_cannot_score(self):
        for fault in ("stale", "repeated", "wrong-color", "wrong-slot", "missing", "unstable"):
            with self.subTest(fault=fault):
                result = run_drop(fault)
                status = result["status"]
                self.assertEqual((status["state"], status["mission_fault"], status["grip_fault"]),
                                 ("FAULT", "TOOL", "TIMEOUT"), status)
                self.assertEqual(status["places"], 0)
                self.assertEqual(status["process"], [0, 0, 0])
                self.assertEqual(status["cargo"], [0, 2, 1])
                self.assertTrue(status["may_hold"])
                self.assertTrue(status["holding"])
                self.assertEqual(status["operation"], 1)
                self.assertEqual(result["counts"], (4, 4))  # The plant released; the scored ledger waits.
                self.assertTrue(result["during"])
                self.assertTrue(result["transfers"])
                self.assertFalse(any(c["checked_transfer"] in result["transfers"]
                                     for c in result["confirmations"]))

    def test_process_placements_verify_on_both_full_routes(self):
        for zone in (1, 2):
            with self.subTest(zone=zone):
                result = run_drop(full_round=True, zone=zone)
                status = result["status"]
                self.assertEqual(status["state"], "DONE", status)
                self.assertEqual((status["picks"], status["places"]), (12, 12))
                self.assertEqual(result["counts"], (24, 24))
                self.assertEqual(len(result["transfers"]), 6)
                self.assertTrue(result["transfers"] <= {e["checked_transfer"]
                                                        for e in result["confirmations"]})


if __name__ == "__main__":
    unittest.main()
