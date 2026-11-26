"""Process retrieval acquisition heights: ring fallback plus the pick ladder.

Each test drives the kin rig (CarHost + Plant + RadarPeer + real K230 runtime)
with process_pick enabled and synthetic COLOR observations whose visibility is
keyed to the arm's actual lift height, then asserts on the lift-only arm
commands (telemetry C frames, axes==GRIP_LIFT) and the mission state.
"""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for entry in (str(ROOT), str(ROOT / "k230")):
    if entry not in sys.path:
        sys.path.insert(0, entry)

from host.ref.camera import body_to_pixel
from host.sim.kin.features import LandmarkFeatures, vision_configure
from host.sim.kin.rig import Rig
from host.tools.telemetry import frame_dict, parse_stream

TOP_MM = 63.0
INSPECT_MM = 250.0
SETTLE_MS = 80
RETRY_MS = 900
PICK_LIFT_MM = 160.0
SLOTS = ((266.05, 35.0), (278.05, 35.0), (290.05, 35.0))
TRAVEL_MM = 400.0
SURVEY_MM = 290.0
AIM_VIEW_MM = 185.0
LADDER = (350.0, 185.0, 235.0)
GEOM = dict(pivot_x_mm=79.05, pivot_y_mm=33.0, r_cam_mm=180.0,
            tcp_out_mm=0.0, tcp_lat_mm=0.0, tcp_below_mm=100.0)
CAMERA_ARM = dict(pivot_x_mm=79.05, pivot_y_mm=33.0, radius_mm=180.0, lateral_mm=0.0)
BUF_TOP_MM = 63.0
BUF_RING_MM = 3.0
BUF_SLOTS = ((264.05, 35.0), (278.05, 35.0), (292.05, 35.0))
BUF_SUPPORT_MM = 300.0


def base_config():
    config = vision_configure()
    model = {name: config["camera." + name] for name in ("fx", "fy", "cx", "cy", "k1", "k2")}
    model["mount"] = [config[f"camera.mount{i}"] for i in range(9)]
    config.update({
        "process_place.enabled": 1,
        "process_place.top_z_mm": TOP_MM,
        "process_place.inspect_lift_mm": INSPECT_MM,
        "process_place.tolerance_mm": 3.0,
        "process_place.settle_ms": SETTLE_MS,
        "process_place.frames": 3,
        "process_place.pick_lift_mm": PICK_LIFT_MM,
        "process_place.pick_clamp_mm": 2.4,
        "process_place.pick_aim_mm": 3.0,
        "process_place.pick_reaim_mm": 4.0,
        "process_place.slot1_survey_mm": SURVEY_MM,
        "process_place.slot2_survey_mm": SURVEY_MM,
        "process_place.slot3_survey_mm": SURVEY_MM,
        "process_place.view_retry_ms": RETRY_MS,
        "process_place.ladder1_mm": LADDER[0],
        "process_place.ladder2_mm": LADDER[1],
        "process_place.ladder3_mm": LADDER[2],
        "telemetry_level": 2,
        "launch.start_fix_required": 0,
        **{"arm_geom." + name: value for name, value in GEOM.items()},
        **{"camera_arm." + name: value for name, value in CAMERA_ARM.items()},
    })
    for i, (x, y) in enumerate(SLOTS, start=1):
        config[f"process_place.slot{i}_x_mm"] = x
        config[f"process_place.slot{i}_y_mm"] = y
        config[f"process_place.slot{i}_aim_view_mm"] = AIM_VIEW_MM
    return config, model


def buffer_config(config):
    config.update({
        "buffer_place.enabled": 1,
        "buffer_place.ring_aim": 1,
        "buffer_place.ring_z_mm": BUF_RING_MM,
        "buffer_place.top_z_mm": BUF_TOP_MM,
        "buffer_place.release_lift_mm": 110.0,
        "buffer_place.inspect_lift_mm": INSPECT_MM,
        "buffer_place.support_survey_mm": BUF_SUPPORT_MM,
        "buffer_place.view_retry_ms": RETRY_MS,
        "buffer_place.tolerance_mm": 6.0,
        "buffer_place.settle_ms": SETTLE_MS,
        "buffer_place.frames": 3,
    })
    for i, (x, y) in enumerate(BUF_SLOTS, start=1):
        config[f"buffer_place.slot{i}_x_mm"] = x
        config[f"buffer_place.slot{i}_y_mm"] = y


def run_round(visible, *, buffer=None, max_iterations=24000, stop=None):
    """visible(transfer_id, lift_mm, station, pick, layer) -> bool: target in view."""
    config, model = base_config()
    if buffer:
        buffer_config(config)
    rig = Rig(configure=config, zone=1)
    rig.features = LandmarkFeatures(rig)
    original = rig.detector.detect
    frames = bytearray()
    rig.telemetry_sink = frames.extend
    applied = []          # (now_ms, applied_id) transitions
    pick_meta = {}        # pick transfer id -> (slot, base_target, pose)
    arm_hist = []         # (now_ms, applied_id, moving, lift_mm)
    windows = {}          # transfer id -> [first_ms, last_ms]
    mission_hist = []     # (now_ms, mission state)
    last = [0]

    def inspect(r, st):
        if st["state"] == "READY":
            r.press_start()
        mission_hist.append((st["now_ms"], st["mission"]))
        tr = st["transfer"]
        if tr and tr[0]:
            span = windows.setdefault(tr[0], [st["now_ms"], st["now_ms"]])
            span[1] = st["now_ms"]
        fb = r.car.arm_feedback()
        if fb is None:
            return
        aid = fb["applied_id"]
        arm_hist.append((st["now_ms"], aid, fb["moving"], fb["actual"]["lift_mm"]))
        if aid != last[0]:
            applied.append((st["now_ms"], aid))
            last[0] = aid

    def slot_point(st, station, slot):
        x, y = (SLOTS if station == "PROCESS" else BUF_SLOTS)[slot - 1]
        dx, dy, dd = st["base_target"]
        px, py, theta = st["pose"]
        heading = math.radians(dd)
        wx = dx + math.cos(heading) * x - math.sin(heading) * y
        wy = dy + math.sin(heading) * x + math.cos(heading) * y
        bx, by = wx - px, wy - py
        return (math.cos(theta) * bx + math.sin(theta) * by,
                -math.sin(theta) * bx + math.cos(theta) * by)

    def not_found(obs):
        obs.update(status="NOT_FOUND", stable=False, u_px=None, v_px=None,
                   coord_frame="NONE", reason="OCCLUDED")
        return obs

    def detect(mode, frame, target_id=None, station=None):
        obs = original(mode, frame, target_id, station)
        st = rig.status()
        if mode not in ("COLOR", "RING") or station not in ("PROCESS", "BUFFER"):
            return obs
        if not st["transfer"] or not st["transfer"][0]:
            return obs
        transfer, _, _, color, slot, layer, pick, carrier = st["transfer"]
        if carrier:
            return obs
        joints = rig.car.arm_feedback()["actual"]
        if pick:
            # process retrieval: visibility keyed to the arm's lift height
            if station != "PROCESS" or mode != "COLOR" or not slot:
                return obs
            pick_meta.setdefault(transfer, (slot, list(st["base_target"]), list(st["pose"])))
            if not visible(transfer, joints["lift_mm"], station, pick, layer):
                return not_found(obs)
            point, plane = slot_point(st, "PROCESS", slot), TOP_MM
        else:
            # placements: TARGET aiming is a RING view at the ring plane,
            # VERIFY is a COLOR view at the placed top face
            if mode == "RING":
                stage_ok = st["mission"] == "TARGET"
                plane = BUF_RING_MM if station == "BUFFER" else TOP_MM
            else:
                stage_ok = st["grip_stage"] == "VERIFY"
                plane = BUF_TOP_MM if station == "BUFFER" else TOP_MM
            if not stage_ok or not slot:
                return obs
            if station == "BUFFER" and layer == 2 and \
                    not visible(transfer, joints["lift_mm"], station, pick, layer):
                return not_found(obs)
            point = slot_point(st, station, slot)
        view = dict(theta_rad=math.radians(joints["yaw_deg"]), height_mm=joints["lift_mm"])
        u, v, inside = body_to_pixel(model, CAMERA_ARM, view, *point, plane)
        if not inside:
            raise AssertionError("fixture slot outside the arm camera")
        obs.update(u_px=u, v_px=v)
        return obs

    rig.detector.detect = detect
    rig.on_tick = inspect
    if stop is not None:
        rig.stop_when = stop
    status = rig.run(max_iterations=max_iterations)
    decoded, errors = parse_stream(bytes(frames))
    if errors:
        raise AssertionError(errors[:3])
    commands = {}  # id -> fields
    for frame in decoded:
        if frame.type == "C":
            fields = frame_dict(frame)
            commands[fields["id"]] = fields
        elif frame.type == "A":
            fields = frame_dict(frame)
            pass
    # settle times: applied transition -> first I-ish tick where arm is still at
    # the commanded lift is approximated from the feedback sampling above.
    lift_cmds = {cid: c for cid, c in commands.items() if c["axes"] == 2}
    return dict(status=status, rig=rig, commands=commands, lift_cmds=lift_cmds,
                applied=applied, pick_meta=pick_meta, arm_hist=arm_hist,
                windows=windows, mission_hist=mission_hist)


PICK_LIFT_BAND_MM = 215.0    # below this the occluded pick becomes visible


def survey_cmds(result, transfer=None, heights=(SURVEY_MM,) + LADDER):
    """(command_ms, lift_mm) of lift-only commands at survey/ladder heights
    while the given transfer is in its TARGET stage."""
    out = []
    for _, c in sorted(result["lift_cmds"].items()):
        ms = c["step"] * 10
        if c["lift"] not in heights:
            continue
        if transfer is not None:
            lo, hi = result["windows"].get(transfer, (0, -1))
            if not (lo <= ms <= hi):
                continue
        mission = next((m for t, m in reversed(result["mission_hist"]) if t <= ms), None)
        if mission != "TARGET":
            continue
        out.append((ms, c["lift"]))
    return out


def settle_ms(result, target_lift, after_ms):
    """First tick where the arm rests within 2 mm of target_lift after after_ms."""
    for ms, _, moving, lift in result["arm_hist"]:
        if ms > after_ms and not moving and abs(lift - target_lift) <= 2.0:
            return ms
    return None


def visible_below(limit_mm, transfers):
    """Occluded at survey heights, visible low: models a block whose top-face
    markers are only readable once the camera comes down the ladder."""
    return lambda t, lift, station, pick, layer: (
        not pick or t not in transfers or lift <= limit_mm)


def never_visible(transfers):
    return lambda t, lift, station, pick, layer: not pick or t not in transfers


class PickLadderTests(unittest.TestCase):
    def test_travel_observation_needs_no_survey(self):
        # Usable obs at travel height: the survey lift never commands.
        r = run_round(lambda *a: True)
        self.assertEqual(r["status"]["state"], "DONE")
        self.assertEqual(r["status"]["picks"], 12)
        for pick in (13, 15, 17, 37, 39, 41):
            self.assertEqual(survey_cmds(r, pick), [])

    def test_ladder_walks_in_order_to_first_visible_rung(self):
        # Pick 15 is occluded at travel, survey and rung 1; visible at rung 2.
        r = run_round(visible_below(PICK_LIFT_BAND_MM, {15}))
        self.assertEqual(r["status"]["state"], "DONE")
        self.assertEqual(r["status"]["picks"], 12)
        seq = survey_cmds(r, 15, heights=(SURVEY_MM, LADDER[0], LADDER[1]))
        self.assertEqual([h for _, h in seq], [SURVEY_MM, LADDER[0], LADDER[1]])
        # Each rung is commanded at least view_retry_ms after the arm settled
        # at the previous height — the wait counts from settling, not from
        # issuing the previous command.
        for (prev_ms, prev_lift), (next_ms, _) in zip(seq, seq[1:]):
            settled = settle_ms(r, prev_lift, prev_ms)
            self.assertIsNotNone(settled, f"arm never settled at {prev_lift}")
            self.assertGreaterEqual(next_ms - settled, RETRY_MS)
            self.assertLessEqual(next_ms - settled, RETRY_MS + 200)

    def test_ladder_resets_for_each_pick(self):
        # Two picks, one per batch, each visible only at rung 2. A rung index
        # that did not reset would strand the second pick.
        r = run_round(visible_below(PICK_LIFT_BAND_MM, {15, 39}))
        self.assertEqual(r["status"]["state"], "DONE")
        self.assertEqual(r["status"]["picks"], 12)
        for pick in (15, 39):
            self.assertEqual(
                [h for _, h in survey_cmds(r, pick, heights=(SURVEY_MM, LADDER[0], LADDER[1]))],
                [SURVEY_MM, LADDER[0], LADDER[1]])

    def test_survey_height_alone_can_suffice(self):
        # Pick 15 already visible at the survey height: no ladder rungs.
        r = run_round(visible_below(SURVEY_MM + 2.0, {15}))
        self.assertEqual(r["status"]["state"], "DONE")
        self.assertEqual([h for _, h in
                          survey_cmds(r, 15, heights=(SURVEY_MM, LADDER[0], LADDER[1]))],
                         [SURVEY_MM])

    def test_ladder_exhausted_then_timeout(self):
        # Pick 15 never visible: survey + all three rungs, then TIMEOUT.
        r = run_round(never_visible({15}), max_iterations=16000)
        self.assertEqual(r["status"]["state"], "FAULT")
        self.assertEqual(r["status"]["mission_fault"], "TIMEOUT")
        seq = survey_cmds(r, 15)
        self.assertEqual([h for _, h in seq], [SURVEY_MM] + list(LADDER))

    def test_loaded_support_survey_never_walks_ladder(self):
        # A layer-2 buffer deposit whose support view stays occluded: the
        # loaded survey lifts once to support_survey_mm and holds; the pick
        # ladder must never command.
        r = run_round(lambda t, lift, station, pick, layer:
                      pick or t != 44, buffer=True, max_iterations=16000)
        self.assertEqual(r["status"]["state"], "FAULT")
        seq = survey_cmds(r, 44, heights=(BUF_SUPPORT_MM,) + LADDER)
        self.assertEqual([h for _, h in seq], [BUF_SUPPORT_MM])

    def test_ladder_config_validation(self):
        for ladder in ((350.0, 0.0, 235.0), (0.0, 0.0, 235.0), (0.0, 185.0, 0.0)):
            config, _ = base_config()
            for i, v in enumerate(ladder, start=1):
                config[f"process_place.ladder{i}_mm"] = v
            rig = Rig(configure=config, zone=1)
            rig.features = LandmarkFeatures(rig)
            rig.on_tick = lambda r, st: r.press_start() if st["state"] == "READY" else None
            self.assertEqual(rig.run(max_iterations=600)["selfcheck"], "CONFIG",
                             f"non-contiguous ladder {ladder} accepted")
        # Ladder without the survey heights it falls back from is invalid.
        config, _ = base_config()
        for i in range(1, 4):
            config[f"process_place.slot{i}_survey_mm"] = 0.0
        rig = Rig(configure=config, zone=1)
        rig.features = LandmarkFeatures(rig)
        rig.on_tick = lambda r, st: r.press_start() if st["state"] == "READY" else None
        self.assertEqual(rig.run(max_iterations=600)["selfcheck"], "CONFIG")
        # A disabled placement config must carry an all-zero ladder.
        config, _ = base_config()
        config["process_place.enabled"] = 0
        rig = Rig(configure=config, zone=1)
        rig.features = LandmarkFeatures(rig)
        rig.on_tick = lambda r, st: r.press_start() if st["state"] == "READY" else None
        self.assertEqual(rig.run(max_iterations=600)["selfcheck"], "CONFIG")
        # The host layer refuses a ladder on the buffer (loaded) placement.
        rig = Rig(zone=1)
        self.assertFalse(rig.car.configure("buffer_place.ladder1_mm", 300.0))
        self.assertTrue(rig.car.configure("buffer_place.ladder1_mm", 0.0))


