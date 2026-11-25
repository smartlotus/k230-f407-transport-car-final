"""Render the first processing ring placement through Car_Step and K230."""

import argparse
from itertools import product
import json
import math
from pathlib import Path
import shutil
from typing import NamedTuple

from app.perception.ring_native import detect_paper_targets
from app.perception.vision_adapter import VisionAdapter
from host.ref.arm_kin import solve, tcp
from host.ref.camera import body_to_pixel, lens_body
from host.sim.blender.closed_loop import BlenderCamera, place_camera
from host.sim.blender.workcell_closed_loop import BLOCK, CAMERA_ARM, GEOM, TCP_BELOW_MM
from host.sim.blender.workcell_closed_loop import TopFaceFrame, TopFaceONNX, body_to_world
from host.sim.kin.features import LandmarkFeatures, vision_configure
from host.tools.lane_audit import _judge, load_config
from host.sim.kin.rig import Rig
from host.tools.replay import replay
from host.tools.telemetry import frame_dict, parse_stream


# Archived scene's PROCESS panel in navigation coordinates (see build_scene.target_slot).
RING_WORLD = {1: (1050.0, 2325.0), 2: (1200.0, 2325.0), 3: (1350.0, 2325.0)}
RING_BODY = {1: (275.0, 150.0), 2: (275.0, 0.0), 3: (275.0, -150.0)}
NOMINAL_DOCK = (1200.0, 2050.0, 90.0)
# Reduced below the nominal sweep to allow some tracking margin.
DOCK_OFFSETS = {2: (5., 0., -10., 30.), 3: (90., -5., -22., 16.)}
PANEL_MM = 3.0
BLOCK_CAD = json.loads(BLOCK.with_name("model_validation.json").read_text(encoding="utf-8"))["geometry"]
BLOCK_HEIGHT_MM = BLOCK_CAD["top_cylinder"]["z_range"][1]
BLOCK_DIAMETER_MM = BLOCK_CAD["bottom_cylinder"]["diameter"]
BLOCK_GRIP_MM = 30.0
RELEASE_MM = PANEL_MM + BLOCK_GRIP_MM + TCP_BELOW_MM + 1.0
INSPECT_MM = 250.0
SETTLE_MS = 80
FRAMES = 3
PROCESS_GEOM = {**GEOM, "tcp_out_mm": 15.0}
REACH = dict(yaw_min_rad=math.radians(-90), yaw_max_rad=math.radians(145),
             slide_min_mm=-25., slide_max_mm=35.)
PROFILE = dict(width=640, height=360, crop=False, hmirror=False,
               vflip=False, rotation=0, pose_id="blender-process")


class Circle(NamedTuple):
    cx: float
    cy: float
    radius: float

    def x(self):
        return self.cx

    def y(self):
        return self.cy

    def r(self):
        return self.radius


class ProcessFrame(TopFaceFrame):
    def __init__(self, rgb, outer_radius_px):
        super().__init__(rgb)
        self.outer_radius_px = outer_radius_px
        self._circles = None

    def find_circles(self, *, roi, **_):
        import cv2

        if self._circles is not None:
            return self._circles
        x, y, w, h = roi
        gray = cv2.cvtColor(self.rgb[y:y + h, x:x + w], cv2.COLOR_RGB2GRAY)
        targets = detect_paper_targets(gray, roi, cv=cv2)
        closed = [Circle(*fit["center"], sum(fit["semiaxes"]) / 2)
                  for group in targets["groups"] for fit in group["boundaries"]]
        for ring in self._broken_strokes(gray):
            if not any(math.hypot(c.cx - ring[0].cx - x, c.cy - ring[0].cy - y) < 8 for c in closed):
                closed.extend(Circle(c.cx + x, c.cy + y, c.radius) for c in ring)
        self._circles = closed
        return closed

    def _broken_strokes(self, gray):
        # At travel height fine printing is intermittent in a 640x360 render.
        # Hough seeds still need multiple thin-ink radii confirmed from pixels.
        import cv2
        import numpy as np

        outer = self.outer_radius_px
        seeds = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, max(20., outer),
                                 param1=45, param2=11, minRadius=max(10, int(outer * .6)),
                                 maxRadius=int(outer * 1.22))
        if seeds is None:
            return
        angle = np.linspace(0, 2 * math.pi, 48, endpoint=False)
        radii = np.arange(max(10., round(outer * .45)), round(outer * 1.25))
        dx = (radii[:, None] * np.cos(angle)).astype(np.float32)
        dy = (radii[:, None] * np.sin(angle)).astype(np.float32)
        limit = radii[-1] + 2
        height, width = gray.shape
        integer_offsets = tuple(product(range(-5, 6), repeat=2))
        half_pixel_offsets = tuple((ix / 2, iy / 2) for ix, iy in product(range(-10, 11), repeat=2)
                                   if ix % 2 or iy % 2)
        for x, y, _ in seeds[0]:
            if min(x, y, width - 1 - x, height - 1 - y) < limit:
                continue
            best = None
            # A ring between pixel centers can lose its thin ink on the
            # integer grid. Retry with finer offsets using the same ink gate.
            for offsets in (integer_offsets, half_pixel_offsets):
                for offset_x, offset_y in offsets:
                    cx, cy = float(x) + offset_x, float(y) + offset_y
                    samples = cv2.remap(gray, dx + cx, dy + cy, cv2.INTER_LINEAR).astype(np.float32)
                    support = (np.minimum(samples[:-4], samples[4:]) - samples[2:-2] >= 8).mean(axis=1)
                    levels = []
                    for k in np.argsort(-support):
                        if support[k] < .65:
                            break
                        if all(abs(k - other) >= 3 for other in levels):
                            levels.append(k)
                    if len(levels) < 3:
                        continue
                    score = float(support[levels].sum())
                    if best is None or score > best[0]:
                        best = (score, cx, cy, levels)
                if best is not None:
                    break
            if best:
                _, cx, cy, levels = best
                yield [Circle(cx, cy, float(radii[2 + k])) for k in levels]


def world_to_body(base, point):
    dx, dy = point[0] - base[0], point[1] - base[1]
    c, s = math.cos(math.radians(base[2])), math.sin(math.radians(base[2]))
    return c * dx + s * dy, -s * dx + c * dy


def arm_tcp_world(body, arm):
    xy = tcp(PROCESS_GEOM, math.radians(arm["yaw_deg"]), arm["slide_mm"])
    return body_to_world(body, xy)


class ProcessCamera:
    wire_pixels = True

    def __init__(self, rig, camera, model, out, exposure, case):
        self.rig = rig
        self.camera = camera
        self.model = model
        self.out = out
        self.exposure = exposure
        self.case = case
        self.fallback = rig.detector
        self.backend = TopFaceONNX()
        self.config = {"MODE_CAMERA": {"RING": "ARM", "COLOR": "ARM"}, "CAMERA_IDS": ("ARM",),
                       "RING_CONFIG": {"PROCESS": {"verified": True, "camera_id": "ARM",
                                                   "image_profile": PROFILE, "roi": (0, 0, 640, 360)}}}
        self.adapter = VisionAdapter(self.config, self.backend, wire_pixels=True)
        self.tracker = self.adapter.tracker
        self.qr = self.adapter.qr
        self.block_path = camera._worker_path(BLOCK)
        self.release = None
        self.landed = None
        self.trace = []
        self.saved = set()
        self.previous_view = None
        self.rendered_views = 0
        self.repeat_frame_id = None
        self.dock_poses = []
        self.judge = _judge(load_config()) if case == "redock" else None
        self.sweep_min_mm = None
        self.returned_pose = None

    def reset_session(self):
        self.adapter.reset_session()

    def close(self):
        self.adapter.close()

    def station_for(self, status):
        return "PROCESS"

    def ring_centers(self, station):
        return RING_WORLD

    def _ring_references(self, view, dock, station):
        # Nominal dock and calibrated view determine identity gates. Ring centres
        # presented to the adapter still come from complete contours in this image.
        refs = {}
        for slot, point in self.ring_centers(station).items():
            xy = world_to_body(dock, point)
            u, v, inside = body_to_pixel(self.model, CAMERA_ARM, view, *xy, PANEL_MM)
            if inside:
                refs[slot] = dict(center=(u, v), radius_px=16,
                                  min_distance_gap_px=6, min_support=2)
        self.config["RING_CONFIG"][station]["center_gates"] = refs

    def on_tick(self, rig, status):
        if status["state"] == "READY":
            rig.press_start()
        if self.judge is not None and status["stage"] == 2:
            if status["mission"] == "DOCK":
                pose = tuple(rig.truth())
                if not self.dock_poses or pose != tuple(self.dock_poses[-1]["pose"]):
                    self.dock_poses.append({"time_ms": status["now_ms"], "pose": pose,
                                            "target": status["base_target"]})
                    clearance = self.judge.clearance(*pose)[0]
                    self.sweep_min_mm = clearance if self.sweep_min_mm is None else min(self.sweep_min_mm, clearance)
            elif status["places"] == 1 and status["operation"] == 2 and status["wheels_still"]:
                self.returned_pose = rig.truth()
        if self.release is not None or status["stage"] != 2 or status["grip_stage"] != "VERIFY":
            return
        transfer, _, _, color, slot, _, pick, carrier = status["transfer"]
        if pick or carrier:
            return
        feedback = rig.car.arm_feedback()
        arm = feedback["actual"]
        if feedback["holding"] or feedback["contact"] or arm["gap_mm"] < 59.0:
            return
        x, y = arm_tcp_world(rig.truth(), arm)
        bottom = arm["lift_mm"] - TCP_BELOW_MM - BLOCK_GRIP_MM
        self.release = dict(transfer=transfer, slot=slot, color=color, x_mm=x, y_mm=y,
                            bottom_at_release_mm=bottom, command_id=feedback["applied_id"],
                            ms=status["now_ms"])
        # Model a low, vertical release. The independent rater uses the actual
        # actuator landing coordinates plus the frozen field markings.
        if self.case != "missing" and 0.0 <= bottom - PANEL_MM <= 3.0:
            self.landed = (x + (35.0 if self.case == "offset" else 0.0), y)

    def observes(self, status, mode):
        return status["stage"] == 2 and status["operation"] == 1 and mode in ("RING", "COLOR")

    def scene_materials(self, status, feedback, truth):
        arm = feedback["actual"]
        if feedback["holding"]:
            xy = arm_tcp_world(truth, arm)
            z = arm["lift_mm"] - TCP_BELOW_MM - BLOCK_GRIP_MM
            return [dict(glb=self.block_path, color=status["transfer"][3], bottom_mm=(*xy, z))]
        if self.landed is not None:
            return [dict(glb=self.block_path, color=self.release["color"],
                         bottom_mm=(*self.landed, PANEL_MM))]
        return []

    def frame_phase(self, status, mode):
        return status["grip_stage"] if mode == "RING" else "INSPECT"

    def detect(self, mode, frame, target_id=None, station=None):
        status = self.rig.status()
        if station != self.station_for(status) or not self.observes(status, mode):
            return self.fallback.detect(mode, frame, target_id=target_id, station=station)
        from PIL import Image
        import numpy as np

        feedback = self.rig.car.arm_feedback()
        arm = feedback["actual"]
        truth = self.rig.truth()
        view = dict(theta_rad=math.radians(arm["yaw_deg"]), height_mm=arm["lift_mm"])
        request = place_camera(truth, lens_body(CAMERA_ARM, view), view, self.model)
        request.update(workcell=True, exposure=self.exposure, blocks=self.scene_materials(status, feedback, truth))
        if mode == "RING":
            self._ring_references(view, status["base_target"], station)
        if self.previous_view != request:
            self.camera.render(request)
            with Image.open(self.camera.output) as image:
                rgb = np.asarray(image.convert("RGB"))
            outer_radius_px = self.model["fx"] * 47.0 / (arm["lift_mm"] - PANEL_MM)
            self.image = ProcessFrame(rgb, outer_radius_px)
            self.previous_view = request
            self.rendered_views += 1
        phase = self.frame_phase(status, mode)
        if phase not in self.saved:
            shutil.copyfile(self.camera.output, self.out / f"{phase.lower()}.png")
            self.saved.add(phase)
        obs = self.adapter.detect(mode, {**frame, "camera_id": "ARM",
                                         "image": self.image,
                                         "is_simulated": False, "image_profile": PROFILE},
                                  target_id=target_id, station=station)
        if mode == "RING" and self.case == "repeated-ring" and obs["frame_id"]:
            if self.repeat_frame_id is None:
                self.repeat_frame_id = obs["frame_id"]
            obs["frame_id"] = self.repeat_frame_id
        row = {key: obs.get(key) for key in ("frame_id", "status", "stable", "u_px", "v_px",
                                            "reason", "ring_support", "ring_reference_distance_px")}
        self.trace.append(dict(row, mode=mode, grip=phase, lift_mm=arm["lift_mm"],
                               ms=status["now_ms"], command_id=feedback["applied_id"], station=station,
                               transfer=status["transfer"][0], slot=status["transfer"][4],
                               detected_colors=[d["color_id"] for d in
                                                (self.adapter.last_topface or {}).get("detections", [])]))
        return obs


def configure(*, redock=False):
    config = vision_configure()
    model = {key: config["camera." + key] for key in ("fx", "fy", "cx", "cy", "k1", "k2")}
    model["mount"] = [config[f"camera.mount{i}"] for i in range(9)]
    config.update({"process_place.enabled": 1, "process_place.ring_aim": 1,
                   "process_place.ring_z_mm": PANEL_MM, "process_place.release_lift_mm": RELEASE_MM,
                   "process_place.top_z_mm": PANEL_MM + BLOCK_HEIGHT_MM,
                   "process_place.inspect_lift_mm": INSPECT_MM, "process_place.tolerance_mm": 6.0,
                   "process_place.settle_ms": SETTLE_MS, "process_place.frames": FRAMES,
                   "telemetry_level": 2,
                   **{"arm_geom." + key: value for key, value in PROCESS_GEOM.items()},
                   **{"camera_arm." + key: value for key, value in CAMERA_ARM.items()}})
    for slot, (x, y) in RING_BODY.items():
        config[f"process_place.slot{slot}_x_mm"] = x
        config[f"process_place.slot{slot}_y_mm"] = y
    if redock:
        config.update({"process_dock.speed_mm_s": 100, "process_dock.timeout_ms": 4000,
                       "ignore_lane_clearance": 0, "locu.enabled_edge_kinds": 3, "locu.all_kinds": True})
        for slot, offset in DOCK_OFFSETS.items():
            for field, value in zip(("dx_mm", "dy_mm", "dyaw_deg", "sweep_mm"), offset):
                config[f"process_dock.slot{slot}_{field}"] = value
    return config, model


def telemetry_checks(record, detector):
    frames, errors = parse_stream(record.read_bytes())
    if errors:
        raise ValueError(errors[:3])
    commands = {}
    votes = {}
    for frame in frames:
        if frame.type == "C":
            row = frame_dict(frame)
            commands.setdefault(row["id"], row)
        elif frame.type == "E":
            row = frame_dict(frame)
            votes[frame.step] = row
    lower = next((c for c in commands.values() if c["axes"] == 2 and
                  abs(c["lift"] - RELEASE_MM) < .1), None)
    if lower is None:
        return {}
    release = next((c for c in commands.values() if c["step"] > lower["step"] and c["axes"] == 8), None)
    inspect = next((c for c in commands.values() if c["step"] > lower["step"] and c["axes"] == 2 and
                    abs(c["lift"] - INSPECT_MM) < .1), None)
    aim = max((c for c in commands.values() if c["step"] < lower["step"] and c["axes"] == 5),
              key=lambda cmd: cmd["step"], default=None)
    ring_votes = {step: v for step, v in votes.items()
                  if aim and step < aim["step"] and
                  v["checked_transfer"] == (detector.release or {}).get("transfer") and
                  v["alignment_frame_id"]}
    ring_frames = sorted({v["alignment_frame_id"] for v in ring_votes.values()})
    ring_admitted = any(v["flags"] & 1 for v in ring_votes.values())
    placement = next((vote for step, vote in votes.items() if inspect and step > inspect["step"] and
                      (vote["flags"] & 2) and vote["target_frame_id"]), None)
    inspection_frames = [r["frame_id"] for r in detector.trace if inspect and r["mode"] == "COLOR" and
                         r["command_id"] == inspect["id"] and r["status"] == "OK" and r["stable"]]
    return dict(aim=aim, lower=lower, ring_frame_ids=ring_frames, ring_admitted=ring_admitted,
                release=release, inspect=inspect, placement=placement, inspection_frame_ids=inspection_frames)


def main(argv=None):
    from host.sim.blender.car_sim.workcell.placement_judge import score_flat

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--blender", required=True)
    cli.add_argument("--out", type=Path, required=True)
    cli.add_argument("--case", choices=("nominal", "missing", "offset", "unreachable", "repeated-ring", "redock"),
                     default="nominal")
    cli.add_argument("--slot", type=int, choices=(2, 3), default=2, help="target ring for the redock case")
    cli.add_argument("--zone", type=int, choices=(1, 2), default=2)
    cli.add_argument("--exposure", type=float, default=-1.4)
    args = cli.parse_args(argv)
    out = args.out.resolve()
    out.mkdir(parents=True)
    redock = args.case == "redock"
    slot = args.slot if redock else 2 if args.case == "unreachable" else 1
    order = {1: "123", 2: "213", 3: "312"}[slot]
    config, model = configure(redock=redock)
    rig = Rig(zone=args.zone, task=f"152+{order}+215+123", configure=config)
    rig.features = LandmarkFeatures(rig, {"edges": True} if redock else None)
    rig.k230_config["LOOP_YIELD_MS"] = 100
    record = out / "process.tlm"
    with record.open("wb") as stream, BlenderCamera(args.blender, out / "current.png", 4, -2.6) as camera:
        detector = ProcessCamera(rig, camera, model, out, args.exposure, args.case)
        rig.detector = detector
        rig.on_tick = detector.on_tick
        rig.telemetry_sink = stream.write
        rig.stop_when = (lambda status: detector.returned_pose is not None) if redock else (
            lambda status: status["places"] == 1)
        status = rig.run(max_iterations=2200)
        version = camera.version
    record.with_suffix(".tlm.json").write_text(json.dumps({"configure": config}), encoding="utf-8")
    replay_report = replay(record, json_path=out / "replay.json")
    gates = telemetry_checks(record, detector)
    judge = score_flat(slot, RING_WORLD, detector.landed, BLOCK_DIAMETER_MM,
                       detector.landed is not None, False)
    reach = {}
    for i, xy in RING_BODY.items():
        verdict, yaw, slide, move = solve(PROCESS_GEOM, REACH, xy)
        reach[i] = dict(status=verdict, yaw_deg=math.degrees(yaw), slide_mm=slide, base_move_mm=move)
    passed = bool(detector.trace and replay_report["consistent"] and status["stage"] == 2)
    if args.case in ("nominal", "redock"):
        passed &= (status["places"] == 1 and (judge.get("official_points") or 0) >= 3 and
                   gates.get("ring_admitted") and len(gates["ring_frame_ids"]) >= FRAMES and
                   gates.get("placement") is not None and len(set(gates["inspection_frame_ids"])) >= FRAMES)
    else:
        refusal_before_release = args.case in ("unreachable", "repeated-ring")
        expected_fault = "TIMEOUT" if refusal_before_release else "TOOL"
        passed &= (status["places"] == 0 and status["mission_fault"] == expected_fault and
                   (detector.release is None) == refusal_before_release and
                   gates.get("placement") is None and not judge.get("official_points"))
    if redock:
        returned = detector.returned_pose
        passed &= bool(returned and math.dist(returned[:2], NOMINAL_DOCK[:2]) <= 5 and
                       abs(math.remainder(returned[2] - NOMINAL_DOCK[2], 360)) <= 1 and
                       detector.sweep_min_mm is not None and detector.sweep_min_mm > 0)
    report = dict(blender=version, scenario=args.case, zone=args.zone, slot=slot, exposure_ev=args.exposure,
                  dock_sweep_min_mm=detector.sweep_min_mm, dock_sweep_poses=detector.dock_poses,
                  returned_pose=detector.returned_pose,
                  status={key: status[key] for key in ("state", "mission", "mission_fault", "grip_fault",
                                                       "stage", "places", "process", "elapsed_ms")},
                  estimated_reach_at_nominal_dock=reach, rendered_views=detector.rendered_views,
                  camera_frames=detector.trace,
                  release=detector.release, landed_mm=detector.landed, independent_judge=judge,
                  authorisations=gates, steps=replay_report["steps"], exact_replay=replay_report["consistent"],
                  telemetry_sha256=replay_report["sha256"], passed=bool(passed))
    (out / "result.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"scenario={args.case} frames={len(detector.trace)} status={status['state']} result={out} pass={bool(passed)}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
