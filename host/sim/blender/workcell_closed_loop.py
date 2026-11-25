"""Drive one raw pickup with Blender RGB, frozen TopFace and the paired car."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import shutil
from types import SimpleNamespace

from app.perception.topface_decode import decode_tensor
from app.perception.vision_adapter import VisionAdapter
from host.ref.arm_kin import tcp
from host.ref.camera import lens_body
from host.sim.blender.car_sim.workcell.kinematic_grasp import MaterialBody, opposed_contact, test_lift
from host.sim.blender.closed_loop import BlenderCamera, MODEL, OnnxDetector, RenderedFeatures, place_camera
from host.sim.kin.features import LandmarkFeatures, ROOT, vision_configure
from host.sim.kin.rig import Rig, TASK
from host.tools.replay import replay
from host.tools.telemetry import frame_dict, parse_stream

BLOCK = ROOT / "assets/material/material_block.glb"
ONNX = ROOT / "assets/models/topface.onnx"
TABLE_MM = 82.646    # Turntable top in the archived Blender field.
TCP_BELOW_MM = 100.0
GEOM = dict(pivot_x_mm=79.05, pivot_y_mm=33.0, r_cam_mm=180.0,
            tcp_out_mm=0.0, tcp_lat_mm=0.0, tcp_below_mm=TCP_BELOW_MM)
CAMERA_ARM = dict(pivot_x_mm=79.05, pivot_y_mm=33.0, radius_mm=180.0, lateral_mm=0.0)


class TopFaceFrame:
    def __init__(self, rgb):
        self.rgb = rgb

    def width(self):
        return self.rgb.shape[1]

    def height(self):
        return self.rgb.shape[0]


class TopFaceONNX:
    def __init__(self):
        import onnxruntime as ort
        self.identity = json.loads((ROOT / "k230/models/topface/identity.json").read_text(encoding="utf-8"))
        contract = json.loads((ROOT / "k230/models/topface/output_contract.json").read_text(encoding="utf-8"))
        if contract["input"]["color"] != "BGR" or contract["input"]["dtype"] != "float32":
            raise ValueError("Unexpected frozen TopFace float input contract")
        if sha256(ONNX.read_bytes()).hexdigest() != self.identity["onnx_sha256"]:
            raise ValueError("TopFace float ONNX must match the frozen KModel identity")
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(ONNX), sess_options=opts, providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name

    def infer(self, image):
        import numpy as np
        blocks = image.rgb.reshape(180, 2, 320, 2, 3)
        resized = (blocks.sum(axis=(1, 3), dtype=np.uint16) + 2) // 4
        padded = np.full((192, 320, 3), 114, dtype=np.uint8)
        padded[6:186] = resized
        bgr = padded[:, :, ::-1].astype(np.float32)
        bgr -= np.array([103.53, 116.28, 123.675], dtype=np.float32)
        bgr /= np.array([57.375, 57.12, 58.395], dtype=np.float32)
        nchw = np.ascontiguousarray(bgr.transpose(2, 0, 1)[None])
        raw, = self.session.run(None, {self.input_name: nchw})
        return decode_tensor(raw)

    def close(self):
        self.session = None


def body_to_world(body, xy):
    x, y, yaw = body
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return x + c * xy[0] - s * xy[1], y + s * xy[0] + c * xy[1]


class PickupCamera:
    wire_pixels = True

    def __init__(self, rig, camera, model, out, omit, exposure):
        self.rig = rig
        self.renderer = camera
        self.model = model
        self.out = out
        self.omit = omit
        self.exposure = exposure
        self.fallback = rig.detector
        self.backend = TopFaceONNX()
        self.adapter = VisionAdapter({"MODE_CAMERA": {"COLOR": "ARM"},
                                      "CAMERA_IDS": ("ARM",)}, self.backend, wire_pixels=True)
        self.tracker = self.adapter.tracker
        self.qr = self.adapter.qr
        self.block_path = camera._worker_path(BLOCK)
        self.block_xy = None
        self.trace = []
        self.contact_check = None
        self.proof_check = None
        self.contact = self.contact_pose = None
        self.cad = json.loads((BLOCK.parent / "model_validation.json").read_text(encoding="utf-8"))

    def reset_session(self):
        self.adapter.reset_session()

    def close(self):
        self.adapter.close()

    def detect(self, mode, frame, target_id=None, station=None):
        if (mode, station) != ("COLOR", "RAW"):
            return self.fallback.detect(mode, frame, target_id=target_id, station=station)
        from PIL import Image
        import numpy as np
        fb = self.rig.car.arm_feedback()
        arm = fb["actual"]
        body = self.rig.truth()
        view = dict(theta_rad=math.radians(arm["yaw_deg"]), height_mm=arm["lift_mm"])
        if self.block_xy is None:
            # Reproduce the reported near-coaxial pickup posture at contact.
            self.block_xy = body_to_world(body, tcp(GEOM, math.radians(-85), 6))
        request = place_camera(body, lens_body(CAMERA_ARM, view), view, self.model)
        request.update(workcell=True, exposure=self.exposure)
        if not self.omit and not fb["holding"]:
            request["block"] = {"glb": self.block_path, "color": target_id,
                                "bottom_mm": [*self.block_xy, TABLE_MM]}
        self.renderer.render(request)
        if not self.trace:
            shutil.copyfile(self.renderer.output, self.out / "pickup-first.png")
        with Image.open(self.renderer.output) as image:
            rgb = np.asarray(image.convert("RGB"))
        profile = dict(width=640, height=360, crop=False, hmirror=False,
                       vflip=False, rotation=0, pose_id="blender-workcell")
        obs = self.adapter.detect(mode, {**frame, "camera_id": "ARM", "image": TopFaceFrame(rgb),
                                  "is_simulated": False, "image_profile": profile},
                                  target_id=target_id, station=station)
        row = {key: obs.get(key) for key in ("frame_id", "status", "stable", "u_px", "v_px", "reason")}
        if self.adapter.last_topface is not None:
            row["topface_colors"] = [x["color_id"] for x in self.adapter.last_topface["detections"]]
        self.trace.append(row)
        return obs

    def on_tick(self, rig, status):
        if status["state"] == "READY":
            rig.press_start()
        stage = status["grip_stage"]
        if self.block_xy is None or stage not in ("CLAMP", "PROOF") or status["transfer"][7]:
            return
        fb = rig.car.arm_feedback()
        if not fb["contact"] or (stage == "CLAMP" and self.contact_check is not None):
            return
        arm = fb["actual"]
        body = rig.truth()
        theta = math.radians(arm["yaw_deg"])
        tcp_xy = body_to_world(body, tcp(GEOM, theta, arm["slide_mm"]))
        center = (*tcp_xy, arm["lift_mm"] - TCP_BELOW_MM)
        if stage == "PROOF":
            if fb["holding"] and self.proof_check is None:
                self.proof_check = test_lift(self.contact, self.contact_pose, center)
            return
        color = status["transfer"][3]
        bodies = [] if self.omit else [MaterialBody(1, color, (*self.block_xy, TABLE_MM))]
        tool = SimpleNamespace(open_gap_mm=60., finger_height_mm=24., finger_depth_mm=34.)
        contact, reason = opposed_contact(center, theta + math.radians(body[2]),
                                          60., 0., tool, self.cad, bodies)
        self.contact, self.contact_pose = contact, center
        self.contact_check = {"reason": reason, "pass": contact is not None,
                              "horizontal_error_mm": math.dist(tcp_xy, self.block_xy),
                              "height_mm": center[2], "fixture_gap_mm": arm["gap_mm"]}


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--blender", required=True)
    cli.add_argument("--out", type=Path, required=True)
    cli.add_argument("--zone", type=int, choices=(1, 2), default=1)
    cli.add_argument("--task", default=TASK)
    cli.add_argument("--exposure", type=float, default=-2.0)
    cli.add_argument("--render-drive", action="store_true",
                     help="also use live Blender images for the preceding driving stages")
    cli.add_argument("--clamp-tolerance-mm", type=float, default=0.0,
                     help="independently checked host contact-plane tolerance; zero uses pixel tolerance")
    cli.add_argument("--close-reaim-limit-mm", type=float, default=0.0,
                     help="permit one lift and reaim for a close-view disagreement within this bound")
    cli.add_argument("--omit-block", action="store_true")
    args = cli.parse_args(argv)
    out = args.out.resolve()
    out.mkdir(parents=True)
    config = vision_configure()
    model = {name: config["camera." + name] for name in ("fx", "fy", "cx", "cy", "k1", "k2")}
    model["mount"] = [config[f"camera.mount{i}"] for i in range(9)]
    config.update({
        "raw_pickup.enabled": 1, "raw_pickup.top_z_mm": TABLE_MM + 60,
        "raw_pickup.grasp_z_mm": TABLE_MM + 30, "raw_pickup.settle_ms": 80,
        "launch.start_fix_required": 0, "telemetry_level": 2,
        **{"arm_geom." + key: value for key, value in GEOM.items()},
        **{"camera_arm." + key: value for key, value in CAMERA_ARM.items()},
    })
    if args.clamp_tolerance_mm:
        config["raw_pickup.clamp_tol_mm"] = args.clamp_tolerance_mm
    if args.close_reaim_limit_mm:
        config["raw_pickup.close_reaim_limit_mm"] = args.close_reaim_limit_mm
    if args.render_drive:
        config.update({"ignore_lane_clearance": False, "locu.enabled_edge_kinds": 3,
                       "locu.all_kinds": True})
    rig = Rig(task=args.task, zone=args.zone, configure=config)
    rig.k230_config["LOOP_YIELD_MS"] = 100
    record = out / "pickup.tlm"
    drive = None
    with record.open("wb") as stream, BlenderCamera(args.blender, out / "current.png", 4, -2.6) as camera:
        if args.render_drive:
            drive = RenderedFeatures(rig, {"enabled": True, "edges": True, "period_ms": 100}, 0,
                                     camera, OnnxDetector(MODEL), out, None)
        rig.features = drive if drive is not None else LandmarkFeatures(rig)
        detector = PickupCamera(rig, camera, model, out, args.omit_block, args.exposure)
        rig.detector = detector
        rig.on_tick = detector.on_tick
        rig.telemetry_sink = stream.write
        rig.stop_when = lambda status: status["picks"] >= 1
        status = rig.run(max_iterations=2000)
        picked, placed = rig.counts()
        rig.telemetry_sink = None
        version = camera.version
    record.with_name(record.name + ".json").write_text(json.dumps({"configure": config}), encoding="utf-8")
    frames, errors = parse_stream(record.read_bytes())
    commands = {}
    votes = {}
    for frame in frames:
        if frame.type == "C":
            row = frame_dict(frame)
            commands.setdefault(row["id"], row)
        elif frame.type == "E":
            row = frame_dict(frame)
            votes[row["step"]] = row
    lowers = [c for c in commands.values() if c["axes"] == 2 and
              abs(c["lift"] - (TABLE_MM + 30 + TCP_BELOW_MM)) < 0.1]
    lower = lowers[-1] if lowers else None
    clamp = next((c for c in commands.values() if c["close"]), None)
    authorised = {}
    previous = max((c["step"] for c in commands.values() if lower and c["step"] < lower["step"]),
                   default=0)
    for name, command in (("lower", lower), ("clamp", clamp)):
        if command is not None:
            step = command["step"]
            ids = sorted({r["alignment_frame_id"] for i, r in votes.items()
                          if previous < i <= step and r["alignment_frame_id"]})
            authorised[name] = {"step": step, "frame_ids": ids,
                                "aligned": bool(votes.get(step, {}).get("flags", 0) & 1)}
            previous = step
    check = replay(record, json_path=out / "replay.json")
    expected = bool(detector.trace) and not errors and status["stage"] == 1
    if args.omit_block:
        expected = expected and picked == placed == 0 and status["mission_fault"] == "TIMEOUT" and not authorised
    else:
        expected = (expected and status["picks"] == picked == placed == 1 and
                    detector.proof_check is not None and detector.proof_check["holding"] and
                    len(authorised) == 2 and all(r["aligned"] and len(r["frame_ids"]) >= 3
                                                for r in authorised.values()))
    if drive is not None:
        expected = expected and not drive.error and drive.with_points > 0 and status["fix_point"] + status["fix_pose"] > 0
    report = {"blender": version, "zone": args.zone, "task": args.task, "block_omitted": args.omit_block,
              "exposure_ev": args.exposure, "topface_onnx_sha256": detector.backend.identity["onnx_sha256"],
              "clamp_tolerance_mm": args.clamp_tolerance_mm,
              "close_reaim_limit_mm": args.close_reaim_limit_mm,
              "descent_steps": [c["step"] for c in lowers],
              "status": {key: status[key] for key in ("state", "mission", "stage", "mission_fault",
                                                        "grip_fault", "elapsed_ms", "picks", "places")},
              "records": check["steps"], "exact_replay": check["consistent"],
              "telemetry_sha256": check["sha256"], "authorisations": authorised,
              "rendered_frames": detector.trace, "independent_contact": detector.contact_check,
              "independent_proof": detector.proof_check,
              "drive_frames": drive.frame_count if drive is not None else None,
              "drive_renderer_error": drive.error if drive is not None else None,
              "drive_point_fixes": status["fix_point"] + status["fix_pose"],
              "drive_edge_fixes": status["fix_edge"],
              "fixture_counts": [picked, placed], "pass": expected and check["consistent"]}
    (out / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"zone={args.zone} frames={len(detector.trace)} result={out / 'result.json'} pass={report['pass']}")
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
