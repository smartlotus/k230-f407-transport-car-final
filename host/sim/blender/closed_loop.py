"""Run Car_Step with frozen R37 observations from the live Blender scene."""
import argparse
from collections import deque
from hashlib import sha256
import json
import math
from pathlib import Path
from queue import Empty, Queue
import shutil
import subprocess
import sys
from threading import Thread

from app.perception.field_features import FieldFeatures, OUTPUT, decode
from host.ref.camera import body_to_pixel
from host.sim.kin.features import LandmarkFeatures, ROOT
from host.sim.kin.rig import TASK
from host.sim.kin.scenario import run_scenario

SCENE = ROOT / "assets/field/field_gray_v1.blend"
MODEL = ROOT / "assets/models/field_heatmap.onnx"
RESPONSE = "K230_RENDER "


class BlenderCamera:
    def __init__(self, executable, output, samples, exposure, seed=None):
        self.executable = shutil.which(executable) or str(Path(executable).resolve())
        self.output = output
        self.samples = samples
        self.exposure = exposure
        self.seed = seed
        self.proc = None
        self.messages = Queue()
        self.diagnostics = deque(maxlen=12)
        self.windows_worker = sys.platform == "linux" and self.executable.lower().endswith(".exe")

    def _worker_path(self, path):
        if self.windows_worker:
            return subprocess.check_output(["wslpath", "-a", "-w", str(path)],
                                           encoding="utf-8").strip()
        return str(path)

    def _read_output(self):
        for line in self.proc.stdout:
            if line.startswith(RESPONSE):
                self.messages.put(line.removeprefix(RESPONSE))
            else:
                self.diagnostics.append(line.strip())
        self.messages.put(None)

    def _response(self):
        try:
            msg = self.messages.get(timeout=90)
        except Empty as exc:
            raise RuntimeError("Timed out waiting for Blender") from exc
        if msg is None:
            raise RuntimeError("Blender exited: " + " | ".join(self.diagnostics))
        result = json.loads(msg)
        if "error" in result:
            raise RuntimeError("Blender: " + result["error"])
        return result

    def __enter__(self):
        script = Path(__file__).with_name("render_drive.py")
        self.worker_output = self._worker_path(self.output)
        worker_args = [self.executable, "-b", self._worker_path(SCENE), "--disable-autoexec",
                       "--python-exit-code", "1", "--python", self._worker_path(script), "--",
                       str(self.samples), str(self.exposure)]
        if self.seed is not None:
            worker_args.append(str(self.seed))
        self.proc = subprocess.Popen(
            worker_args,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            encoding="utf-8", errors="replace",
        )
        self.reader = Thread(target=self._read_output, daemon=True)
        self.reader.start()
        try:
            self.version = self._response()["blender"]
        except BaseException:
            self.__exit__(None, None, None)
            raise
        return self

    def render(self, request):
        request = {**request, "output": self.worker_output}
        self.proc.stdin.write(json.dumps(request, allow_nan=False) + "\n")
        self.proc.stdin.flush()
        return self._response()

    def __exit__(self, *_):
        self.proc.stdin.close()
        try:
            self.proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.reader.join()
        self.proc.stdout.close()


class OnnxDetector:
    def __init__(self, model):
        import onnxruntime as ort
        self.model_sha256 = sha256(model.read_bytes()).hexdigest()
        expected = json.loads((ROOT / "research/field_keypoints/evidence/onnx-export.json")
                              .read_text(encoding="utf-8"))["sha256"]
        if self.model_sha256 != expected:
            raise ValueError("R37 ONNX hash differs from the frozen export")
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(model), sess_options=options,
                                            providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name

    def __call__(self, rgb):
        logits, = self.session.run(None, {self.input_name: model_input(rgb)})
        if logits.shape != OUTPUT:
            raise ValueError("Unexpected R37 ONNX output shape")
        return decode(logits)


def model_input(rgb):
    """Board AI2D 4x half-pixel resize and padding, then float ONNX input."""
    import numpy as np
    if rgb.shape != (360, 640, 3) or rgb.dtype != np.uint8:
        raise ValueError("Expected 640x360 RGB uint8 from Blender")
    blocks = rgb.reshape(90, 4, 160, 4, 3)
    reduced = (blocks[:, 1:3, :, 1:3].sum(axis=(1, 3), dtype=np.uint16) + 2) // 4
    padded = np.full((96, 160, 3), 114, dtype=np.uint8)
    padded[3:93] = reduced
    return padded.transpose(2, 0, 1)[None].astype(np.float32) / 255


def rendered_edges(rgb):
    """Host-only RGB detector for grey/yellow and grey/outside boundaries."""
    import cv2
    import numpy as np
    small = cv2.resize(rgb, (320, 180), interpolation=cv2.INTER_AREA)
    blurred = cv2.GaussianBlur(small, (5, 5), 0)
    edge_map = cv2.Canny(cv2.cvtColor(blurred, cv2.COLOR_RGB2GRAY), 22, 45)
    lines = cv2.HoughLinesP(edge_map, 1, np.pi / 180, 36, minLineLength=52, maxLineGap=5)
    if lines is None:
        return ()

    def classify(gray, other):
        r, g, b = gray
        ro, go, bo = other
        if max(gray) - min(gray) > 16 or g < 115 or g - b > 3:
            return None
        if go - bo > 20 and ro - bo > 20 and go > 0.85 * ro:
            return 0
        if 4 <= ro - bo <= 22 and go - bo >= 2 and g - go >= 15:
            return 1
        return None

    accepted = []
    for start_x, start_y, end_x, end_y in sorted(
            (ln.tolist() for ln in lines[:, 0]),
            key=lambda ln: -math.hypot(ln[2] - ln[0], ln[3] - ln[1])):
        dx, dy = end_x - start_x, end_y - start_y
        length = math.hypot(dx, dy)
        offset = 5 * np.asarray((dy, -dx)) / length
        probes = np.asarray((start_x, start_y)) + np.linspace(0.1, 0.9, 7)[:, None] * (dx, dy)
        samples = np.rint(np.stack((probes + offset, probes - offset))).astype(int)
        if (samples.min() < 0 or samples[:, :, 0].max() >= 320
                or samples[:, :, 1].max() >= 180):
            continue
        left, right = blurred[samples[:, :, 1], samples[:, :, 0]].astype(int)
        for direction in (1, -1):
            votes = [classify(a, b) if direction == 1 else classify(b, a)
                     for a, b in zip(left, right)]
            for kind in (0, 1):
                if votes.count(kind) < 6:
                    continue
                pair = ((start_x, start_y), (end_x, end_y))
                if direction < 0:
                    pair = pair[::-1]
                accepted.append((kind, *(20 * c + 5 for xy in pair for c in xy),
                                 round(100 * votes.count(kind) / len(votes))))
                if len(accepted) == 2:
                    return tuple(accepted)
    return tuple(accepted)


def place_camera(truth, lens, view, model):
    x, y, yaw_deg = truth
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    lx, ly = lens
    heading = yaw_deg + math.degrees(view["theta_rad"])
    return {"optical_mm": [x + c * lx - s * ly, y + s * lx + c * ly, view["height_mm"]],
            "heading_deg": heading, "focal_px": model["fx"], "mount": model["mount"]}


class RenderedFeatures(LandmarkFeatures):
    def __init__(self, rig, vision, seed, renderer, detector, output, blackout):
        super().__init__(rig, vision=vision, seed=seed)
        self.renderer = renderer
        self.detector = FieldFeatures({}, detector=detector)
        self.output = output
        self.blackout = blackout
        self.frame_count = self.with_points = self.point_count = self.blacked_out = 0
        self.edge_count = 0
        self.projection_max_px = None
        self.error = None
        self.image_digest = sha256()
        if (self.model["fx"] != self.model["fy"] or self.model["k1"] or self.model["k2"]
                or (self.model["cx"], self.model["cy"]) != (319.5, 179.5)):
            raise ValueError("Blender uses the centred, square-pixel pinhole R37 profile")

    def observe(self, frame):
        timestamp = frame["timestamp_ms"]
        if timestamp < self._next_emit_ms or not self._view_ready() or self.error is not None:
            return None
        self._next_emit_ms = timestamp + self.period_ms
        if self.blackout and self.rig.clock[0] >= self.blackout:
            self.blacked_out += 1
            return (), ()
        try:
            return self._observe(frame, timestamp)
        except (RuntimeError, OSError, ValueError) as error:
            # The board runtime handles perception errors as loss of vision.
            # Retain the error so infrastructure failures cannot count as passes.
            self.error = str(error)
            raise

    def _observe(self, frame, timestamp):
        import numpy as np
        from PIL import Image
        truth = self._truth_at(timestamp)
        request = place_camera(truth, self._lens, self.view, self.model)
        if self.frame_count == 0:
            x, y, yaw_deg = truth
            yaw = math.radians(yaw_deg)
            c, s = math.cos(yaw), math.sin(yaw)
            lx, ly = self._lens
            body = [(lx, ly), (lx + 80, ly + 60), (lx - 55, ly - 30)]
            request["probe_mm"] = [(x + c * bx - s * by, y + s * bx + c * by, 0)
                                   for bx, by in body]
            expected = [body_to_pixel(self.model, self.arm, self.view, bx, by, 0)[:2]
                        for bx, by in body]
        result = self.renderer.render(request)
        if self.frame_count == 0:
            self.projection_max_px = max(math.dist(a, b) for a, b in
                                         zip(expected, result["probe_uv"], strict=True))
            if self.projection_max_px > 0.05:
                raise ValueError("Blender and firmware camera projection disagree")
            shutil.copyfile(self.renderer.output, self.output / "first.png")
        with Image.open(self.renderer.output) as source:
            rgb = np.asarray(source.convert("RGB"))
        self.image_digest.update(rgb.tobytes())
        points, _ = self.detector.observe({**frame, "image": rgb})
        edges = rendered_edges(rgb) if self.emit_edges else ()
        self.frame_count += 1
        self.with_points += bool(points)
        self.point_count += len(points)
        self.edge_count += len(edges)
        return points, edges


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--blender", required=True)
    parser.add_argument("--zone", type=int, choices=(1, 2), required=True)
    parser.add_argument("--task", default=TASK)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=4)
    parser.add_argument("--exposure", type=float, default=-2.6)
    parser.add_argument("--period-ms", type=int, default=100)
    parser.add_argument("--blackout-ms", type=int)
    parser.add_argument("--lane-gate", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--edges", action="store_true",
                        help="try host RGB lane and field edges in addition to R37 points")
    parser.add_argument("--all-landmarks", action="store_true",
                        help="also let the host core use ring centres and field corners")
    args = parser.parse_args(argv)
    if args.samples < 1 or args.period_ms < 20 or (
            args.blackout_ms is not None and args.blackout_ms < 1):
        parser.error("samples must be positive, period >=20 ms and blackout >0")
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    model = OnnxDetector(MODEL)
    with BlenderCamera(args.blender, out / "current.png", args.samples, args.exposure) as camera:
        def factory(rig, vision, seed):
            nonlocal features
            features = RenderedFeatures(rig, vision, seed, camera, model, out, args.blackout_ms)
            return features

        features = None
        config = {"ignore_lane_clearance": not args.lane_gate}
        if args.edges:
            config["locu.enabled_edge_kinds"] = 0b11
        if args.all_landmarks:
            config["locu.all_kinds"] = True
        scenario = run_scenario({"zone": args.zone, "task": args.task, "configure": config,
                                 "vision": {"enabled": True, "period_ms": args.period_ms,
                                            "edges": args.edges}},
                                record=out / "round.tlm", feature_factory=factory)
        summary = {
            "blender": camera.version, "cycles_samples": args.samples,
            "exposure_ev": args.exposure, "scene_sha256": sha256(SCENE.read_bytes()).hexdigest(),
            "model_sha256": model.model_sha256, "period_ms": args.period_ms,
            "rendered_frames": features.frame_count, "frames_with_points": features.with_points,
            "points": features.point_count, "edges": features.edge_count,
            "image_sha256": features.image_digest.hexdigest(),
            "projection_max_px": features.projection_max_px, "renderer_error": features.error,
            "blackout_ms": args.blackout_ms, "blacked_out_frames": features.blacked_out,
            "lane_gate": args.lane_gate,
            "round": scenario,
        }
    (out / "result.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n",
                                     encoding="utf-8")
    usable = (not features.error and features.with_points > 0 and scenario["fix"]["accepts"] > 0
              and not scenario["judge"]["violation"])
    expected = (scenario["outcome"] == "FAULT" and scenario["mission_fault"] == "POSE"
                and features.blacked_out > 0) if args.blackout_ms else (
                    scenario["clean"] and scenario["within_time_limit"]
                    and scenario["judge"]["park_margin_mm"] >= 0
                    and scenario["scored_picks"] == scenario["scored_places"] == 12)
    print(f"zone={args.zone} outcome={scenario['outcome']} fault={scenario['mission_fault']} "
          f"frames={features.frame_count} accepts={scenario['fix']['accepts']} result={out / 'result.json'}")
    return 0 if usable and expected else 1


if __name__ == "__main__":
    raise SystemExit(main())
