"""Exercise the CanMV mission perception service with a local protocol-v2 controller."""
import gc
import json
import os
import time

from app import config_gen
from app.cameras.camera_manager import CameraManager
from app.cameras.uvc_field import UvcFieldCamera
from app.link.protocol import PROTOCOL_VERSION, StreamParser, encode_control
from app.link.uart_adapter import UartAdapter
from app.perception.field_features import FieldFeatures
from app.perception.rgb_ai2d import ai2d_rgb_array, build_rgb_resize
from app.perception.topface import MODEL_SHA, TopFaceBackend
from app.runtime import run_loop
from bench.mission_service import build_vision, configuration

MATERIAL_COLORS = ("", "RED", "YELLOW", "BLUE", "GREEN", "BLACK", "LIGHT BLUE")
WHITE = (255, 255, 255)
AMBER = (255, 200, 60)
GREEN = (55, 255, 120)
CYAN = (65, 220, 255)


def preview_text(image, x, y, label, color=WHITE):
    label = label[:max(0, (image.width() - x - 6) // 8)]
    if label:
        image.draw_rectangle(x, y, len(label) * 8 + 6, 15, color=(0, 0, 0), fill=True)
        image.draw_string(x + 3, y + 3, label, color=color)


def annotate_task(frame, result, requested_target):
    image = frame["image"]
    mode, status = result["kind"], result["status"]
    for candidate in result.get("topface_detections", ()):
        x1, y1, x2, y2 = (int(value) for value in candidate["bbox_xyxy_visible"])
        if x2 <= x1 or y2 <= y1:
            continue
        color = AMBER if candidate["boundary_candidate"] else CYAN
        image.draw_rectangle(x1, y1, x2 - x1, y2 - y1, color=color, thickness=2)
        label = "%s %d%%" % (MATERIAL_COLORS[candidate["color_id"]], round(candidate["score"] * 100))
        preview_text(image, x1, max(0, y1 - 16), label, color)
    for candidate in result.get("ring_candidates", ()):
        u, v = candidate["center"]
        image.draw_cross(round(u), round(v), size=6, color=AMBER)
    stable = status == "OK" and result.get("stable", False)
    if status == "OK" and result.get("u_px") is not None and result.get("v_px") is not None:
        image.draw_cross(round(result["u_px"]), round(result["v_px"]), size=9,
                         thickness=2, color=GREEN if stable else WHITE)
    label = mode
    if requested_target is not None:
        target = str(requested_target) if mode == "RING" else MATERIAL_COLORS[requested_target]
        label += " " + target
    label += " | " + ("STABLE" if stable else status)
    preview_text(image, 4, 4, label, GREEN if stable else WHITE)
    if result.get("reason"):
        preview_text(image, 4, 21, result["reason"], AMBER)
    elif mode == "QR" and result.get("raw_payload"):
        preview_text(image, 4, 21, result["raw_payload"])


def sequence(color_id, ring_id):
    return (
        ("OUTBOUND", "DRIVE", None, None),
        ("TASK_CODE", "QR", None, None),
        ("BATCH1_RAW", "COLOR", color_id, "RAW"),
        ("BATCH1_PROCESS_DROP", "RING", ring_id, "PROCESS"),
        ("BATCH1_PROCESS_PICK", "COLOR", color_id, "PROCESS"),
        ("BATCH1_BUFFER_BASE", "RING", ring_id, "BUFFER"),
        ("BATCH2_RAW", "COLOR", color_id, "RAW"),
        ("BATCH2_PROCESS_DROP", "RING", ring_id, "PROCESS"),
        ("BATCH2_PROCESS_PICK", "COLOR", color_id, "PROCESS"),
        ("BATCH2_BUFFER_STACK", "TOP", color_id, "BUFFER"),
        ("RETURN", "DRIVE", None, None),
    )


def report(event, **fields):
    print("MISSION_CHECK", json.dumps(dict(fields, event=event)))


def verify_packed_ai2d(picture):
    """Require identical frozen-model input bytes from one captured frame."""
    import nncase_runtime as nn
    from ulab import numpy as np

    rgb = picture.to_rgb888()
    pixels = rgb.to_numpy_ref()
    for width, height, pad_rows in ((160, 96, 3), (320, 192, 6)):
        output = np.zeros((1, 3, height, width), dtype=np.uint8)
        destination = nn.from_numpy(output)
        results = []
        for packed in (False, True):
            ai2d, builder = build_rgb_resize(nn, np, (640, 360), (width, height), pad_rows, packed)
            source = ai2d_rgb_array(pixels, 640, 360, packed)
            builder.run(nn.from_numpy(source), destination)
            results.append(destination.to_numpy().tobytes())
        matches = results[0] == results[1]
        report("AI2D_PARITY", model_input=[1, 3, height, width], exact=matches)
        if not matches:
            raise ValueError("Packed AI2D changes frozen KModel input bytes")


class StageProfile:
    """Fixed 5 ms bins keep profiling memory bounded on MicroPython."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.stages = {}

    def add(self, stage, elapsed_ms):
        if elapsed_ms < 0:
            return
        samples, total, bins = self.stages.get(stage, (0, 0, None))
        if bins is None:
            bins = [0] * 202
        bins[min(201, (elapsed_ms + 4) // 5)] += 1
        self.stages[stage] = samples + 1, total + elapsed_ms, bins

    def summary(self):
        result = {}
        for stage, (samples, total, bins) in self.stages.items():
            remaining = (95 * samples + 99) // 100
            for index, count in enumerate(bins):
                remaining -= count
                if remaining <= 0:
                    break
            result[stage] = {"samples": samples, "mean_ms": round(total / samples, 2),
                             "p95_ms_upper": index * 5 if index < 201 else None}
        return result


class Schedule:
    """CanMV-side serial transport for the bench. No machine.UART is opened."""

    def __init__(self, stages, hold_ms, camera=None):
        self.stages = stages
        self.hold_ms = hold_ms
        self.camera = camera
        self.rx = encode_control(1, "HELLO", PROTOCOL_VERSION, config_gen.CONFIG_ID)
        self.parser = StreamParser()
        self.acks = {}
        self.index = -1
        self.started = None
        self.counts = {}
        self.last = None
        self.stop_sent = False

    def any(self):
        if self.rx or self.stop_sent:
            return len(self.rx)
        now = time.ticks_ms()
        if self.started is not None and (not self.hold_ms or
                time.ticks_diff(now, self.started) < self.hold_ms):
            return 0
        if self.index >= 0:
            seq = self.index + 2
            perf = {}
            if self.camera is not None:
                elapsed = time.ticks_diff(now, self.started)
                frames = self.camera.displayed_frames
                valid = self.counts.get("K_WITH_FEATURES", self.counts.get("OK", 0))
                perf = {"elapsed_ms": elapsed, "display_submissions": frames,
                        "display_submit_fps": round(frames * 1000 / elapsed, 2),
                        "capture_fps": round(self.camera.captured_frames * 1000 / elapsed, 2),
                        "capture_drops": self.camera.capture_drops,
                        "valid_hz": round(valid * 1000 / elapsed, 2),
                        "stable_hz": round(self.counts.get("STABLE_OK", 0) * 1000 / elapsed, 2),
                        "capture_path": self.camera.capture_path,
                        "packed_ai2d": self.camera.packed_ai2d,
                        "road_hits": self.camera.road_hits,
                        "road_errors": self.camera.road_errors,
                        "roadnet_runs": self.camera.roadnet_runs,
                        "profile": self.camera.profile.summary()}
                if hasattr(gc, "mem_free"):
                    perf["python_heap_free_bytes"] = gc.mem_free()
            report("STAGE_END", name=self.stages[self.index][0], counts=self.counts,
                   mode_ack=self.acks.get(seq), last=self.last, **perf)
        self.index += 1
        seq = self.index + 2
        if self.index == len(self.stages):
            self.rx = encode_control(seq, "STOP")
            self.stop_sent = True
        else:
            name, mode, target, station = self.stages[self.index]
            self.started = now
            self.counts = {}
            self.last = None
            if self.camera is not None:
                self.camera.reset_stage_profile()
            report("STAGE", name=name, mode=mode, target=target, station=station)
            self.rx = encode_control(seq, "MODE", mode, target, station)
        return len(self.rx)

    def read(self, count):
        data, self.rx = self.rx[:count], self.rx[count:]
        return data

    def write(self, data):
        for packet in self.parser.feed(data, time.ticks_ms()):
            kind = packet["type"]
            if kind == "A":
                seq = packet["command_seq"]
                if seq:
                    self.acks[seq] = packet["reason"]
                    report("ACK", seq=seq, status=packet["status"], reason=packet["reason"])
            elif kind == "K":
                self.count("K")
                if packet["points"]:
                    self.count("K_WITH_POINTS")
                if packet["edges"]:
                    self.count("K_WITH_EDGES")
                if packet["points"] or packet["edges"]:
                    self.count("K_WITH_FEATURES")
                self.last = {"point_count": len(packet["points"]), "edge_count": len(packet["edges"]),
                             "age_ms": packet["age_ms"]}
            elif kind == "V":
                self.count(packet["status"])
                if packet["status"] == "OK" and packet["stable"]:
                    self.count("STABLE_OK")
                self.last = {key: packet[key] for key in (
                    "status", "reason", "raw_payload", "u_px", "v_px", "stable")}
        return len(data)

    def count(self, key):
        self.counts[key] = self.counts.get(key, 0) + 1


class BenchFeatures(FieldFeatures):
    def __init__(self, cfg, camera, model_path, road_boundary=None, road_interval=3):
        super().__init__(cfg, model_path=model_path)
        self.camera = camera
        self.road_boundary = road_boundary
        self.road_interval = road_interval
        self.road_countdown = 0

    def start(self):
        super().start()
        if self.road_boundary is not None:
            self.road_boundary.start()

    def measure_road(self, frame):
        if self.road_countdown:
            self.road_countdown -= 1
            return
        self.road_countdown = self.road_interval - 1
        start = time.ticks_ms()
        before = self.road_boundary.inferences
        try:
            frame["road_edges"] = self.road_boundary.detect(frame["image"])
            if frame["road_edges"]:
                self.camera.road_hits += 1
        except (ValueError, RuntimeError, AttributeError, TypeError, OSError) as error:
            self.camera.road_errors += 1
            if self.camera.road_errors == 1:
                report("ROAD_ERROR", reason=str(error))
        finally:
            self.camera.roadnet_runs += self.road_boundary.inferences - before
            self.camera.profile.add("road_boundary", time.ticks_diff(time.ticks_ms(), start))

    def preview(self, frame, found):
        # This hook runs after the localization packet has been sent.
        if self.road_boundary is not None:
            self.measure_road(frame)
        if not self.camera.preview_due(frame):
            return
        started = time.ticks_ms()
        picture = frame["image"]
        colors = ((255, 225, 0), (0, 255, 0), (50, 130, 255), (255, 50, 255))
        for kind, u10, v10, _score in found[0]:
            picture.draw_circle(u10 // 10, v10 // 10, 5, color=colors[kind])
        for _kind, u1, v1, u2, v2, _score in frame.get("road_edges", ()):
            picture.draw_line(u1 // 10, v1 // 10, u2 // 10, v2 // 10, color=CYAN, thickness=2)
        preview_text(picture, 4, 4, "DRIVE | %d LANDMARKS" % len(found[0]))
        preview_text(picture, 4, 21, "MAP POSE: WAITING FOR F407", AMBER)
        if self.road_boundary is not None:
            edges = frame.get("road_edges")
            status = "SKIPPED" if edges is None else "%d EDGES" % len(edges)
            preview_text(picture, 4, 38, "%s | %s" % (self.road_boundary.mode.upper(), status), CYAN)
        self.camera.profile.add("overlay", time.ticks_diff(time.ticks_ms(), started))
        self.camera.show_frame(frame)

    def close(self):
        try:
            if self.road_boundary is not None:
                self.road_boundary.close()
        finally:
            super().close()


class BenchCamera(CameraManager):
    def __init__(self, config, field_usb, direct_rgb565=True, capture_path=None,
                 preview_fps_limit=0, packed_ai2d=False):
        super().__init__(config, field_usb=field_usb)
        self.capture_path = capture_path or ("direct" if direct_rgb565 else "software")
        self.preview = config.get("PREVIEW", False)
        self.packed_ai2d = packed_ai2d
        self.preview_interval_ms = (1000 + preview_fps_limit - 1) // preview_fps_limit if preview_fps_limit else 0
        self.profile = StageProfile()
        self.csc = None
        self.reset_stage_profile()

    def reset_stage_profile(self):
        self.profile.reset()
        self.last_display = None
        self.displayed_frames = 0
        self.captured_frames = 0
        self.capture_drops = 0
        self.road_hits = 0
        self.road_errors = 0
        self.roadnet_runs = 0

    def start(self):
        if self.capture_path == "hardware" and self.csc is None:
            from nonai2d import CSC
            self.csc = CSC(CSC.PIXEL_FORMAT_RGB_565)
        super().start()
        if self.packed_ai2d:
            for _ in range(8):
                frame = self.get_task_frame("DRIVE")
                if frame is not None:
                    verify_packed_ai2d(frame["image"])
                    gc.collect()
                    return
                time.sleep_ms(5)
            raise RuntimeError("No usable USB frame for packed AI2D parity")

    def preview_due(self, frame):
        if not self.preview or not self.display_started:
            return False
        if "preview_due" not in frame:
            frame["preview_due"] = (self.last_display is None or
                                    time.ticks_diff(time.ticks_ms(), self.last_display) >= self.preview_interval_ms)
        return frame["preview_due"]

    def show_frame(self, frame):
        if not self.preview_due(frame):
            return
        started = time.ticks_ms()
        super().show_frame(frame)
        self.last_display = started
        self.profile.add("display", time.ticks_diff(time.ticks_ms(), started))
        self.displayed_frames += 1

    def annotate(self, frame, result, target):
        if self.preview_due(frame):
            started = time.ticks_ms()
            annotate_task(frame, result, target)
            self.profile.add("overlay", time.ticks_diff(time.ticks_ms(), started))

    def get_frame(self, camera_id, mode=None):
        if camera_id == "ARM":
            return self.get_task_frame("DRIVE")
        return super().get_frame(camera_id, mode)

    def get_task_frame(self, mode):
        try:
            role = self.camera_for_mode(mode)
            started = time.ticks_ms()
            frame = super().get_frame("UVC")
            self.profile.add("snapshot", time.ticks_diff(time.ticks_ms(), started))
            if frame is None:
                self.capture_drops += 1
                return None
            raw = frame["image"]
            started = time.ticks_ms()
            converted = conversion_error = None
            if self.csc is not None:
                rgb565 = self.csc.convert(raw, timeout_ms=100)
                if rgb565 is None:
                    self.capture_drops += 1
                    return None
                try:
                    if rgb565.width() * 360 != rgb565.height() * 640:
                        raise ValueError("Hardware UVC source must have a 16:9 active image")
                    converted = rgb565.to_rgb565(x_size=640, y_size=360)
                finally:
                    # The CSC can only reuse its media buffers after release.
                    release = getattr(rgb565, "__del__", None)
                    if release is not None:
                        release()
            elif raw.width() * 360 != raw.height() * 640:
                raise ValueError("ARM UVC source must have a 16:9 active image")
            elif self.capture_path == "direct":
                try:
                    converted = raw.to_rgb565(x_size=640, y_size=360)
                    if (converted.width(), converted.height()) != (640, 360):
                        raise ValueError("Unexpected size from direct RGB565 conversion")
                except (AttributeError, TypeError, ValueError, RuntimeError, OSError) as error:
                    converted = None
                    conversion_error = str(error)
            if converted is None:
                converted = raw.to_rgb888(x_size=640, y_size=360).to_rgb565()
                if conversion_error is not None:
                    self.capture_path = "software"
                    report("CAPTURE_FALLBACK", reason=conversion_error)
            if (converted.width(), converted.height()) != (640, 360):
                raise ValueError("UVC resize did not produce 640x360")
            self.profile.add("convert", time.ticks_diff(time.ticks_ms(), started))
            self.captured_frames += 1
            frame.update(image=converted, camera_id=role, width=640, height=360,
                         image_profile={"width": 640, "height": 360, "crop": False,
                                        "hmirror": False, "vflip": False, "rotation": 0,
                                        "pose_id": self.field_usb.pose_id})
            return frame
        except (OSError, RuntimeError) as error:
            if "JPEG decoder failed" not in str(error):
                raise
            self.capture_drops += 1
            return None

    def close(self):
        csc, self.csc = self.csc, None
        if csc is None:
            super().close()
            return
        capture_errors = []
        try:
            self.field_usb.close()
        except Exception as error:
            capture_errors.append(str(error))
        try:
            csc.destroy()
        except Exception as error:
            capture_errors.append(str(error))
        finally:
            super().close()
            self.close_errors.extend(capture_errors)


def observe_log(value):
    if value.get("event") != "OBSERVATION":
        report("RUNTIME", detail=value)
        return
    obs = value["observation"]
    report("OBS", mode=obs.get("kind"), status=obs.get("status"),
           reason=obs.get("reason"), backend=obs.get("detector_backend"),
           task_code=obs.get("raw_payload"), pixel=[obs.get("u_px"), obs.get("v_px")],
           top_count=len(obs.get("topface_detections", ())),
           colors=[item["color_id"] for item in obs.get("topface_detections", ())],
           ring_count=len(obs.get("ring_candidates", ())))


def run(camera_name, r37_path, topface_root, stage="ALL", hold_seconds=8,
        color_id=1, ring_id=1, direct_rgb565=True, capture_path=None, preview=True,
        r37_row_max=True, road_mode="off", roadnet_path=None, road_interval=3,
        preview_fps_limit=0, packed_ai2d=False):
    stages = sequence(color_id, ring_id)
    if stage != "ALL":
        stages = tuple(item for item in stages if item[0] == stage)
    if not stages or not 1 <= color_id <= 6 or not 1 <= ring_id <= 3:
        raise ValueError("Unknown stage or color/ring ID")
    if hold_seconds < 0 or (stage == "ALL" and not hold_seconds):
        raise ValueError("Whole-sequence preview needs a positive duration per stage")
    if capture_path is None:
        capture_path = "direct" if direct_rgb565 else "software"
    if capture_path not in ("software", "direct", "hardware"):
        raise ValueError("Unknown USB capture path")
    if road_mode not in ("off", "classical", "roadnet") or road_interval < 1:
        raise ValueError("Invalid road boundary options")
    if type(preview_fps_limit) is not int or not 0 <= preview_fps_limit <= 30:
        raise ValueError("Preview FPS limit must be an integer in 0..30")
    road_boundary = None
    if road_mode != "off" and any(item[1] == "DRIVE" for item in stages):
        from app.perception.road_boundary import RoadBoundary
        road_boundary = RoadBoundary(road_mode, roadnet_path, packed_ai2d=packed_ai2d)
    cfg = configuration()
    cfg.update(CAMERA_ARM_DEVICE=camera_name, CAMERA_QR_DEVICE=camera_name,
               CAMERA_IDS=(), PREVIEW=preview, REPORT_INTERVAL_MS=750, R37_ROW_MAX=r37_row_max,
               R37_PACKED_AI2D=packed_ai2d)
    cfg["MODE_CAMERA"]["DRIVE"] = "ARM"
    # Search the frame for ring candidates. Ring IDs need measured station profiles.
    cfg["RING_CONFIG"] = {"PROCESS": {"roi": (0, 0, 640, 360)},
                          "BUFFER": {"roi": (0, 0, 640, 360)}}
    camera = BenchCamera(cfg, field_usb=UvcFieldCamera(camera_name, "mission-board-check",
                         hardware_decode=capture_path == "hardware"), capture_path=capture_path,
                         preview_fps_limit=preview_fps_limit, packed_ai2d=packed_ai2d)
    features = BenchFeatures(cfg, camera, r37_path, road_boundary, road_interval)
    schedule = Schedule(stages, hold_seconds * 1000, camera)
    transport_config = {"enabled": True, "pins_verified": True, "uart_id": 0,
                        "tx_pin": 0, "rx_pin": 1}
    uart = UartAdapter(transport_config, transport=schedule)
    os.exitpoint(os.EXITPOINT_ENABLE)
    make_backend = (lambda path: TopFaceBackend(path, packed_ai2d=True)) if packed_ai2d else None
    vision = build_vision(cfg, topface_root, make_backend=make_backend, emit=observe_log)
    if vision.topface_backend is None:
        vision.close()
        raise RuntimeError("Cannot run the mission check without TopFace")
    report("MODELS", r37=r37_path, topface=MODEL_SHA, hardware_uart=False,
           capture_path=capture_path, preview=preview, road_mode=road_mode,
           road_interval=road_interval, r37_row_max=r37_row_max, preview_fps_limit=preview_fps_limit,
           packed_ai2d=packed_ai2d)
    return run_loop(camera, vision, uart, cfg, features=features,
                    exitpoint=os.exitpoint, sleep_ms=time.sleep_ms, emit=observe_log,
                    annotate_preview=camera.annotate, preview_features=features.preview,
                    profile=camera.profile.add)
