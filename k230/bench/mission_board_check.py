"""Exercise the CanMV mission perception service with a local protocol-v2 controller."""
import json
import os
import time

from app import config_gen
from app.cameras.camera_manager import CameraManager
from app.cameras.uvc_field import UvcFieldCamera
from app.link.protocol import PROTOCOL_VERSION, StreamParser, encode_control
from app.link.uart_adapter import UartAdapter
from app.perception.field_features import FieldFeatures
from app.perception.topface import MODEL_SHA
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
        self.first_preview = 0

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
                frames = self.camera.displayed_frames - self.first_preview
                perf = {"preview_frames": frames, "preview_fps": round(frames * 1000 / elapsed, 2),
                        "direct_rgb565": self.camera.direct_rgb565}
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
                self.first_preview = self.camera.displayed_frames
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
                self.last = {"point_count": len(packet["points"]), "age_ms": packet["age_ms"]}
            elif kind == "V":
                self.count(packet["status"])
                if packet["status"] == "OK" and packet["stable"]:
                    self.count("STABLE_OK")
                self.last = {key: packet[key] for key in (
                    "status", "reason", "raw_payload", "u_px", "v_px", "stable")}
        return len(data)

    def count(self, key):
        self.counts[key] = self.counts.get(key, 0) + 1


class PreviewFeatures(FieldFeatures):
    def __init__(self, cfg, camera, model_path):
        super().__init__(cfg, model_path=model_path)
        self.camera = camera

    def observe(self, frame):
        found = super().observe(frame)
        if found is not None:
            colors = ((255, 225, 0), (0, 255, 0), (50, 130, 255), (255, 50, 255))
            try:
                for kind, u10, v10, _score in found[0]:
                    frame["image"].draw_circle(u10 // 10, v10 // 10, 5, color=colors[kind])
                preview_text(frame["image"], 4, 4, "DRIVE | %d LANDMARKS" % len(found[0]))
                preview_text(frame["image"], 4, 21, "MAP POSE: WAITING FOR F407", AMBER)
                self.camera.show_frame(frame)
            except Exception as error:
                report("PREVIEW_ERROR", reason=str(error))
        return found


class BenchCamera(CameraManager):
    def __init__(self, config, field_usb, direct_rgb565=True):
        super().__init__(config, field_usb=field_usb)
        self.direct_rgb565 = direct_rgb565
        self.displayed_frames = 0

    def show_frame(self, frame):
        super().show_frame(frame)
        self.displayed_frames += 1

    def get_frame(self, camera_id, mode=None):
        if camera_id == "ARM":
            return self.get_task_frame("DRIVE")
        return super().get_frame(camera_id, mode)

    def get_task_frame(self, mode):
        try:
            role = self.camera_for_mode(mode)
            frame = super().get_frame("UVC")
            if frame is None:
                return None
            raw = frame["image"]
            if raw.width() * 360 != raw.height() * 640:
                raise ValueError("ARM UVC source must have a 16:9 active image")
            converted = conversion_error = None
            if self.direct_rgb565:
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
                    self.direct_rgb565 = False
                    report("CAPTURE_FALLBACK", reason=conversion_error)
            frame.update(image=converted, camera_id=role, width=640, height=360,
                         image_profile={"width": 640, "height": 360, "crop": False,
                                        "hmirror": False, "vflip": False, "rotation": 0,
                                        "pose_id": self.field_usb.pose_id})
            return frame
        except (OSError, RuntimeError) as error:
            if "JPEG decoder failed" not in str(error):
                raise
            return None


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
        color_id=1, ring_id=1, direct_rgb565=True):
    stages = sequence(color_id, ring_id)
    if stage != "ALL":
        stages = tuple(item for item in stages if item[0] == stage)
    if not stages or not 1 <= color_id <= 6 or not 1 <= ring_id <= 3:
        raise ValueError("Unknown stage or color/ring ID")
    if hold_seconds < 0 or (stage == "ALL" and not hold_seconds):
        raise ValueError("Whole-sequence preview needs a positive duration per stage")
    cfg = configuration()
    cfg.update(CAMERA_ARM_DEVICE=camera_name, CAMERA_QR_DEVICE=camera_name,
               CAMERA_IDS=(), PREVIEW=True, REPORT_INTERVAL_MS=750)
    cfg["MODE_CAMERA"]["DRIVE"] = "ARM"
    # Search the frame for ring candidates. Ring IDs need measured station profiles.
    cfg["RING_CONFIG"] = {"PROCESS": {"roi": (0, 0, 640, 360)},
                          "BUFFER": {"roi": (0, 0, 640, 360)}}
    camera = BenchCamera(cfg, field_usb=UvcFieldCamera(camera_name, "mission-board-check"),
                         direct_rgb565=direct_rgb565)
    features = PreviewFeatures(cfg, camera, r37_path)
    schedule = Schedule(stages, hold_seconds * 1000, camera)
    transport_config = {"enabled": True, "pins_verified": True, "uart_id": 0,
                        "tx_pin": 0, "rx_pin": 1}
    uart = UartAdapter(transport_config, transport=schedule)
    os.exitpoint(os.EXITPOINT_ENABLE)
    vision = build_vision(cfg, topface_root, emit=observe_log)
    if vision.topface_backend is None:
        vision.close()
        raise RuntimeError("Cannot run the mission check without TopFace")
    report("MODELS", r37=r37_path, topface=MODEL_SHA, hardware_uart=False)
    return run_loop(camera, vision, uart, cfg, features=features,
                    exitpoint=os.exitpoint, sleep_ms=time.sleep_ms, emit=observe_log,
                    annotate_preview=annotate_task)
