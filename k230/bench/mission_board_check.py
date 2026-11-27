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

    def __init__(self, stages, hold_ms):
        self.stages = stages
        self.hold_ms = hold_ms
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
            report("STAGE_END", name=self.stages[self.index][0], counts=self.counts,
                   mode_ack=self.acks.get(seq), last=self.last)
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
            for kind, u10, v10, _score in found[0]:
                frame["image"].draw_circle(u10 // 10, v10 // 10, 5, color=colors[kind])
            self.camera.show_frame(frame)
        return found


class BenchCamera(CameraManager):
    def get_frame(self, camera_id, mode=None):
        if camera_id == "ARM":
            return self.get_task_frame("DRIVE")
        return super().get_frame(camera_id, mode)

    def get_task_frame(self, mode):
        try:
            return super().get_task_frame(mode)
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
        color_id=1, ring_id=1):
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
    camera = BenchCamera(cfg, field_usb=UvcFieldCamera(camera_name, "mission-board-check"))
    features = PreviewFeatures(cfg, camera, r37_path)
    schedule = Schedule(stages, hold_seconds * 1000)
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
                    exitpoint=os.exitpoint, sleep_ms=time.sleep_ms, emit=observe_log)
