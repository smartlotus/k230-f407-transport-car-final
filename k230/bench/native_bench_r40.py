"""Exercise the production observation loop on CanMV using a memory UART."""
import gc
import os
import time

from k230.camera_manager import CameraManager
from k230.field_keypoints import KeypointLocalizer
from k230.main import run_loop
from k230.uart_adapter import UartAdapter
from k230.uvc_field import UvcFieldCamera
from ports.protocol import StreamParser, encode_fields

H = (1, 0, 0, 0, 1, 0, 0, 0, 1)
ANCHORS = [(0, 1010, 1010), (1, 1110, 1010)]
POINTS = [(0, 10., 10., .9), (1, 110., 10., .8)]


class MemoryUart:
    def __init__(self):
        self.input = b""
        self.sent = b""
        self.seq = 1
        self.last = time.ticks_add(time.ticks_ms(), -90)

    def any(self):
        now = time.ticks_ms()
        if not self.input and time.ticks_diff(now, self.last) >= 85:
            self.seq += 1
            self.input = encode_fields(("P", self.seq, 402, 1020, 986, 0, 0))
            self.last = now
        return len(self.input)

    def read(self, size):
        data = self.input[:size]
        self.input = self.input[size:]
        return data

    def write(self, data):
        self.sent += data
        return len(data)


def run(root, live=True):
    def detector(image):
        return POINTS

    config = {"profile_id": 402, "pose_id": "bench", "landmarks_mm": ANCHORS,
              "image_to_body_mm": H, "model_path": root + "/field_heatmap.kmodel"}
    loc = KeypointLocalizer(config, detector=None if live else detector)
    camera = CameraManager({"CAMERA_IDS": ()}, field_usb=UvcFieldCamera("openaicam#openaicam", "bench"))
    uart_config = {"enabled": True, "pins_verified": True, "uart_id": 2, "rx_pin": 0, "tx_pin": 1}
    port = MemoryUart()
    uart = UartAdapter(uart_config, port)
    events = []
    before = list(gc.sys_mmz())
    status = run_loop(camera, None, uart, {"DEFAULT_MODE": "IDLE", "CAMERA_IDS": ()},
        exitpoint=os.exitpoint, sleep_ms=time.sleep_ms, emit=events.append, max_iterations=96, localizer=loc)
    fixes = [row for row in StreamParser().feed(port.sent, time.ticks_ms()) if row["type"] == "L"]
    after = list(gc.sys_mmz())
    pose_errors = [event for event in events if event["event"] == "FIELD_POSE_UNAVAILABLE"]
    # A malformed MJPEG frame can be discarded while later frames still run.
    allowed = {"JPEG decoder failed."} if live else set()
    passed = (status["keypoint_localizer"]["inference"] >= 1 and not status["camera_cleanup_errors"]
              and before == after and all(event["reason"] in allowed for event in pose_errors))
    if not live:
        passed = passed and bool(fixes) and all((row["x_mm"], row["y_mm"]) == (1000, 1000) for row in fixes)
    return {"execution": "live_kmodel" if live else "synthetic_landmark", "passed": passed,
            "status": status, "fixes": fixes, "initial_mmz": before, "final_mmz": after,
            "events": pose_errors}
