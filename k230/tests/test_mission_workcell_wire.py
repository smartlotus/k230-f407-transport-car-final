"""Run the board configuration and actual workcell adapters through a memory UART."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import time

from app.cameras.camera_manager import CameraManager
from app.link.protocol import StreamParser, encode_control
from app.link.uart_adapter import UartAdapter
from app.perception.topface import TopFaceBackend
from app.runtime import run_loop
from bench.mission_service import build_vision, configuration
from test_camera_manager import Media, Sensor
from test_runtime_v2 import Wire
from test_topface_integration import Backend


PROFILE = dict(width=640, height=360, crop=False, hmirror=False, vflip=False,
               rotation=0, pose_id=None)
TASK = "156+123+516+231"
MODEL_CONFIG_ID = "a602c499"


def board(arm=2, qr=None, tx=11):
    return SimpleNamespace(CONFIG_ID=MODEL_CONFIG_ID, CAMERA_ARM_DEVICE=arm,
                           CAMERA_QR_DEVICE=qr, CAMERA_ARM_WIDTH_PX=640, CAMERA_ARM_HEIGHT_PX=360,
                           BOARD_K230_UART_ID=2, BOARD_K230_TX_PIN=tx,
                           BOARD_K230_RX_PIN=12, BOARD_VISION_BAUD=115200)


class Image:
    def width(self):
        return 640

    def height(self):
        return 360

    def to_grayscale(self):
        return self

    def find_qrcodes(self, **kwargs):
        return [SimpleNamespace(payload=lambda: TASK)]

    def find_blobs(self, thresholds, **kwargs):
        return [SimpleNamespace(rect=lambda: (300, 160, 20, 32))]

    def find_circles(self, **kwargs):
        return [SimpleNamespace(x=lambda: 318, y=lambda: 178, r=lambda: 14)]


class WorkcellSensor(Sensor):
    RGBP888 = 3

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.channels = []

    def set_pixformat(self, fmt, **kwargs):
        self.calls.append(("format", fmt, kwargs))

    def snapshot(self, *, timeout, auto_reboot, chn=0):
        self.channels.append(chn)
        return Image()


class WorkcellWireTests(unittest.TestCase):
    def setUp(self):
        WorkcellSensor.instances = []
        self.cfg = configuration(generated=board())
        self.cfg["RING_CONFIG"] = {"PROCESS": {
            "verified": True, "camera_id": "ARM", "image_profile": PROFILE,
            "roi": (0, 0, 640, 360), "id_rois": {2: (300, 150, 45, 50)},
        }}
        self.cfg["COLOR_CONFIG"] = {"RAW": {
            "thresholds": {1: (0, 100, 0, 127, 0, 127)}, "roi": (0, 0, 640, 360),
            "reference": (320, 180), "min_area": 10, "max_area": 1000,
        }}

    def run_modes(self, modes, backend, frames_per_mode=4, capture_age_ms=0):
        clock = [1000]

        def now():
            return clock[0]

        def sleep(_):
            clock[0] += 40

        script = [encode_control(1, "HELLO", 2, MODEL_CONFIG_ID)]
        for seq, (mode, target, station) in enumerate(modes, start=2):
            script.append(encode_control(seq, "MODE", mode, target, station))
            script.extend([b""] * (frames_per_mode - 1))
        media = Media()
        vision = build_vision(self.cfg, "models/topface" if backend else None,
                              make_backend=lambda _: backend, emit=lambda _: None)
        camera = CameraManager(self.cfg, sensor_factory=WorkcellSensor, media=media,
                               clock_ms=lambda: now() - capture_age_ms)
        wire = Wire(script)
        uart = UartAdapter(dict(self.cfg["UART"], enabled=True, pins_verified=True),
                           transport=wire, clock_ms=now)
        metrics = run_loop(camera, vision, uart, self.cfg, clock_ms=now, sleep_ms=sleep,
                           emit=lambda _: None, max_iterations=len(script))
        frames = StreamParser().feed(bytes(wire.output), now())
        self.assertTrue(any(frame.get("reason") == "HELLO_OK" for frame in frames))
        self.assertEqual(media.calls, ["init", "deinit"])
        self.assertEqual(metrics["uart_unsent_bytes_on_close"], 0)
        self.assertFalse(camera.started)
        if backend is not None:
            self.assertTrue(backend.closed)
        return [row for row in frames if row["type"] == "V"]

    def test_topface_color_ring_and_qr_on_one_sensor(self):
        backend = Backend()
        observations = self.run_modes((("COLOR", 1, "RAW"), ("TOP", 1, "BUFFER"),
                                      ("RING", 2, "PROCESS"), ("QR", None, None)), backend)
        self.assertEqual(len(WorkcellSensor.instances), 1)
        self.assertEqual(WorkcellSensor.instances[0].channels, [0] * 4 + [2] * 4 + [0] * 8)
        self.assertEqual(len(observations), 16)
        for (mode, center), offset in zip((("COLOR", (118, 121)), ("TOP", (118, 121)),
                                           ("RING", (318, 178)), ("QR", (None, None))), (0, 4, 8, 12)):
            rows = observations[offset:offset + 4]
            self.assertTrue(all(row["kind"] == mode for row in rows))
            self.assertEqual([row["stable"] for row in rows], [False, False, True, True])
            for row in rows[2:]:
                self.assertEqual(row["status"], "OK")
                self.assertEqual(row["camera_id"], "QR" if mode == "QR" else "ARM")
                self.assertEqual((row["u_px"], row["v_px"]), center)
                self.assertEqual(row["coord_frame"], "NONE" if mode == "QR" else "IMAGE_PX")
                self.assertEqual(row["image_profile"], PROFILE)
                self.assertEqual(row["raw_payload"], TASK if mode == "QR" else None)
                self.assertIsNone(row["x_mm"])
                self.assertIsNone(row["y_mm"])
                self.assertFalse(row["target_pose_valid"])
        self.assertEqual([row["frame_id"] for row in observations], list(range(1, 17)))

    def test_color_fallback_preserves_measurement_gate(self):
        backend = Backend()
        backend.result = {"capacity_state": "EMPTY", "detections": []}
        color = self.run_modes((("COLOR", 1, "RAW"),), backend)
        self.assertEqual(color[-1]["status"], "OK")
        self.assertEqual((color[-1]["u_px"], color[-1]["v_px"]), (310, 176))
        self.assertTrue(color[-1]["stable"])
        self.cfg["COLOR_CONFIG"] = {}
        missing = self.run_modes((("COLOR", 1, "RAW"), ("TOP", 1, "BUFFER")), None)
        self.assertEqual([row["status"] for row in missing], ["UNCALIBRATED"] * 4 + ["UNAVAILABLE"] * 4)
        self.assertTrue(all(row["u_px"] is None and not row["stable"] for row in missing))

    def test_ambiguous_topface_and_unbound_rings_stay_unusable(self):
        backend = Backend()
        backend.result = {"capacity_state": "OVER_CAPACITY", "detections": []}
        self.cfg["RING_CONFIG"]["PROCESS"]["camera_id"] = "QR"
        rows = self.run_modes((("COLOR", 1, "RAW"), ("RING", 2, "PROCESS")), backend)
        self.assertEqual([row["status"] for row in rows], ["UNAVAILABLE"] * 4 + ["UNCALIBRATED"] * 4)
        self.assertTrue(all(not row["stable"] for row in rows))
        self.assertIsNone(rows[-1]["target_id"])

    def test_two_hundred_mode_switches_restart_tracking(self):
        backend = Backend()
        modes = [("TOP", 1, "BUFFER"), ("RING", 2, "PROCESS")] * 100
        rows = self.run_modes(modes, backend, frames_per_mode=1)
        self.assertEqual(len(rows), 200)
        self.assertTrue(all(row["status"] == "OK" and not row["stable"] for row in rows))
        self.assertEqual(len(WorkcellSensor.instances), 1)

    def test_stale_capture_cannot_be_a_stable_task_observation(self):
        rows = self.run_modes((("TOP", 1, "BUFFER"), ("QR", None, None)),
                              Backend(), capture_age_ms=176)
        self.assertTrue(all(not row["stable"] and row["u_px"] is None for row in rows))
        self.assertTrue(all(row["reason"] == "STALE_TASK_FRAME" for row in rows[:4] + rows[6:7]))

    def test_topface_native_and_packed_paths_feed_the_same_model_tensor(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("numpy is used for the host CanMV tensor substitute")
        source = np.zeros((3, 360, 640), dtype=np.uint8)
        source[:, 21, 30] = (255, 66, 13)
        inputs = []
        backend = TopFaceBackend.__new__(TopFaceBackend)
        backend.closed = False
        backend.nn = SimpleNamespace(from_numpy=lambda array: array)
        backend.destination = None
        backend.builder = SimpleNamespace(run=lambda array, _: inputs.append(array))
        backend.kpu = SimpleNamespace(
            run=lambda: None, get_output_tensor=lambda _: SimpleNamespace(
                to_numpy=lambda: np.full((1, 1275, 50), -30, dtype=np.float32)))

        def packed():
            return SimpleNamespace(to_numpy_ref=lambda: source.transpose(1, 2, 0).copy())

        class PackedImage(Image):
            def to_numpy_ref(self):
                raise RuntimeError("packed image needs conversion")

            def to_rgb888(self):
                return packed()

        native = Image()
        native.to_numpy_ref = lambda: source
        with patch.object(time, "ticks_us", return_value=0, create=True), \
                patch.object(time, "ticks_diff", return_value=0, create=True):
            for frame in (native, PackedImage()):
                self.assertEqual(backend.infer(frame)["capacity_state"], "EMPTY")
        self.assertIs(inputs[0], source)
        self.assertTrue(inputs[1].flags["C_CONTIGUOUS"])
        np.testing.assert_array_equal(inputs[0], inputs[1])

    def test_configuration_keeps_unknown_uart_unavailable_and_maps_measured_pins(self):
        cfg = configuration(generated=board(arm=None, tx=None))
        self.assertEqual(cfg["CAMERA_IDS"], ())
        self.assertFalse(cfg["UART"]["enabled"])
        self.assertIsNone(cfg["UART"]["tx_pin"])
        verified = configuration(defaults=SimpleNamespace(UART={"enabled": True, "pins_verified": True}),
                                 generated=board(arm=2, qr=1))
        self.assertTrue(verified["UART"]["enabled"])
        self.assertTrue(verified["UART"]["pins_verified"])
        self.assertEqual(verified["CAMERA_IDS"], (2, 1))

    def test_uvc_shared_role_returns_a_640_by_360_packet(self):
        class Raw:
            def width(self):
                return 1280

            def height(self):
                return 720

            def to_rgb888(self, *, x_size, y_size):
                if (x_size, y_size) != (640, 360):
                    raise AssertionError("unexpected source size")
                return SimpleNamespace(to_rgb565=Image)

        uvc = SimpleNamespace(device="arm-uvc", pose_id="verified-pose", snapshot=Raw,
                              prepare=lambda: None, start=lambda: None, close=lambda: None)
        cfg = configuration(generated=board(arm="arm-uvc"))
        camera = CameraManager(cfg, field_usb=uvc, media=Media(), clock_ms=lambda: 100)
        camera.start()
        arm, qr = camera.get_task_frame("TOP"), camera.get_task_frame("QR")
        self.assertEqual((arm["camera_id"], qr["camera_id"]), ("ARM", "QR"))
        self.assertEqual((arm["frame_id"], qr["frame_id"]), (1, 2))
        self.assertEqual(arm["image_profile"], dict(PROFILE, pose_id="verified-pose"))
        camera.close()


if __name__ == "__main__":
    unittest.main()
