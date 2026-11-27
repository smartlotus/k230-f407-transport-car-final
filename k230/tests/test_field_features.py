"""M2-1: field feature decode/to_source/observe and DRIVE-mode wiring."""
import importlib.util
import random
import sys
import types
import unittest
from pathlib import Path

from app.link.protocol import StreamParser, encode_control
from app.link.uart_adapter import UartAdapter
from app.perception.field_features import FieldFeatures, decode, to_source
from app.runtime import run_loop

ROOT = Path(__file__).resolve().parents[2]
LEGACY = ROOT / "firmware" / "legacy" / "Transport_car" / "K230" / "k230_transport_mvp"

UART = dict(enabled=True, pins_verified=True, uart_id=2, tx_pin=11, rx_pin=12, max_write_bytes=256)


def _legacy_decode():
    """Load the frozen legacy decoder by path; it must not be modified."""
    pkg = types.ModuleType("k230_transport_mvp")
    pkg.__path__ = [str(LEGACY)]
    sys.modules.setdefault("k230_transport_mvp", pkg)
    sub = types.ModuleType("k230_transport_mvp.k230")
    sub.__path__ = [str(LEGACY / "k230")]
    sys.modules["k230_transport_mvp.k230"] = sub
    spec = importlib.util.spec_from_file_location(
        "k230_transport_mvp.k230.field_keypoints",
        LEGACY / "k230" / "field_keypoints.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.decode


class _Plane:
    __slots__ = ("_d",)

    def __init__(self, data):
        self._d = data

    def __getitem__(self, key):
        row, col = key
        return self._d[row][col]


class _Planes:
    __slots__ = ("_d",)

    def __init__(self, data):
        self._d = data

    def __getitem__(self, index):
        return _Plane(self._d[index])


class _Logits:
    """numpy/ulab-free tensor: logits[0][plane][row, col] -> float."""

    __slots__ = ("_d",)

    def __init__(self, data):
        self._d = data

    def __getitem__(self, index):
        return _Planes(self._d[index])


def _tensor(rng, style):
    data = []
    for _ in range(12):
        plane = []
        for _ in range(24):
            row = []
            for _ in range(40):
                if style == "sparse":
                    value = rng.uniform(-0.05, 2.5) if rng.random() < 0.04 else rng.uniform(-5, -1)
                elif style == "dense":
                    value = rng.uniform(-1, 3)
                else:  # mixed with non-finite and ties
                    pick = rng.random()
                    if pick < 0.03:
                        value = float("nan")
                    elif pick < 0.05:
                        value = float("inf") if rng.random() < 0.5 else float("-inf")
                    elif pick < 0.08:
                        value = -0.200670695  # exactly at threshold
                    else:
                        value = rng.uniform(-4, 4)
                row.append(value)
            plane.append(row)
        data.append(plane)
    if style == "ties":
        for plane in data[:4]:
            for row in range(10, 13):
                for col in range(10, 13):
                    plane[row][col] = 1.5  # 3x3 plateau: strict > keeps all of them
    if style == "mixed":
        # Force a plateau plus non-finite neighbours around a peak.
        for kind in range(4):
            data[kind * 2 + 4][10][10] = float("nan")
            data[kind * 2 + 5][10][10] = 0.4
            for row in range(9, 12):
                for col in range(9, 12):
                    data[kind][row][col] = 2.0
    return [data]


class DecodeTests(unittest.TestCase):
    def test_row_reduction_preserves_full_decoder_results(self):
        def row_max(plane, axis):
            self.assertEqual(axis, 1)
            return [max(plane[row, col] for col in range(40)) for row in range(24)]

        for style in ("sparse", "dense", "ties", "mixed"):
            for seed in range(8):
                with self.subTest(style=style, seed=seed):
                    logits = _Logits(_tensor(random.Random(seed), style))
                    self.assertEqual(decode(logits, row_max=row_max), decode(logits))

    def test_decode_matches_frozen_legacy_on_random_tensors(self):
        legacy = _legacy_decode()
        rng = random.Random(20261204)
        styles = ("sparse", "dense", "mixed", "ties")
        for index in range(330):
            style = styles[index % len(styles)]
            logits = _Logits(_tensor(rng, style))
            expected = legacy(logits)
            actual = decode(logits)
            self.assertEqual(actual, expected, "case %d style %s" % (index, style))

    def test_decode_threshold_parameter(self):
        logits = _Logits(_tensor(random.Random(7), "dense"))
        self.assertEqual(decode(logits, threshold=1e9), [])
        self.assertTrue(decode(logits, threshold=-1e9))
        strict = decode(logits, threshold=2.5)
        loose = decode(logits, threshold=-1e9)
        self.assertLessEqual(len(strict), len(loose))


class ToSourceTests(unittest.TestCase):
    """Golden vectors for the contract in docs/contracts/protocol-v2.md section 6."""

    def test_golden_vectors(self):
        cases = [
            ((0.0, 0.0), (1.5, -10.5)),
            ((20.0, 3.0), (81.5, 1.5)),     # first content row -> source row 1.5
            ((40.0, 48.0), (161.5, 181.5)),
            ((80.25, 50.5), (322.5, 191.5)),
            ((159.9, 92.0), (641.1, 357.5)),
            ((10.0, 95.9), (41.5, 373.1)),   # bottom pad row maps below the frame
        ]
        for (xm, ym), (eu, ev) in cases:
            u, v = to_source(xm, ym)
            self.assertAlmostEqual(u, eu, places=9, msg=(xm, ym))
            self.assertAlmostEqual(v, ev, places=9, msg=(xm, ym))

    def test_corner_formula_is_rejected_by_bias(self):
        # The corner convention misses the half-pixel alignment and the 3 pad rows.
        u, v = to_source(40.0, 48.0)
        self.assertNotAlmostEqual(u, 160.0)
        self.assertNotAlmostEqual(v, 180.0)


class _Detector:
    def __init__(self, rows):
        self.rows = list(rows)
        self.images = []

    def __call__(self, image):
        self.images.append(image)
        return self.rows


def _frame(image="img", camera_id="ARM", simulated=False):
    return {"image": image, "camera_id": camera_id, "frame_id": 1,
            "timestamp_ms": 0, "is_simulated": simulated}


class ObserveTests(unittest.TestCase):
    def test_observe_returns_k_frame_rows_in_0_1px_units(self):
        image = object()
        detector = _Detector([(0, 40.0, 48.0, 0.9), (1, 200.0, 10.0, 0.5),
                              (2, -50.0, 200.0, 0.99), (3, 80.25, 50.5, 0.1234)])
        features = FieldFeatures({}, detector=detector)
        points, edges = features.observe(_frame(image=image))
        self.assertEqual(edges, ())
        # (kind, u10, v10, score100) sorted by score desc; u/v clamped to the frame.
        self.assertEqual(points, (
            (2, 0, 3599, 99), (0, 1615, 1815, 90),
            (1, 6399, 295, 50), (3, 3225, 1915, 12)))
        self.assertEqual(detector.images, [image])

    def test_observe_rejects_foreign_and_simulated_frames(self):
        detector = _Detector([(0, 40.0, 48.0, 0.9)])
        features = FieldFeatures({}, detector=detector)
        self.assertIsNone(features.observe(_frame(camera_id="QR")))
        self.assertIsNone(features.observe(_frame(camera_id=2)))
        self.assertIsNone(features.observe(_frame(simulated=True)))
        self.assertIsNone(features.observe(None))
        self.assertIsNone(features.observe({}))
        self.assertEqual(detector.images, [])

    def test_observe_caps_points_and_skips_bad_kinds(self):
        rows = [(kind % 4, 40.0, 48.0, 0.9 - kind * 0.01) for kind in range(20)]
        rows.append((7, 40.0, 48.0, 0.99))
        features = FieldFeatures({}, detector=_Detector(rows))
        points, _ = features.observe(_frame())
        self.assertEqual(len(points), 12)
        self.assertTrue(all(0 <= kind <= 3 for kind, *_ in points))
        self.assertTrue(all(isinstance(v, int) for row in points for v in row))

    def test_observe_output_ranges(self):
        extreme = [(0, -1e6, 1e6, 2.0), (1, 1e6, -1e6, -3.0)]
        features = FieldFeatures({}, detector=_Detector(extreme))
        points, _ = features.observe(_frame())
        for kind, u, v, score in points:
            self.assertTrue(0 <= u <= 6399 and 0 <= v <= 3599)
            self.assertTrue(0 <= score <= 100)


class _Wire:
    def __init__(self, script=()):
        self.script = list(script)
        self.incoming = b""
        self.output = bytearray()

    def any(self):
        if not self.incoming and self.script:
            self.incoming = self.script.pop(0)
        return len(self.incoming)

    def read(self, count):
        data, self.incoming = self.incoming[:count], self.incoming[count:]
        return data

    def write(self, data):
        self.output.extend(data)
        return len(data)

    def deinit(self):
        pass


class _Camera:
    close_errors = []

    def __init__(self, clock):
        self.clock, self.frame = clock, 0

    def start(self):
        pass

    def camera_for_mode(self, mode):
        return 2

    def get_frame(self, camera_id):
        self.frame += 1
        return {"camera_id": camera_id, "frame_id": self.frame,
                "timestamp_ms": self.clock(), "image": ("img", self.frame),
                "is_simulated": False}

    def close(self):
        pass


class _Vision:
    def detect(self, mode, frame, target_id=None, station=None):
        return {"status": "NOT_FOUND", "kind": mode, "camera_id": frame["camera_id"],
                "frame_id": frame["frame_id"], "timestamp_ms": frame["timestamp_ms"],
                "target_id": target_id, "coord_frame": "NONE", "stable": False,
                "is_simulated": False, "station": station}


class _SpyFeatures(FieldFeatures):
    def __init__(self, detector):
        super().__init__({}, detector=detector)
        self.starts = self.closes = 0
        self.seen_images = []

    def start(self):
        self.starts += 1
        super().start()

    def observe(self, frame):
        found = super().observe(frame)
        if found is not None:
            self.seen_images.append(frame["image"])
        return found

    def close(self):
        self.closes += 1
        super().close()


class DriveCycleTests(unittest.TestCase):
    def test_mode_cycle_uses_fresh_arm_frames_and_clean_lifecycle(self):
        detector = _Detector([(0, 40.0, 48.0, 0.9)])
        features = _SpyFeatures(detector)
        now = [1000]

        def clock():
            return now[0]

        def sleep(ms):
            now[0] += 40

        script = [encode_control(seq, "MODE", mode) for seq, mode in
                  enumerate(("DRIVE", "QR", "COLOR", "RING", "TOP", "DRIVE"), 1)]
        wire = _Wire(script)
        uart = UartAdapter(dict(UART), transport=wire, clock_ms=clock)
        preview_ids = []

        def annotate(frame, found):
            # A slow overlay must run after this exact frame's K packet is sent.
            output = StreamParser().feed(bytes(wire.output), clock())
            self.assertEqual(output[-1]["type"], "K")
            self.assertEqual(output[-1]["frame_id"], frame["frame_id"])
            self.assertTrue(found[0])
            preview_ids.append(frame["frame_id"])

        run_loop(_Camera(clock), _Vision(), uart,
                 {"DEFAULT_MODE": "IDLE"}, clock_ms=clock, sleep_ms=sleep,
                 emit=lambda event: None, max_iterations=14, features=features,
                 preview_features=annotate)
        frames = StreamParser().feed(bytes(wire.output), now[0])
        kframes = [f for f in frames if f["type"] == "K"]
        self.assertEqual(features.starts, 1)
        self.assertEqual(features.closes, 1)
        # Every DRIVE iteration produced exactly one K frame with fresh pixels.
        self.assertGreaterEqual(len(kframes), 2)  # first DRIVE plus the second DRIVE stint
        ids = [f["frame_id"] for f in kframes]
        self.assertEqual(ids, sorted(set(ids)))
        self.assertEqual(preview_ids, ids)
        for f in kframes:
            self.assertEqual([tuple(p) for p in f["points"]], [(0, 1615, 1815, 90)])
            self.assertEqual(f["edges"], [])
            self.assertTrue(0 <= f["age_ms"] <= 250)
        # Detector ran once per DRIVE observation and saw the ARM frames only.
        self.assertEqual(len(features.seen_images), len(kframes))
        self.assertTrue(all(image[0] == "img" for image in features.seen_images))
        # Task modes still emit V frames between the two DRIVE stints.
        kinds = [f["kind"] for f in frames if f["type"] == "V"]
        self.assertIn("QR", kinds)
        self.assertIn("COLOR", kinds)


class StartTests(unittest.TestCase):
    def test_start_without_model_path_fails_clearly(self):
        features = FieldFeatures({})
        with self.assertRaises(ValueError):
            features.start()

    def test_detector_bypasses_kpu_setup(self):
        features = FieldFeatures({}, detector=_Detector([]))
        features.start()
        features.close()


if __name__ == "__main__":
    unittest.main()
