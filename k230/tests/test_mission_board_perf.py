import sys
import types
import unittest
from unittest.mock import patch

from app.perception.road_boundary import boundary_rows, rgb_label, roadnet_label
from bench import mission_board_check as bench


class PackedAi2dTests(unittest.TestCase):
    def test_live_parity_guard_accepts_matching_layouts_and_rejects_swapped_channels(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("needs NumPy to emulate AI2D tensors")

        pixels = np.zeros((360, 640, 3), dtype=np.uint8)
        pixels[:, :, 0] = np.arange(640, dtype=np.uint16) % 97
        pixels[:, :, 1] = 99
        pixels[:, :, 2] = 191
        image = types.SimpleNamespace(to_numpy_ref=lambda: pixels)
        picture = types.SimpleNamespace(to_rgb888=lambda: image)

        class Builder:
            def set_dtype(self, source, target, *_):
                self.packed = source == "packed"

            def set_pad_param(self, *_):
                pass

            def set_resize_param(self, *_):
                pass

            def build(self, source, target):
                self.source, self.target = tuple(source), tuple(target)
                return self

            def run(self, source, target):
                array = source.to_numpy()
                if array.shape != self.source or target.to_numpy().shape != self.target:
                    raise AssertionError("Incorrect tensor dimensions")
                if self.packed:
                    array = array.transpose(0, 3, 1, 2)
                    if reorder_channels:
                        array = array[:, ::-1, :, :]
                _, _, height, width = self.target
                target.to_numpy()[:] = array[:, :, :height, :width]

        nn = types.SimpleNamespace(
            ai2d=Builder, ai2d_format=types.SimpleNamespace(RGB_packed="packed", NCHW_FMT="planar"),
            interp_method=types.SimpleNamespace(tf_bilinear=0),
            interp_mode=types.SimpleNamespace(half_pixel=0),
            from_numpy=lambda array: types.SimpleNamespace(to_numpy=lambda: array),
        )
        with patch.dict(sys.modules, {"nncase_runtime": nn, "ulab": types.SimpleNamespace(numpy=np)}):
            with patch.object(bench, "report") as report:
                reorder_channels = False
                bench.verify_packed_ai2d(picture)
                self.assertEqual([call.kwargs for call in report.call_args_list],
                                 [{"model_input": [1, 3, 96, 160], "exact": True},
                                  {"model_input": [1, 3, 192, 320], "exact": True}])
                reorder_channels = True
                with self.assertRaisesRegex(ValueError, "changes frozen KModel input bytes"):
                    bench.verify_packed_ai2d(picture)
                self.assertFalse(report.call_args.kwargs["exact"])


class RoadBoundaryTests(unittest.TestCase):
    def test_requires_semantic_votes_and_orients_edges_toward_gray(self):
        def classify(x, y):
            if 170 <= y < 230:
                return rgb_label((115, 116, 118))
            if y < 170:
                return rgb_label((175, 170, 25))
            return rgb_label((25, 55, 152))

        edges = boundary_rows(((60, 170, 440, 170), (50, 171, 430, 171),
                               (440, 230, 60, 230), (20, 25, 500, 25)), classify)
        self.assertEqual(edges, ((0, 4400, 1700, 600, 1700, 100),
                                 (2, 600, 2300, 4400, 2300, 100)))

    def test_sparse_logits_respect_padding_and_reject_ambiguous_maxima(self):
        class Logits:
            def __getitem__(self, key):
                self.last = key
                return self.scores[key[1]]

        logits = Logits()
        logits.scores = (4, 2, 0, 0, 0, 0, 0)
        self.assertEqual(roadnet_label(logits, 639, 359), 0)
        self.assertEqual(logits.last, (0, 6, 185, 319))
        logits.scores = (4, 3.9, 0, 0, 0, 0, 0)
        self.assertIsNone(roadnet_label(logits, 0, 0))


class PreviewProfileTests(unittest.TestCase):
    def test_dropped_frame_cannot_be_displayed_without_its_overlay(self):
        now = [0]
        clock = types.SimpleNamespace(ticks_ms=lambda: now[0], ticks_diff=lambda a, b: a - b)
        camera = bench.BenchCamera({"PREVIEW": True}, object(), preview_fps_limit=10)
        camera.display_started = True
        rendered = []
        camera.display = types.SimpleNamespace(show_image=lambda picture: rendered.append(tuple(picture)))

        def annotate(frame, *_):
            frame["image"].append("overlay")

        with patch.object(bench, "time", clock), patch.object(bench, "annotate_task", annotate):
            first, dropped, next_frame = ({"image": [name]} for name in ("first", "dropped", "next"))
            camera.annotate(first, {}, None)
            camera.show_frame(first)
            now[0] = 99
            camera.annotate(dropped, {}, None)
            now[0] = 100
            camera.show_frame(dropped)
            camera.annotate(next_frame, {}, None)
            camera.show_frame(next_frame)
        self.assertEqual(rendered, [("first", "overlay"), ("next", "overlay")])
        self.assertEqual(camera.displayed_frames, 2)

    def test_latency_bins_keep_nearest_rank_and_overflow(self):
        profile = bench.StageProfile()
        for _ in range(18):
            profile.add("fast", 6)
        profile.add("fast", 16)
        profile.add("fast", 1001)
        profile.add("overflow", 1001)
        self.assertEqual(profile.summary()["fast"]["p95_ms_upper"], 20)
        self.assertIsNone(profile.summary()["overflow"]["p95_ms_upper"])

    def test_hardware_frame_releases_csc_buffer_after_owning_resize(self):
        seen = []

        class Image:
            def __init__(self, width, height):
                self.size = width, height

            def width(self):
                return self.size[0]

            def height(self):
                return self.size[1]

        class CscImage(Image):
            def to_rgb565(self, *, x_size, y_size):
                seen.append("resize")
                return Image(x_size, y_size)

            def __del__(self):
                seen.append("release")

        nv12 = object()
        csc_image = CscImage(1280, 720)
        usb = types.SimpleNamespace(snapshot=lambda: nv12, pose_id="test")
        camera = bench.BenchCamera({"MODE_CAMERA": {"DRIVE": "ARM"}}, usb, capture_path="hardware")
        camera.started = True
        camera.csc = types.SimpleNamespace(
            convert=lambda raw, timeout_ms: csc_image if raw is nv12 else None)
        clock = types.SimpleNamespace(ticks_ms=lambda: 100, ticks_diff=lambda a, b: a - b)
        with patch.object(bench, "time", clock):
            frame = camera.get_frame("ARM")
        self.assertEqual(frame["image"].size, (640, 360))
        self.assertEqual((frame["camera_id"], frame["frame_id"]), ("ARM", 1))
        self.assertEqual(seen, ["resize", "release"])
        self.assertEqual(camera.captured_frames, 1)
