import types
import unittest
from unittest.mock import patch

from app.perception.road_boundary import boundary_rows, rgb_label, roadnet_label
from bench import mission_board_check as bench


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
