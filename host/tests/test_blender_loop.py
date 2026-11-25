"""Camera conventions and AI2D emulation used by the Blender rig."""
import math
import unittest

from host.sim.blender.closed_loop import model_input, place_camera, rendered_edges


class BlenderLoopTests(unittest.TestCase):
    def test_camera_offsets_rotate_in_navigation_coordinates(self):
        view = {"theta_rad": -math.pi / 2, "height_mm": 400}
        model = {"fx": 328, "mount": [1, 0, 0, 0, -1, 0, 0, 0, -1]}
        request = place_camera((1000, 1500, 90), (256, -10), view, model)
        for got, expected in zip(request["optical_mm"], (1010, 1756, 400), strict=True):
            self.assertAlmostEqual(got, expected)
        self.assertAlmostEqual(request["heading_deg"], 0)
        self.assertEqual(request["focal_px"], 328)

    def test_ai2d_uses_the_four_center_pixels_with_rgb_padding(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("NumPy is optional")
        source = np.full((360, 640, 3), 255, dtype=np.uint8)
        source[1:3, 1:3] = [[[0, 4, 7], [1, 4, 8]],
                             [[1, 5, 9], [0, 5, 10]]]
        output = model_input(source)
        self.assertEqual(output.shape, (1, 3, 96, 160))
        self.assertEqual(output.dtype, np.float32)
        actual = np.rint(output * 255).astype(np.uint8)
        self.assertEqual(actual[0, :, 3, 0].tolist(), [1, 5, 9])
        self.assertTrue(np.all(actual[:, :, :3] == 114))
        self.assertTrue(np.all(actual[:, :, 93:] == 114))
        self.assertTrue(np.all(actual[0, :, 3, 1] == 255))

    def test_field_edge_has_gray_on_the_left_and_is_not_a_shadow(self):
        try:
            import cv2  # noqa: F401
            import numpy as np
        except ImportError:
            self.skipTest("OpenCV and NumPy are optional")
        frame = np.full((360, 640, 3), (160, 155, 156), dtype=np.uint8)
        frame[:112] = (112, 107, 102)
        edge, = rendered_edges(frame)
        kind, u1, v1, u2, v2, score = edge
        self.assertEqual(kind, 1)
        self.assertGreater(u1, u2)
        self.assertLessEqual(abs(v1 / 10 - 112), 3)
        self.assertLessEqual(abs(v2 / 10 - 112), 3)
        self.assertGreaterEqual(score, 80)
        frame[:112] = (112, 107, 108)
        self.assertEqual(rendered_edges(frame), ())
