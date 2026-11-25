"""M2-1 eval_keypoints smoke run; needs numpy, OpenCV and onnxruntime (uv env)."""
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

try:
    import numpy  # noqa: F401
    import cv2  # noqa: F401
    import onnxruntime  # noqa: F401
except ImportError:
    numpy = cv2 = onnxruntime = None


@unittest.skipUnless(all((numpy, cv2, onnxruntime)), "numpy/OpenCV/onnxruntime not installed")
class EvalKeypointsTests(unittest.TestCase):
    def test_chosen_formula_bias_below_one_pixel(self):
        from host.tools import eval_keypoints
        models = ROOT / "assets" / "models"
        report = eval_keypoints.evaluate(
            eval_keypoints.RESEARCH / "field_preview.png",
            ROOT / "assets" / "field" / "field_mask.png",
            {"float": models / "field_heatmap.onnx",
             "uint8": models / "field_heatmap_uint8.onnx"},
            frames=40, seed=3708)
        self.assertEqual(report["status"], "PASS")
        self.assertEqual(report["chosen_formula"], "half_pixel")
        pooled = report["formula_comparison"]["pooled"]["half_pixel"]
        self.assertLess(abs(pooled["mean_du"]), 1.0)
        self.assertLess(abs(pooled["mean_dv"]), 1.0)
        for name in ("float", "uint8"):
            classes = report["models"][name]["classes"]
            self.assertEqual(sorted(classes), ["0", "1", "2", "3"])
            for row in classes.values():
                self.assertGreaterEqual(row["f1"], 0.0)
                self.assertLessEqual(row["f1"], 1.0)


if __name__ == "__main__":
    unittest.main()
