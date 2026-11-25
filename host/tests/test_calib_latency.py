"""M2-4a latency calibration tool tests."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))

from host.tools import calib_latency as cl          # noqa: E402
from host.tools import telemetry as tlm             # noqa: E402

DATA = Path(__file__).resolve().parent / "data"


class ParabolaTests(unittest.TestCase):
    def test_vertex_of_known_parabola(self):
        # y = (x-12)^2 + 3 -> vertex at x=12.
        xs = [8.0, 10.0, 12.0, 14.0, 16.0]
        ys = [(x - 12.0) ** 2 + 3.0 for x in xs]
        self.assertAlmostEqual(cl._parabola_vertex(xs, ys, 2), 12.0)

    def test_vertex_edges_and_nonconvex(self):
        xs = [0.0, 1.0, 2.0]
        self.assertIsNone(cl._parabola_vertex(xs, [1.0, 0.0, 1.0], 0))
        self.assertIsNone(cl._parabola_vertex(xs, [1.0, 0.0, 1.0], 2))
        # Concave (maximum) -> no minimum.
        self.assertIsNone(cl._parabola_vertex(xs, [0.0, 1.0, 0.0], 1))


class MetricTests(unittest.TestCase):
    def test_s_metric_decodes_fix_fields(self):
        fields = ["0"] * len(tlm.S_NAMES)
        fields[tlm.S_NAMES.index("fix_pose")] = "7"
        fields[tlm.S_NAMES.index("fix_point")] = "3"
        fields[tlm.S_NAMES.index("fix_shift_mm")] = tlm.f32_bits(5.0)
        accepts, shift, mean = cl._s_metric(fields)
        self.assertEqual((accepts, shift), (10, 5.0))
        self.assertAlmostEqual(mean, 0.5)


class CalibrateIntegrationTests(unittest.TestCase):
    """Records in host/tests/data: z1-g3 vision runs with pixel_sigma=1 and
    latency_true_ms in {0, 25, 60}; the pipeline adds SIM_LATENCY_MS=10 ms,
    so the correction minimum sits near 10 + latency_true_ms."""

    def test_recovers_latency_within_10ms(self):
        for lt in (0, 25, 60):
            path = DATA / ("latency-true-%d.tlm" % lt)
            expected = 10.0 + lt
            # Candidates 20 ms either side of the expected minimum: wide
            # enough that the curve ends sit >10% above the minimum (the
            # tool's flat-curve guard), narrow enough to stay fast.
            cands = sorted({max(0.0, expected + d)
                            for d in (-20.0, -10.0, 0.0, 10.0, 20.0)})
            with self.subTest(latency_true_ms=lt):
                report = cl.calibrate(str(path), cands)
                self.assertNotIn("error", report)
                self.assertGreaterEqual(report["best"]["accepts"],
                                        cl.MIN_ACCEPTS)
                self.assertLessEqual(
                    abs(report["suggested_latency_ms"] - expected), 10.0,
                    "lt=%d suggested=%s expected~%s"
                    % (lt, report["suggested_latency_ms"], expected))
                self.assertIn("camera_arm.latency_ms", report["patch"])

    def test_record_without_vision_errors(self):
        report = cl.calibrate(str(DATA / "no-vision.tlm"),
                              [0.0, 10.0, 20.0])
        self.assertIn("error", report)

    def test_requires_three_candidates_and_existing_file(self):
        with self.assertRaises(ValueError):
            cl.calibrate(str(DATA / "no-vision.tlm"), [10.0, 10.0])
        with self.assertRaises(FileNotFoundError):
            cl.calibrate("/nonexistent/run.tlm", [0.0, 5.0, 10.0])


if __name__ == "__main__":
    unittest.main()
