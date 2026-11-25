"""teach_arm.py: least-squares recovery of r_cam+tcp_out and tcp_lat (and
optionally the pivot) from measured TCP landing points."""
import contextlib
import io
import json
import math
import random
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from host.ref import arm_kin as ak          # noqa: E402
from host.tools import teach_arm as ta      # noqa: E402

TRUE_GEO = {"pivot_x_mm": 79.05, "pivot_y_mm": 33.0, "r_cam_mm": 180.0,
            "tcp_out_mm": 15.0, "tcp_lat_mm": 0.0, "tcp_below_mm": 80.0}
TRUE_R0 = TRUE_GEO["r_cam_mm"] + TRUE_GEO["tcp_out_mm"]   # 195


def _samples(geom, thetas, slides, noise=0.0, seed=0):
    rng = random.Random(seed)
    out = []
    for th, sl in zip(thetas, slides):
        x, y = ak.tcp(geom, math.radians(th), sl)
        if noise:
            x += rng.gauss(0, noise)
            y += rng.gauss(0, noise)
        out.append({"theta_deg": th, "slide_mm": sl, "x_mm": x, "y_mm": y})
    return out


def _run(samples, extra=(), vehicle=None):
    with tempfile.TemporaryDirectory() as td:
        inp = Path(td) / "in.json"
        inp.write_text(json.dumps({"samples": samples}))
        argv = [str(inp)] + list(extra)
        if vehicle is not None:
            argv += ["--vehicle", str(vehicle)]
        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                rc = ta.main(argv)
        except SystemExit as e:
            return "error", str(e), None
        except ValueError as e:
            return "error", str(e), None
        return rc, buf.getvalue(), json.loads(buf.getvalue())


class TeachArmTests(unittest.TestCase):
    def test_noiseless_recovers_r0_and_lat(self):
        geom = dict(TRUE_GEO, tcp_lat_mm=7.5)
        r0_true = geom["r_cam_mm"] + geom["tcp_out_mm"]
        thetas = [-80, -40, 0, 40, 80, 120]
        slides = [-20, -5, 10, 25, 0, 15]
        samples = _samples(geom, thetas, slides)
        rc, _, res = _run(samples)
        self.assertEqual(rc, 0)
        patch = res["patch"]["vehicle"]["arm"]
        self.assertAlmostEqual(patch["tcp_outward_mm"]["value"],
                               geom["tcp_out_mm"], delta=1e-6)
        self.assertAlmostEqual(patch["tcp_lateral_mm"]["value"],
                               geom["tcp_lat_mm"], delta=1e-6)
        self.assertEqual(patch["tcp_outward_mm"]["source"], "CALIBRATED")
        self.assertAlmostEqual(res["stats"]["residual_rms_mm"], 0.0,
                               delta=1e-9)

    def test_noiseless_solve_pivot(self):
        geom = dict(TRUE_GEO, pivot_x_mm=85.0, pivot_y_mm=28.0,
                    tcp_lat_mm=-4.0)
        thetas = list(range(-150, 151, 30))
        slides = [(-1) ** i * 15 for i in range(len(thetas))]
        samples = _samples(geom, thetas, slides)
        rc, _, res = _run(samples, ["--solve-pivot"])
        self.assertEqual(rc, 0)
        patch = res["patch"]["vehicle"]["arm"]
        self.assertAlmostEqual(patch["pivot_x_mm"]["value"], 85.0, delta=1e-6)
        self.assertAlmostEqual(patch["pivot_y_mm"]["value"], 28.0, delta=1e-6)
        self.assertAlmostEqual(patch["tcp_lateral_mm"]["value"], -4.0,
                               delta=1e-6)

    def test_noisy_recovery_five_seeds(self):
        for seed in range(5):
            geom = dict(TRUE_GEO, tcp_lat_mm=3.0)
            rng = random.Random(100 + seed)
            thetas = [rng.uniform(-150, 140) for _ in range(48)]
            slides = [rng.uniform(-20, 30) for _ in range(48)]
            samples = _samples(geom, thetas, slides, noise=1.0, seed=seed)
            rc, _, res = _run(samples)
            self.assertEqual(rc, 0)
            err = abs(res["patch"]["vehicle"]["arm"]["tcp_outward_mm"]["value"]
                      - geom["tcp_out_mm"])
            lat_err = abs(res["patch"]["vehicle"]["arm"]
                          ["tcp_lateral_mm"]["value"] - geom["tcp_lat_mm"])
            self.assertLess(max(err, lat_err), 1.0,
                            "seed %d param error %.3f/%.3f" % (seed, err,
                                                              lat_err))
            self.assertLess(res["stats"]["residual_p95_mm"], 3.0)

    def test_solve_pivot_requires_span(self):
        geom = dict(TRUE_GEO)
        samples = _samples(geom, [-10, -5, 0, 5, 10], [0] * 5)
        kind, msg, _ = _run(samples, ["--solve-pivot"])
        self.assertEqual(kind, "error")
        self.assertIn("span", msg)

    def test_too_few_samples(self):
        samples = _samples(TRUE_GEO, [0, 30, 60], [0, 5, 10])
        kind, msg, _ = _run(samples)
        self.assertEqual(kind, "error")
        self.assertIn("4 samples", msg)

    def test_singular_normal_equations_rejected(self):
        # the 2-unknown r0/lat system is always determined (u perp n), so
        # exercise the rank guard directly with dependent rows
        with self.assertRaises(ValueError):
            ta._solve_normal([([1.0, 2.0], 3.0), ([2.0, 4.0], 6.0)], 2)


if __name__ == "__main__":
    unittest.main()
