"""M2-2 calibration round-trips and config plumbing.

- calib_extrinsic: synthetic ground-grid correspondences generated with the
  Python reference camera model; no-noise and sigma=0.2 px noise solves,
  pivot solve, degenerate inputs, four roll orientations from UNKNOWN mount.
- calib_camera: synthetic chessboard corners through cv2.calibrateCamera;
  skipped cleanly when numpy/OpenCV are unavailable.
- config: gen-config mount validation, camera_r37.json via Host_Configure.
"""
import json
import math
import random
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from host.ref import camera as camref
from host.tools import calib_extrinsic as ce
from host.tools import calib_camera as cc
from host.tools import gen_config

R37 = json.loads((ROOT / "host" / "sim" / "kin" / "profiles"
                  / "camera_r37.json").read_text())

try:
    import numpy  # noqa: F401
    import cv2    # noqa: F401
    HAVE_CV = True
except ImportError:
    HAVE_CV = False

DEG = math.pi / 180.0


# --------------------------------------------------------------------------
# synthetic correspondence generation (uses the contract forward model)
# --------------------------------------------------------------------------

_TILT_AXIS = [0.55, -0.75, 0.35]


def _truth_mount(roll_deg=3.0, tilt_deg=2.0):
    """diag(1,-1,-1), rolled about the optical axis, plus a small tilt."""
    r0 = [1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0]
    n = math.sqrt(sum(c * c for c in _TILT_AXIS))
    axis = [c / n * tilt_deg * DEG for c in _TILT_AXIS]
    roll = ce.rodrigues([0.0, 0.0, roll_deg * DEG])
    tilt = ce.rodrigues(axis)
    return ce.mat_mul(tilt, ce.mat_mul(r0, roll))


def _truth():
    return {"mount": _truth_mount(),
            "arm": {"pivot_x_mm": 79.05, "pivot_y_mm": 33.0,
                    "radius_mm": 183.0, "lateral_mm": -4.0},
            "dh": 6.0,
            "model": {"fx": 328.0, "fy": 328.0, "cx": 319.5, "cy": 179.5,
                      "k1": 0.0, "k2": 0.0}}


def _grid_points(model, arm, view, cols=9, rows=5, spacing=80.0):
    """cols x rows ground grid centered under the lens, image-visible only."""
    c = camref.lens_body(arm, view)
    pts = []
    for iy in range(rows):
        for ix in range(cols):
            x = c[0] + (ix - (cols - 1) / 2.0) * spacing
            y = c[1] + (iy - (rows - 1) / 2.0) * spacing
            r = camref.body_to_pixel(model, arm, view, x, y, 0.0)
            if r is not None and r[2]:
                pts.append({"u": r[0], "v": r[1], "x_mm": x, "y_mm": y,
                            "z_mm": 0.0})
    return pts


def _make_views(thetas, noise_px=0.0, seed=1, arm=None, dh=6.0,
                height_mm=400.0, mount=None):
    """Synthetic views: true projection + optional Gaussian pixel noise."""
    truth = _truth()
    model = dict(truth["model"])
    model["mount"] = mount if mount is not None else truth["mount"]
    arm = arm or truth["arm"]
    rng = random.Random(seed)
    views = []
    for theta_deg in thetas:
        view = {"theta_rad": theta_deg * DEG, "height_mm": height_mm + dh}
        pts = _grid_points(model, arm, view)
        if noise_px:
            for p in pts:
                p["u"] += rng.gauss(0.0, noise_px)
                p["v"] += rng.gauss(0.0, noise_px)
        views.append({"theta_deg": float(theta_deg), "height_mm": height_mm,
                      "points": pts})
    return views, model


def _veh_guess():
    return {"pivot_x_mm": 79.05, "pivot_y_mm": 33.0, "radius_mm": 180.0,
            "lateral_mm": 0.0, "drive_height_mm": 400.0}


def _solve(views, solve_pivot=False, veh=None):
    truth = _truth()
    model = dict(truth["model"])   # no mount: UNKNOWN -> four candidates
    return ce.solve(views, model, veh or _veh_guess(),
                    ce.mount_candidates(), solve_pivot)


class ExtrinsicCalibTests(unittest.TestCase):

    def test_no_noise_single_view(self):
        views, _ = _make_views([-90.0], noise_px=0.0)
        res = _solve(views)
        truth = _truth()
        self.assertLess(ce.rotation_angle_deg(res["mount"], truth["mount"]),
                        0.01)
        self.assertLess(abs(res["r_cam"] - 183.0), 0.01)
        self.assertLess(abs(res["e_lat"] - (-4.0)), 0.01)
        self.assertLess(abs(res["dh"] - 6.0), 0.01)
        self.assertLess(res["stats"]["pixel"]["rms"], 0.05)

    def test_no_noise_three_views(self):
        views, _ = _make_views([-90.0, -45.0, 0.0], noise_px=0.0)
        res = _solve(views)
        truth = _truth()
        self.assertLess(ce.rotation_angle_deg(res["mount"], truth["mount"]),
                        0.01)
        for got, want in ((res["r_cam"], 183.0), (res["e_lat"], -4.0),
                          (res["dh"], 6.0)):
            self.assertLess(abs(got - want), 0.01)

    def test_noise_seeds(self):
        results = []
        for seed in range(5):
            views, _ = _make_views([-90.0, -45.0, 0.0], noise_px=0.2,
                                   seed=100 + seed)
            res = _solve(views)
            truth = _truth()
            rot_err = ce.rotation_angle_deg(res["mount"], truth["mount"])
            results.append({
                "seed": seed,
                "pixel_rms": res["stats"]["pixel"]["rms"],
                "pixel_p95": res["stats"]["pixel"]["p95"],
                "pixel_max": res["stats"]["pixel"]["max"],
                "rot_err_deg": rot_err,
                "r_cam_err_mm": res["r_cam"] - 183.0,
                "e_lat_err_mm": res["e_lat"] - (-4.0),
                "dh_err_mm": res["dh"] - 6.0,
                "ground_p95_mm": res["stats"]["ground_mm"]["p95"],
                "ground_max_mm": res["stats"]["ground_mm"]["max"],
            })
            self.assertLess(res["stats"]["pixel"]["rms"], 0.5,
                            "seed %d" % seed)
            self.assertLess(rot_err, 0.2, "seed %d" % seed)
            self.assertLess(abs(res["r_cam"] - 183.0), 2.0, "seed %d" % seed)
            self.assertLess(abs(res["e_lat"] + 4.0), 2.0, "seed %d" % seed)
            self.assertLess(abs(res["dh"] - 6.0), 2.0, "seed %d" % seed)
            self.assertLess(res["stats"]["ground_mm"]["p95"], 1.0,
                            "seed %d" % seed)
        type(self).noise_results = results

    def test_solve_pivot(self):
        truth = _truth()
        arm = dict(truth["arm"])
        arm["pivot_x_mm"] = 79.05 + 3.0
        arm["pivot_y_mm"] = 33.0 - 2.0
        views, _ = _make_views([-90.0, -45.0, 0.0], noise_px=0.0, arm=arm)
        veh = _veh_guess()   # pivot guess stays at nominal
        res = _solve(views, solve_pivot=True, veh=veh)
        self.assertIsNotNone(res["pivot"])
        self.assertLess(abs(res["pivot"][0] - arm["pivot_x_mm"]), 0.05)
        self.assertLess(abs(res["pivot"][1] - arm["pivot_y_mm"]), 0.05)

    def test_solve_pivot_single_view_fails(self):
        views, _ = _make_views([-90.0], noise_px=0.0)
        with self.assertRaises(ce.CalibError):
            ce.check_pivot_views(views)

    def test_degenerate_collinear(self):
        views, _ = _make_views([-90.0], noise_px=0.0)
        # collapse every point onto one line
        for p in views[0]["points"]:
            p["x_mm"] = 100.0 + p["y_mm"] * 0.5
        with self.assertRaises(ce.CalibError):
            ce.load_views_from_data({"views": views})

    def test_degenerate_too_few_points(self):
        views, _ = _make_views([-90.0], noise_px=0.0)
        views[0]["points"] = views[0]["points"][:3]
        with self.assertRaises(ce.CalibError):
            ce.load_views_from_data({"views": views})

    def test_four_roll_orientations(self):
        for k in range(4):
            mount = _truth_mount(roll_deg=90.0 * k)
            views, _ = _make_views([-90.0, 0.0], noise_px=0.0, mount=mount)
            res = _solve(views)
            self.assertLess(
                ce.rotation_angle_deg(res["mount"], mount), 0.05,
                "roll %d deg" % (90 * k))


class IntrinsicCalibTests(unittest.TestCase):
    """Synthetic chessboard -> cv2.calibrateCamera -> 640x360 intrinsics."""

    @classmethod
    def setUpClass(cls):
        if not HAVE_CV:
            raise unittest.SkipTest("numpy/OpenCV not installed")
        cls.truth = {"fx": 610.0, "fy": 625.0, "cx": 959.5, "cy": 539.5,
                     "k1": -0.18, "k2": 0.06}
        cls.views_720 = cls._chess_views(1280, 720, cls.truth, seed=7)
        cls.views_360 = cls._chess_views(640, 360,
                                         {"fx": 305.0, "fy": 312.5,
                                          "cx": 479.75, "cy": 269.75,
                                          "k1": -0.18, "k2": 0.06},
                                         seed=3)

    @staticmethod
    def _pinhole_project(Kd, R, t, X):
        """X_cam = R X + t; radial distortion k1,k2 only; returns (u,v)."""
        import numpy as np
        xc = R @ X + t
        if xc[2] <= 1e-6:
            return None
        xn, yn = xc[0] / xc[2], xc[1] / xc[2]
        r2 = xn * xn + yn * yn
        s = 1.0 + Kd["k1"] * r2 + Kd["k2"] * r2 * r2
        return (Kd["fx"] * (xn * s) + Kd["cx"],
                Kd["fy"] * (yn * s) + Kd["cy"])

    @classmethod
    def _chess_views(cls, w, h, Kd, seed, n_poses=12, noise=0.2):
        """12 board poses; corners projected through the pinhole+distortion
        model at the given resolution, sigma=noise px Gaussian. Poses are
        close and strongly tilted so the intrinsics stay observable."""
        import numpy as np
        rng = np.random.default_rng(seed)
        cols, rows, sq = 9, 6, 25.0
        board = np.array([[(c * sq, r * sq, 0.0) for c in range(cols)]
                          for r in range(rows)]).reshape(-1, 3)
        views = []
        tries = 0
        while len(views) < n_poses and tries < n_poses * 30:
            tries += 1
            tz = rng.uniform(320.0, 750.0)
            tx = rng.uniform(-200.0, 200.0)
            ty = rng.uniform(-150.0, 150.0)
            yaw = rng.uniform(-1.0, 1.0)
            pitch = rng.uniform(-0.7, 0.7)
            roll = rng.uniform(-0.6, 0.6)
            cy_, sy_ = math.cos(yaw / 2), math.sin(yaw / 2)
            cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
            cr, sr = math.cos(roll / 2), math.sin(roll / 2)
            # quaternion -> rotation matrix (board to camera)
            wq = cy_ * cp * cr + sy_ * sp * sr
            xq = cy_ * cp * sr - sy_ * sp * cr
            yq = cy_ * sp * cr + sy_ * cp * sr
            zq = sy_ * cp * cr - cy_ * sp * sr
            R = np.array([
                [1 - 2 * (yq * yq + zq * zq), 2 * (xq * yq - zq * wq),
                 2 * (xq * zq + yq * wq)],
                [2 * (xq * yq + zq * wq), 1 - 2 * (xq * xq + zq * zq),
                 2 * (yq * zq - xq * wq)],
                [2 * (xq * zq - yq * wq), 2 * (yq * zq + xq * wq),
                 1 - 2 * (xq * xq + yq * yq)]])
            t = np.array([tx, ty, tz])
            corners = []
            ok = True
            for X in board:
                uv = cls._pinhole_project(Kd, R, t, X)
                if uv is None or not (0.0 <= uv[0] <= w
                                      and 0.0 <= uv[1] <= h):
                    ok = False
                    break
                corners.append([uv[0] + float(rng.normal(0, noise)),
                                uv[1] + float(rng.normal(0, noise))])
            if ok:
                views.append({"width": w, "height": h, "corners": corners})
        assert len(views) == n_poses
        return views

    def _check(self, views, truth_scaled):
        result = cc.calibrate_corners(views, (9, 6), 25.0)
        intr = cc.scale_intrinsics(result["K_native"], result["dist_native"],
                                   result["width"], result["height"])
        self.assertLess(abs(intr["fx"] - truth_scaled["fx"])
                        / truth_scaled["fx"], 0.005)
        self.assertLess(abs(intr["fy"] - truth_scaled["fy"])
                        / truth_scaled["fy"], 0.005)
        self.assertLess(abs(intr["cx"] - truth_scaled["cx"]), 1.5)
        self.assertLess(abs(intr["cy"] - truth_scaled["cy"]), 1.5)
        self.assertLess(result["rms_native"], 0.5)
        return intr, result

    def test_intrinsics_640x360(self):
        # truth for the 360p set is already at 640x360
        self._check(self.views_360,
                    {"fx": 305.0, "fy": 312.5, "cx": 479.75, "cy": 269.75})

    def test_intrinsics_1280x720_scaled(self):
        # 1280x720 truth scaled to 640x360: fx/2, cx'=(cx+0.5)/2-0.5
        self._check(self.views_720,
                    {"fx": 305.0, "fy": 312.5,
                     "cx": (959.5 + 0.5) / 2.0 - 0.5,
                     "cy": (539.5 + 0.5) / 2.0 - 0.5})


class ConfigTests(unittest.TestCase):
    """gen-config mount validation and the camera_r37 host path."""

    def _config_with_mount(self, mount):
        cfg = gen_config.load()
        cfg["camera_arm"]["mount"]["value"] = mount
        cfg["camera_arm"]["mount"]["source"] = "CALIBRATED"
        return cfg

    def test_valid_mount_accepted(self):
        values = gen_config.validate(
            self._config_with_mount(list(R37["mount"])))
        self.assertEqual(values["camera_arm.mount"], list(R37["mount"]))

    def test_non_orthogonal_mount_rejected(self):
        bad = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 2.0]
        with self.assertRaises(gen_config.ConfigError):
            gen_config.validate(self._config_with_mount(bad))

    def test_improper_mount_rejected(self):
        bad = [-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0]
        with self.assertRaises(gen_config.ConfigError):
            gen_config.validate(self._config_with_mount(bad))

    def test_wrong_length_mount_rejected(self):
        with self.assertRaises(gen_config.ConfigError):
            gen_config.validate(self._config_with_mount([1.0] * 4))

    def test_scale_intrinsics_half_pixel(self):
        """cx' = (cx+0.5)/s - 0.5 exactly; dropping the half-pixel term
        shifts cx by 0.25 px at s=2, inside the 1.5 px solve tolerance, so
        the formula itself is pinned here."""
        K = [[610.0, 0.0, 959.5], [0.0, 625.0, 539.5], [0.0, 0.0, 1.0]]
        intr = cc.scale_intrinsics(K, [0.1, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0],
                                   1280, 720)
        self.assertAlmostEqual(intr["fx"], 305.0, places=9)
        self.assertAlmostEqual(intr["fy"], 312.5, places=9)
        self.assertAlmostEqual(intr["cx"], 479.5, places=9)
        self.assertAlmostEqual(intr["cy"], 269.5, places=9)
        self.assertEqual((intr["k1"], intr["k2"]), (0.1, 0.02))
        same = cc.scale_intrinsics(K, [0.0] * 5, 640, 360)
        self.assertAlmostEqual(same["cx"], 959.5, places=9)
        self.assertAlmostEqual(same["cy"], 539.5, places=9)

    def test_camera_r37_via_host_configure(self):
        from host.sim.kin import binding
        host = binding.CarHost()
        host.reset()
        self.assertFalse(host.camera_valid())
        for key, value in (("camera.fx", R37["fx"]), ("camera.fy", R37["fy"]),
                           ("camera.cx", R37["cx"]), ("camera.cy", R37["cy"]),
                           ("camera.k1", R37["k1"]), ("camera.k2", R37["k2"])):
            self.assertTrue(host.configure(key, value), key)
        for i, v in enumerate(R37["mount"]):
            self.assertTrue(host.configure("camera.mount%d" % i, v))
        host.init()
        self.assertTrue(host.camera_valid())


if __name__ == "__main__":
    unittest.main()
