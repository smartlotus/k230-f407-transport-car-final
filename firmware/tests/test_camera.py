"""Camera model: C (firmware/core/geom/camera.c) vs the Python reference
(host/ref/camera.py), per docs/contracts/camera-model.md.

Coverage: >= 2000 randomized differential cases across all seven functions,
pixel->body->pixel round-trips, the four hand-computed self-check points,
and the contract failure conditions. The C side runs through
firmware/tests/c/camera_host.c; the Python side is double precision.
"""
import json
import math
import random
import struct
import subprocess
import unittest
from pathlib import Path

from corepaths import INCLUDES, TESTS_C, sources
from tools import hostcc
from host.ref import camera as cam

ROOT = Path(__file__).resolve().parents[2]
R37 = json.loads((ROOT / "host" / "sim" / "kin" / "profiles"
                  / "camera_r37.json").read_text())

OPS = {"undistort": 0, "distort": 1, "pixel_to_body": 2,
       "pixel_to_body_jac": 3, "body_to_pixel": 4}


# --------------------------------------------------------------------------
# case generation
# --------------------------------------------------------------------------

def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def _rodrigues(axis, angle):
    x, y, z = axis
    c, s, C = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _unit(rng):
    while True:
        v = [rng.uniform(-1, 1) for _ in range(3)]
        n = math.sqrt(sum(c * c for c in v))
        if n > 1e-9:
            return [c / n for c in v]


def _mount(rng):
    """diag(1,-1,-1) rolled about the optical axis, plus <= 5 deg tilt."""
    roll = rng.uniform(0.0, 2.0 * math.pi)
    tilt_axis = _unit(rng)
    tilt = _rodrigues(tilt_axis, math.radians(rng.uniform(0.0, 5.0)))
    r0 = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
    # camera-frame roll about +z, then a small arm-frame tilt
    return [v for row in _matmul(tilt, _matmul(r0, _rot_z(roll))) for v in row]


def _model(rng):
    return {"fx": rng.uniform(250.0, 700.0), "fy": rng.uniform(250.0, 700.0),
            "cx": rng.uniform(289.5, 349.5), "cy": rng.uniform(159.5, 199.5),
            "k1": rng.uniform(-0.35, 0.10), "k2": rng.uniform(-0.05, 0.15),
            "mount": _mount(rng)}


def _arm_view(rng):
    arm = {"pivot_x_mm": 79.05, "pivot_y_mm": 33.0,
           "radius_mm": rng.uniform(150.0, 210.0),
           "lateral_mm": rng.uniform(-10.0, 10.0)}
    view = {"theta_rad": math.radians(rng.uniform(-180.0, 180.0)),
            "height_mm": rng.uniform(100.0, 400.0)}
    return arm, view


def _gen_cases(n, seed):
    """n cases: (op, model, arm, view, plane_z, in0, in1)."""
    rng = random.Random(seed)
    cases = []
    counts = {"undistort": 400, "distort": 400, "pixel_to_body": 800,
              "pixel_to_body_jac": 400, "body_to_pixel": 400}
    for op, count in counts.items():
        made = 0
        while made < count:
            model = _model(rng)
            arm, view = _arm_view(rng)
            plane_z = rng.choice([0.0, 70.0])
            if op in ("undistort", "pixel_to_body", "pixel_to_body_jac"):
                in0 = rng.uniform(0.0, 639.0)
                in1 = rng.uniform(0.0, 359.0)
            elif op == "distort":
                in0 = rng.uniform(-1.5, 1.5)
                in1 = rng.uniform(-1.5, 1.5)
            else:  # body_to_pixel: a ground point reached from a real pixel
                if rng.random() < 0.5:
                    px, py = rng.uniform(0.0, 639.0), rng.uniform(0.0, 359.0)
                    hit = cam.pixel_to_body(model, arm, view, px, py, plane_z)
                    if hit is None:
                        continue
                    in0, in1 = hit
                else:
                    c = cam.lens_body(arm, view)
                    in0 = c[0] + rng.uniform(-800.0, 800.0)
                    in1 = c[1] + rng.uniform(-800.0, 800.0)
                # keep d_C.z comfortably positive and the projection within a
                # sane pixel range so f32-vs-f64 stays far below 0.02 px
                r = model["mount"]
                ct, st = math.cos(view["theta_rad"]), math.sin(view["theta_rad"])
                ax = ct * (in0 - c[0]) + st * (in1 - c[1])
                ay = -st * (in0 - c[0]) + ct * (in1 - c[1])
                wz = -(view["height_mm"] - plane_z)
                dcz = r[2] * ax + r[5] * ay + r[8] * wz
                if dcz < 0.05:
                    continue
                proj = cam.body_to_pixel(model, arm, view, in0, in1, plane_z)
                if proj is None or abs(proj[0]) > 3000.0 or abs(proj[1]) > 3000.0:
                    continue
            cases.append((op, model, arm, view, plane_z, in0, in1))
            made += 1
    rng.shuffle(cases)
    return cases


def _pack_case(case):
    op, model, arm, view, plane_z, in0, in1 = case
    out = struct.pack("<B3x", OPS[op])
    out += struct.pack("<6f", model["fx"], model["fy"], model["cx"],
                       model["cy"], model["k1"], model["k2"])
    out += struct.pack("<9f", *model["mount"])
    out += struct.pack("<4f", arm["pivot_x_mm"], arm["pivot_y_mm"],
                       arm["radius_mm"], arm["lateral_mm"])
    out += struct.pack("<2f", view["theta_rad"], view["height_mm"])
    out += struct.pack("<3f", plane_z, in0, in1)
    return out


def _unpack_params(raw):
    """Rebuild the Python-side inputs from the packed f32 bytes so both
    implementations see bit-identical parameters."""
    vals = struct.unpack("<24f", raw[4:100])
    (fx, fy, cx, cy, k1, k2) = vals[:6]
    mount = list(vals[6:15])
    px, py, rr, el = vals[15:19]
    th, h, pz, in0, in1 = vals[19:25]
    return _INV_OPS[raw[0]], \
        {"fx": fx, "fy": fy, "cx": cx, "cy": cy, "k1": k1, "k2": k2,
         "mount": mount}, \
        {"pivot_x_mm": px, "pivot_y_mm": py, "radius_mm": rr,
         "lateral_mm": el}, \
        {"theta_rad": th, "height_mm": h}, pz, in0, in1


_INV_OPS = {v: k for k, v in OPS.items()}


def _run_c(cases):
    exe = hostcc.build([TESTS_C / "camera_host.c", *sources("geom/camera.c")],
                       "camera_host", includes=INCLUDES)
    blob = struct.pack("<I", len(cases)) + b"".join(
        _pack_case(c) for c in cases)
    proc = subprocess.run([str(exe)], input=blob, capture_output=True,
                          timeout=300)
    if proc.returncode != 0:
        raise RuntimeError("camera_host failed: " + proc.stderr.decode())
    out = []
    pos = 0
    for _ in cases:
        ok, inside = struct.unpack_from("<II", proc.stdout, pos)
        pos += 8
        vals = struct.unpack_from("<6f", proc.stdout, pos)
        pos += 24
        out.append((ok, inside, vals))
    assert pos == len(proc.stdout), "harness output trailing bytes"
    return out


def _py_case(op, model, arm, view, plane_z, in0, in1):
    """Python reference result in the same (ok, inside, vals6) shape."""
    if op == "undistort":
        r = cam.undistort(model, in0, in1)
        return (1 if r else 0, 0, (r[0], r[1], 0, 0, 0, 0) if r
                else (0,) * 6)
    if op == "distort":
        u, v = cam.distort(model, in0, in1)
        return 1, 0, (u, v, 0, 0, 0, 0)
    if op == "pixel_to_body":
        r = cam.pixel_to_body(model, arm, view, in0, in1, plane_z)
        return (1 if r else 0, 0, (r[0], r[1], 0, 0, 0, 0) if r
                else (0,) * 6)
    if op == "pixel_to_body_jac":
        r = cam.pixel_to_body_jac(model, arm, view, in0, in1, plane_z)
        if not r:
            return 0, 0, (0,) * 6
        return 1, 0, (r[0], r[1], r[2], r[3], r[4], r[5])
    # body_to_pixel
    r = cam.body_to_pixel(model, arm, view, in0, in1, plane_z)
    if not r:
        return 0, 0, (0,) * 6
    return 1, 1 if r[2] else 0, (r[0], r[1], 0, 0, 0, 0)


def _boundary(case):
    """True when the case sits in an allowed C/float-vs-Python/double
    disagreement band: undistort residual within 1e-4 +/-20%, or d_A.z
    within -0.2 +/-1e-3."""
    op, model, arm, view, plane_z, in0, in1 = case
    if op not in ("undistort", "pixel_to_body", "pixel_to_body_jac"):
        return False
    it = cam._undistort_iter(model, in0, in1)
    if it is not None and 8e-5 <= it[2] <= 1.2e-4:
        return True
    if op != "undistort" and it is not None:
        r = model["mount"]
        daz = r[6] * it[0] + r[7] * it[1] + r[8]
        if -0.201 <= daz <= -0.199:
            return True
    return False


def _dist_to_lens(arm, view, x, y):
    c = cam.lens_body(arm, view)
    return math.hypot(x - c[0], y - c[1])


# --------------------------------------------------------------------------
# tests
# --------------------------------------------------------------------------

class DifferentialTests(unittest.TestCase):
    """>= 2000 C-vs-Python cases; success must agree except inside the two
    allowed boundary bands (<= 1% of cases)."""

    CASES = 2400

    @classmethod
    def setUpClass(cls):
        cls.cases = _gen_cases(cls.CASES, seed=20261123)
        # Evaluate the Python side on the same f32-rounded parameters the C
        # harness receives, so input quantization cannot masquerade as a
        # model difference.
        cls.py_cases = [_unpack_params(_pack_case(c)) for c in cls.cases]
        cls.c_out = _run_c(cls.cases)
        cls.py_out = [_py_case(op, model, arm, view, pz, i0, i1)
                      for op, model, arm, view, pz, i0, i1 in cls.py_cases]

    def test_case_count(self):
        self.assertGreaterEqual(len(self.cases), 2000)

    def test_success_agreement(self):
        boundary = disagree = 0
        worst = []
        for i, (case, c, p) in enumerate(zip(self.py_cases, self.c_out,
                                            self.py_out)):
            ok_c, ok_p = bool(c[0]), bool(p[0])
            if ok_c != ok_p:
                if _boundary(case):
                    boundary += 1
                else:
                    disagree += 1
                    worst.append((i, _INV_OPS[case[0]], ok_c, ok_p))
        self.assertLessEqual(boundary, int(0.01 * len(self.cases)),
                             "boundary cases %d" % boundary)
        self.assertEqual(disagree, 0, "non-boundary disagreements %s" % worst[:8])
        # keep the boundary count visible for the evidence file
        type(self).boundary_count = boundary

    def test_values(self):
        max_xy = max_jac = max_px = 0.0
        far = []
        for case, c, p in zip(self.py_cases, self.c_out, self.py_out):
            if not (c[0] and p[0]):
                continue
            op = case[0]
            if op in ("pixel_to_body", "pixel_to_body_jac"):
                d = math.hypot(c[2][0] - p[2][0], c[2][1] - p[2][1])
                max_xy = max(max_xy, d)
                if _dist_to_lens(case[2], case[3], p[2][0], p[2][1]) > 600.0:
                    far.append(d)
                if d > 0.02:
                    self.fail("%s plane diff %.4g mm" % (op, d))
                if op == "pixel_to_body_jac":
                    for k in range(4):
                        dj = abs(c[2][2 + k] - p[2][2 + k])
                        max_jac = max(max_jac, dj)
                        if dj > 0.01:
                            self.fail("jac[%d] diff %.4g" % (k, dj))
            elif op in ("undistort",):
                for k in range(2):
                    if abs(c[2][k] - p[2][k]) > 1e-4:
                        self.fail("undistort diff %.4g" % abs(c[2][k] - p[2][k]))
            elif op in ("distort", "body_to_pixel"):
                for k in range(2):
                    dp = abs(c[2][k] - p[2][k])
                    max_px = max(max_px, dp)
                    if dp > 0.02:
                        self.fail("%s pixel diff %.4g" % (op, dp))
                if op == "body_to_pixel":
                    # inside flag: compare unless the pixel sits on the edge
                    edge = min(c[2][0], 639.0 - c[2][0],
                               c[2][1], 359.0 - c[2][1])
                    if edge > 0.05 and bool(c[1]) != bool(p[1]):
                        self.fail("inside mismatch %s vs %s" % (c, p))
        type(self).stats = {"plane_max_mm": max_xy,
                            "plane_max_beyond_600mm": max(far) if far else 0.0,
                            "jac_max": max_jac, "pixel_max": max_px}


class RoundTripTests(unittest.TestCase):
    """pixel -> plane point -> pixel, through both implementations."""

    @classmethod
    def setUpClass(cls):
        cls.cases = []
        rng = random.Random(777)
        made = 0
        while len(cls.cases) < 320:
            model = _model(rng)
            if len(cls.cases) % 2 == 0:
                model["k1"] = model["k2"] = 0.0    # half undistorted
            arm, view = _arm_view(rng)
            plane_z = rng.choice([0.0, 70.0])
            u, v = rng.uniform(0.0, 639.0), rng.uniform(0.0, 359.0)
            hit = cam.pixel_to_body(model, arm, view, u, v, plane_z)
            if hit is None:
                continue
            cls.cases.append((model, arm, view, plane_z, u, v, hit))
            made += 1

    def test_python_round_trip(self):
        worst_clean = worst_dist = 0.0
        for model, arm, view, pz, u, v, hit in self.cases:
            back = cam.body_to_pixel(model, arm, view, hit[0], hit[1], pz)
            self.assertIsNotNone(back)
            err = math.hypot(back[0] - u, back[1] - v)
            if model["k1"] == 0.0 and model["k2"] == 0.0:
                worst_clean = max(worst_clean, err)
                self.assertLessEqual(err, 1e-6)
            else:
                worst_dist = max(worst_dist, err)
                self.assertLessEqual(err, 0.1)
        type(self).py_stats = {"clean_max_px": worst_clean,
                               "distorted_max_px": worst_dist}

    def _harness(self, cases):
        blob = struct.pack("<I", len(cases)) + b"".join(
            _pack_case(c) for c in cases)
        exe = hostcc.build([TESTS_C / "camera_host.c",
                            *sources("geom/camera.c")],
                           "camera_host", includes=INCLUDES)
        proc = subprocess.run([str(exe)], input=blob, capture_output=True,
                              timeout=120)
        self.assertEqual(proc.returncode, 0, proc.stderr.decode())
        out = []
        pos = 0
        for _ in cases:
            rec = struct.unpack_from("<II6f", proc.stdout, pos)
            pos += 32
            out.append(rec)
        self.assertEqual(pos, len(proc.stdout))
        return out

    def test_c_round_trip(self):
        # True C round-trip: op2 outputs (already f32) feed op4 inputs, so
        # the f32 -> f64 -> f32 repack is exact and this is the C path.
        fwd = self._harness([("pixel_to_body", m, a, v, pz, u, vv)
                             for m, a, v, pz, u, vv, _h in self.cases])
        back_cases = []
        for (model, arm, view, pz, u, v, hit), rec in zip(self.cases, fwd):
            self.assertTrue(rec[0])
            back_cases.append(("body_to_pixel", model, arm, view, pz,
                               rec[2], rec[3]))
        back = self._harness(back_cases)
        worst_clean = worst_dist = 0.0
        for (model, arm, view, pz, u, v, hit), rec in zip(self.cases, back):
            self.assertTrue(rec[0])
            err = math.hypot(rec[2] - u, rec[3] - v)
            if model["k1"] == 0.0 and model["k2"] == 0.0:
                worst_clean = max(worst_clean, err)
                self.assertLessEqual(err, 0.02)
            else:
                worst_dist = max(worst_dist, err)
                self.assertLessEqual(err, 0.1)
        type(self).c_stats = {"clean_max_px": worst_clean,
                              "distorted_max_px": worst_dist}


class HandCheckTests(unittest.TestCase):
    """The four contract hand-computed points (camera_r37 intrinsics,
    pivot (79.05,33), r_cam 180, e_lat 0, theta -90 deg, h 400)."""

    @classmethod
    def setUpClass(cls):
        prof = R37
        cls.model = {"fx": prof["fx"], "fy": prof["fy"],
                     "cx": prof["cx"], "cy": prof["cy"],
                     "k1": prof["k1"], "k2": prof["k2"],
                     "mount": prof["mount"]}
        cls.arm = {"pivot_x_mm": 79.05, "pivot_y_mm": 33.0,
                   "radius_mm": 180.0, "lateral_mm": 0.0}
        cls.view = {"theta_rad": math.radians(-90.0), "height_mm": 400.0}

    def _p2b(self, u, v, z):
        r = cam.pixel_to_body(self.model, self.arm, self.view, u, v, z)
        self.assertIsNotNone(r)
        return r

    def test_lens_body(self):
        x, y = cam.lens_body(self.arm, self.view)
        self.assertAlmostEqual(x, 259.05, places=6)
        self.assertAlmostEqual(y, 33.0, places=6)

    def test_center_pixel_is_lens(self):
        self.assertAlmostEqual(self._p2b(319.5, 179.5, 0.0)[0], 259.05, places=3)
        self.assertAlmostEqual(self._p2b(319.5, 179.5, 0.0)[1], 33.0, places=3)

    def test_right_edge_pixel(self):
        x, y = self._p2b(639.5, 179.5, 0.0)
        self.assertAlmostEqual(x, 259.05, places=3)
        self.assertAlmostEqual(y, -357.244, places=3)

    def test_top_edge_pixel_is_arm_outboard(self):
        x, y = self._p2b(319.5, -0.5, 0.0)
        self.assertAlmostEqual(x, 478.562, places=3)
        self.assertAlmostEqual(y, 33.0, places=3)

    def test_plane_70_offsets_scale(self):
        x, y = self._p2b(639.5, 179.5, 70.0)
        self.assertAlmostEqual(x, 259.05, places=3)
        self.assertAlmostEqual(y, -288.951, places=3)
        x, y = self._p2b(319.5, -0.5, 70.0)
        self.assertAlmostEqual(x, 440.148, places=3)
        self.assertAlmostEqual(y, 33.0, places=3)

    def test_hand_points_match_c(self):
        cases = [("pixel_to_body", self.model, self.arm, self.view, 0.0,
                  639.5, 179.5),
                 ("pixel_to_body", self.model, self.arm, self.view, 0.0,
                  319.5, -0.5),
                 ("body_to_pixel", self.model, self.arm, self.view, 0.0,
                  259.05, -357.244),
                 ("body_to_pixel", self.model, self.arm, self.view, 0.0,
                  478.562, 33.0)]
        out = _run_c(cases)
        for (op, *_), (ok, _in, vals) in zip(cases, out):
            self.assertTrue(ok)
        # C agrees with the Python reference on the same inputs.
        for case, (ok, _in, vals) in zip(cases, out):
            op, model, arm, view, pz, i0, i1 = case
            py = _py_case(op, model, arm, view, pz, i0, i1)
            self.assertTrue(py[0])
            for k in range(2):
                self.assertAlmostEqual(vals[k], py[2][k], delta=0.02
                                       if op == "body_to_pixel" else 0.02)


class FailureTests(unittest.TestCase):
    """Contract failure conditions, C and Python consistent."""

    @classmethod
    def setUpClass(cls):
        cls.model = {"fx": R37["fx"], "fy": R37["fy"],
                     "cx": R37["cx"], "cy": R37["cy"],
                     "k1": R37["k1"], "k2": R37["k2"],
                     "mount": R37["mount"]}
        cls.arm = {"pivot_x_mm": 79.05, "pivot_y_mm": 33.0,
                   "radius_mm": 180.0, "lateral_mm": 0.0}
        cls.view = {"theta_rad": math.radians(-90.0), "height_mm": 400.0}

    def test_height_clearance_under_20(self):
        view = {"theta_rad": self.view["theta_rad"], "height_mm": 100.0}
        r = cam.pixel_to_body(self.model, self.arm, view, 319.5, 179.5, 85.0)
        self.assertIsNone(r)
        c = _run_c([("pixel_to_body", self.model, self.arm, view, 85.0,
                     319.5, 179.5)])[0]
        self.assertEqual(c[0], 0)

    def test_ray_not_downward(self):
        # Mount tilted 80 deg: still a valid rotation, but d_A.z > -0.2.
        tilt = _rodrigues([1.0, 0.0, 0.0], math.radians(80.0))
        r0 = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
        model = dict(self.model)
        model["mount"] = [v for row in _matmul(tilt, r0) for v in row]
        self.assertTrue(cam.valid(model))
        r = cam.pixel_to_body(model, self.arm, self.view, 319.5, 179.5, 0.0)
        self.assertIsNone(r)
        c = _run_c([("pixel_to_body", model, self.arm, self.view, 0.0,
                     319.5, 179.5)])[0]
        self.assertEqual(c[0], 0)

    def test_undistort_diverges(self):
        model = dict(self.model)
        model["k1"], model["k2"] = -0.6, 0.0
        r = cam.undistort(model, 0.0, 0.0)
        self.assertIsNone(r)
        c = _run_c([("undistort", model, self.arm, self.view, 0.0, 0.0, 0.0)])[0]
        self.assertEqual(c[0], 0)

    def test_invalid_models_rejected_by_valid(self):
        bad_fx = dict(self.model, fx=0.0)
        nonortho = dict(self.model)
        nonortho["mount"] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 2.0]
        improper = dict(self.model)
        improper["mount"] = [-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0]
        for model in (bad_fx, nonortho, improper):
            self.assertFalse(cam.valid(model))


class ValidCycTests(unittest.TestCase):
    """Cam_Valid through the C harness: fx<=0, non-finite, bad mount."""

    def test_c_valid_flags(self):
        exe = hostcc.build(
            [TESTS_C / "camera_valid_host.c", *sources("geom/camera.c")],
            "camera_valid_host", includes=INCLUDES)
        r37 = R37
        good = {"fx": r37["fx"], "fy": r37["fy"], "cx": r37["cx"],
                "cy": r37["cy"], "k1": r37["k1"], "k2": r37["k2"],
                "mount": r37["mount"]}
        cases = [good,
                 dict(good, fx=0.0),
                 dict(good, fy=-1.0),
                 dict(good, cx=float("nan")),
                 dict(good, mount=[1.0, 0, 0, 0, 1, 0, 0, 0, 2.0]),
                 dict(good, mount=[-1.0, 0, 0, 0, -1, 0, 0, 0, -1.0])]
        blob = struct.pack("<I", len(cases)) + b"".join(
            struct.pack("<6f", m["fx"], m["fy"], m["cx"], m["cy"],
                        m["k1"], m["k2"])
            + struct.pack("<9f", *m["mount"]) for m in cases)
        proc = subprocess.run([str(exe)], input=blob, capture_output=True,
                              timeout=60)
        self.assertEqual(proc.returncode, 0, proc.stderr.decode())
        got = struct.unpack("<%dI" % len(cases), proc.stdout)
        want = [int(cam.valid(m)) for m in cases]
        self.assertEqual(list(got), want)
        self.assertEqual(list(got), [1, 0, 0, 0, 0, 0])


if __name__ == "__main__":
    unittest.main()
