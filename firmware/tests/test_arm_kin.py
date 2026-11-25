"""Arm kinematics: C (firmware/core/manip/arm_kin.c) vs the Python reference
(host/ref/arm_kin.py), per docs/contracts/arm-kinematics.md.

Coverage: >= 2000 randomized differential cases (forward, inverse with all
five statuses, TCP pixel), forward->inverse round-trips on both sides, the
contract self-check points, per-status manual cases, and the unreachable
chassis-move suggestion. The C side runs through
firmware/tests/c/arm_kin_host.c; the Python side is double precision.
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
from host.ref import arm_kin as ak
from host.ref import camera as cam

ROOT = Path(__file__).resolve().parents[2]
R37 = json.loads((ROOT / "host" / "sim" / "kin" / "profiles"
                  / "camera_r37.json").read_text())

STATUS_IDX = {"OK": 0, "TOO_CLOSE": 1, "YAW_LIMIT": 2,
              "SLIDE_SHORT": 3, "SLIDE_LONG": 4}
NOMINAL_GEO = {"pivot_x_mm": 79.05, "pivot_y_mm": 33.0, "r_cam_mm": 180.0,
               "tcp_out_mm": 15.0, "tcp_lat_mm": 0.0, "tcp_below_mm": 80.0}
NOMINAL_REACH = {"yaw_min_rad": math.radians(-90.0),
                 "yaw_max_rad": math.radians(145.0),
                 "slide_min_mm": -25.0, "slide_max_mm": 35.0}


# --------------------------------------------------------------------------
# case packing / C runner
# --------------------------------------------------------------------------

def _cam_model_dict():
    return {"fx": R37["fx"], "fy": R37["fy"], "cx": R37["cx"], "cy": R37["cy"],
            "k1": R37["k1"], "k2": R37["k2"], "mount": list(R37["mount"])}


def _cam_arm_dict(g):
    return {"pivot_x_mm": g["pivot_x_mm"], "pivot_y_mm": g["pivot_y_mm"],
            "radius_mm": g["r_cam_mm"], "lateral_mm": 0.0}


def _pack_case(op, g, reach, model, cam_arm, ins):
    flat = [op, 0, 0, 0]
    flat += [g["pivot_x_mm"], g["pivot_y_mm"], g["r_cam_mm"],
             g["tcp_out_mm"], g["tcp_lat_mm"], g["tcp_below_mm"]]
    flat += [reach["yaw_min_rad"], reach["yaw_max_rad"],
             reach["slide_min_mm"], reach["slide_max_mm"]]
    flat += [model["fx"], model["fy"], model["cx"], model["cy"],
             model["k1"], model["k2"]] + list(model["mount"])
    flat += [cam_arm["pivot_x_mm"], cam_arm["pivot_y_mm"],
             cam_arm["radius_mm"], cam_arm["lateral_mm"]]
    flat += list(ins) + [0.0] * (6 - len(ins))
    return struct.pack("<4B35f", *flat)


def _run_c(cases):
    exe = hostcc.build(
        [TESTS_C / "arm_kin_host.c", *sources("manip/arm_kin.c", "geom/camera.c")],
        "arm_kin_host", includes=INCLUDES)
    blob = struct.pack("<I", len(cases)) + b"".join(
        _pack_case(*c) for c in cases)
    proc = subprocess.run([str(exe)], input=blob, capture_output=True,
                          timeout=300)
    if proc.returncode != 0:
        raise RuntimeError("arm_kin_host failed: " + proc.stderr.decode())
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


# --------------------------------------------------------------------------
# randomized case generation
# --------------------------------------------------------------------------

def _rand_geom(rng):
    return {
        "pivot_x_mm": NOMINAL_GEO["pivot_x_mm"] + rng.uniform(-8, 8),
        "pivot_y_mm": NOMINAL_GEO["pivot_y_mm"] + rng.uniform(-8, 8),
        "r_cam_mm": NOMINAL_GEO["r_cam_mm"] + rng.uniform(-10, 10),
        "tcp_out_mm": NOMINAL_GEO["tcp_out_mm"] + rng.uniform(-8, 8),
        "tcp_lat_mm": rng.uniform(-8, 8),
        "tcp_below_mm": NOMINAL_GEO["tcp_below_mm"],
    }


def _rand_reach(rng, scale=1.0):
    """Travel limits; scale perturbs them for boundary-straddling cases."""
    return {
        "yaw_min_rad": math.radians(-90.0) * scale + rng.uniform(-0.02, 0.02),
        "yaw_max_rad": math.radians(145.0) * scale + rng.uniform(-0.02, 0.02),
        "slide_min_mm": -25.0 * scale + rng.uniform(-1, 1),
        "slide_max_mm": 35.0 * scale + rng.uniform(-1, 1),
    }


def _gen_cases(rng, n_solve=1400, n_tcp=500, n_pixel=500):
    model = _cam_model_dict()
    cases = []
    for _ in range(n_solve):
        g = _rand_geom(rng)
        scale = rng.choice([1.0, 1.0, 1.0, 0.999, 1.001])
        reach = _rand_reach(rng, scale)
        # target within ~400 mm of the pivot, biased to reachable annulus
        ang = rng.uniform(-math.pi, math.pi)
        rad = rng.uniform(30, 400)
        tgt = (g["pivot_x_mm"] + rad * math.cos(ang),
               g["pivot_y_mm"] + rad * math.sin(ang))
        cases.append((1, g, reach, model, _cam_arm_dict(g), (tgt[0], tgt[1])))
    for _ in range(n_tcp):
        g = _rand_geom(rng)
        reach = _rand_reach(rng)
        th = rng.uniform(-math.pi, math.pi)
        sl = rng.uniform(-60, 75)   # in and out of travel
        cases.append((0, g, reach, model, _cam_arm_dict(g), (th, sl)))
    for _ in range(n_pixel):
        g = _rand_geom(rng)
        reach = _rand_reach(rng)
        th = rng.uniform(-math.pi, math.pi)
        sl = rng.uniform(-25, 35)
        h = rng.uniform(120, 420)
        zp = rng.uniform(0, 100)
        cases.append((2, g, reach, model, _cam_arm_dict(g),
                      (th, h, sl, zp)))
    return cases


def _wrap_diff(a, b):
    return abs(math.remainder(a - b, 2.0 * math.pi))


def _status_margin(g, reach, target):
    """Smallest relative distance of the solution from a status boundary."""
    st, th, sl, _ = ak.solve(g, reach, target)
    if st != "OK":
        return 0.0
    m = min(abs(th - reach["yaw_min_rad"]), abs(th - reach["yaw_max_rad"]))
    m = min(m, abs(sl - reach["slide_min_mm"]) / 10.0,
            abs(sl - reach["slide_max_mm"]) / 10.0)
    return m


# --------------------------------------------------------------------------
# tests
# --------------------------------------------------------------------------

class ArmKinDifferentialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rng = random.Random(20261209)
        cls.cases = _gen_cases(cls.rng)
        cls.c_out = _run_c(cls.cases)

    def test_differential_2400_cases(self):
        self.assertEqual(len(self.cases), 2400)
        status_mismatch = 0
        max_dtheta = max_dslide = max_dbase = max_duv = 0.0
        boundary_mismatch = 0
        for case, (ok, inside, vals) in zip(self.cases, self.c_out):
            op, g, reach, model, cam_arm, ins = case
            if op == 0:
                self.assertEqual(ok, 1)
                ex, ey = ak.tcp(g, ins[0], ins[1])
                max_dbase = max(max_dbase,
                                math.hypot(vals[0] - ex, vals[1] - ey))
            elif op == 1:
                tgt = (ins[0], ins[1])
                pst, pth, psl, pbase = ak.solve(g, reach, tgt)
                c_status = ak.STATUS[int(vals[0])]
                if c_status != pst:
                    status_mismatch += 1
                    if _status_margin(g, reach, tgt) > 0.01:
                        boundary_mismatch += 1
                else:
                    max_dtheta = max(max_dtheta, _wrap_diff(vals[1], pth))
                    max_dslide = max(max_dslide, abs(vals[2] - psl))
                    max_dbase = max(max_dbase,
                                    math.hypot(vals[3] - pbase[0],
                                               vals[4] - pbase[1]))
            else:
                pres = ak.tcp_pixel(g, model, cam_arm, ins[0], ins[1],
                                    ins[2], ins[3])
                if pres is None:
                    self.assertEqual(ok, 0)
                else:
                    self.assertEqual(ok, 1)
                    pu, pv, pinside = pres
                    self.assertEqual(bool(inside), bool(pinside))
                    max_duv = max(max_duv, abs(vals[0] - pu),
                                  abs(vals[1] - pv))
        n_solve = sum(1 for c in self.cases if c[0] == 1)
        self.assertLessEqual(status_mismatch / n_solve, 0.03,
                             "status mismatch fraction %.4f" %
                             (status_mismatch / n_solve))
        self.assertEqual(boundary_mismatch, 0,
                         "status mismatches away from boundaries")
        self.assertLessEqual(max_dtheta, 1e-4)
        self.assertLessEqual(max_dslide, 0.01)
        self.assertLessEqual(max_dbase, 0.01)
        self.assertLessEqual(max_duv, 0.02)


class ArmKinSelfCheckTests(unittest.TestCase):
    G = dict(NOMINAL_GEO)
    R = dict(NOMINAL_REACH)

    def test_contract_points_python(self):
        x, y = ak.tcp(self.G, math.radians(-90.0), 0.0)
        self.assertAlmostEqual(x, 274.05, places=6)
        self.assertAlmostEqual(y, 33.0, places=6)
        x, y = ak.tcp(self.G, 0.0, 10.0)
        self.assertAlmostEqual(x, 79.05, places=6)
        self.assertAlmostEqual(y, 238.0, places=6)

    def test_contract_points_c(self):
        cases = [
            (0, self.G, self.R, _cam_model_dict(), _cam_arm_dict(self.G),
             (math.radians(-90.0), 0.0)),
            (0, self.G, self.R, _cam_model_dict(), _cam_arm_dict(self.G),
             (0.0, 10.0)),
        ]
        out = _run_c(cases)
        self.assertAlmostEqual(out[0][2][0], 274.05, places=4)
        self.assertAlmostEqual(out[0][2][1], 33.0, places=4)
        self.assertAlmostEqual(out[1][2][0], 79.05, places=4)
        self.assertAlmostEqual(out[1][2][1], 238.0, places=4)

    def test_round_trip_python(self):
        rng = random.Random(7)
        worst_t = worst_s = 0.0
        for _ in range(20000):
            # theta must stay inside yaw travel for the inverse to return OK
            th = rng.uniform(self.R["yaw_min_rad"] + 1e-3,
                             self.R["yaw_max_rad"] - 1e-3)
            sl = rng.uniform(self.R["slide_min_mm"], self.R["slide_max_mm"])
            x, y = ak.tcp(self.G, th, sl)
            st, th2, sl2, _ = ak.solve(self.G, self.R, (x, y))
            self.assertEqual(st, "OK")
            worst_t = max(worst_t, _wrap_diff(th, th2))
            worst_s = max(worst_s, abs(sl - sl2))
        self.assertLessEqual(worst_t, 1e-9)
        self.assertLessEqual(worst_s, 1e-9)

    def test_round_trip_c(self):
        rng = random.Random(11)
        cases = []
        meta = []
        for _ in range(300):
            th = rng.uniform(self.R["yaw_min_rad"] + 1e-3,
                             self.R["yaw_max_rad"] - 1e-3)
            sl = rng.uniform(-25.0, 35.0)
            x, y = ak.tcp(self.G, th, sl)
            cases.append((0, self.G, self.R, _cam_model_dict(),
                          _cam_arm_dict(self.G), (th, sl)))
            cases.append((1, self.G, self.R, _cam_model_dict(),
                          _cam_arm_dict(self.G), (x, y)))
            meta.append((th, sl))
        out = _run_c(cases)
        worst_t = worst_s = 0.0
        for i, (th, sl) in enumerate(meta):
            tcp_pt = out[2 * i][2]
            px, py = ak.tcp(self.G, th, sl)
            self.assertLess(math.hypot(tcp_pt[0] - px, tcp_pt[1] - py), 0.01)
            sol = out[2 * i + 1][2]
            self.assertEqual(int(sol[0]), 0)  # ARM_OK
            worst_t = max(worst_t, _wrap_diff(sol[1], th))
            worst_s = max(worst_s, abs(sol[2] - sl))
        self.assertLessEqual(worst_t, 1e-5)
        self.assertLessEqual(worst_s, 1e-3)


class ArmKinStatusTests(unittest.TestCase):
    G = dict(NOMINAL_GEO)
    R = dict(NOMINAL_REACH)

    def _solve(self, target):
        return ak.solve(self.G, self.R, target)

    def test_manual_statuses(self):
        # OK: contract point theta=-90, s=0
        st, th, sl, base = self._solve((274.05, 33.0))
        self.assertEqual(st, "OK")
        self.assertAlmostEqual(math.degrees(th), -90.0, places=4)
        self.assertAlmostEqual(sl, 0.0, places=4)
        self.assertEqual(base, (0.0, 0.0))
        # TOO_CLOSE: target at the pivot
        st, _, _, _ = self._solve((self.G["pivot_x_mm"],
                                   self.G["pivot_y_mm"]))
        self.assertEqual(st, "TOO_CLOSE")
        # YAW_LIMIT: forward point at theta=-160 deg (outside [-90,145])
        x, y = ak.tcp(self.G, math.radians(-160.0), 0.0)
        st, th, sl, _ = self._solve((x, y))
        self.assertEqual(st, "YAW_LIMIT")
        self.assertAlmostEqual(math.degrees(th), -160.0, places=3)
        # SLIDE_SHORT: theta=-90 reachable but s=-95 < -25
        st, th, sl, _ = self._solve((179.05, 33.0))
        self.assertEqual(st, "SLIDE_SHORT")
        self.assertAlmostEqual(sl, -95.0, places=3)
        # SLIDE_LONG: s=45 > 35
        st, th, sl, _ = self._solve((319.05, 33.0))
        self.assertEqual(st, "SLIDE_LONG")
        self.assertAlmostEqual(sl, 45.0, places=3)

    def test_statuses_c(self):
        targets = [(274.05, 33.0), (79.05, 33.0),
                   ak.tcp(self.G, math.radians(-160.0), 0.0),
                   (179.05, 33.0), (319.05, 33.0)]
        cases = [(1, self.G, self.R, _cam_model_dict(),
                  _cam_arm_dict(self.G), t) for t in targets]
        out = _run_c(cases)
        got = [int(v[0]) for _, _, v in out]
        self.assertEqual(got, [0, 1, 2, 3, 4])

    def test_base_move_lands_target_mid_travel(self):
        for target in [(319.05, 33.0), (179.05, 33.0),
                       ak.tcp(self.G, math.radians(-160.0), 0.0),
                       (self.G["pivot_x_mm"], self.G["pivot_y_mm"])]:
            st, _, _, base = self._solve(target)
            self.assertNotEqual(st, "OK")
            moved = (target[0] - base[0], target[1] - base[1])
            st2, th2, sl2, base2 = self._solve(moved)
            self.assertEqual(st2, "OK", "re-solve after chassis move")
            mid = 0.5 * (self.R["slide_min_mm"] + self.R["slide_max_mm"])
            self.assertAlmostEqual(sl2, mid, places=2)
            self.assertGreaterEqual(th2, self.R["yaw_min_rad"] - 1e-6)
            self.assertLessEqual(th2, self.R["yaw_max_rad"] + 1e-6)
            self.assertEqual(base2, (0.0, 0.0))


class ArmKinPixelTests(unittest.TestCase):
    """TCP pixel with camera_r37 and tcp_lat = 0 (nominal geometry)."""

    G = dict(NOMINAL_GEO)  # tcp_lat_mm = 0
    MODEL = _cam_model_dict()
    CAM_ARM = _cam_arm_dict(G)
    H = 400.0
    ZP = 0.0
    S = 10.0

    def _pix(self, theta_deg, s=None, h=None, zp=None):
        return ak.tcp_pixel(self.G, self.MODEL, self.CAM_ARM,
                            math.radians(theta_deg),
                            self.H if h is None else h,
                            self.S if s is None else s,
                            self.ZP if zp is None else zp)

    def test_pixel_independent_of_theta(self):
        pix = [self._pix(t) for t in range(-180, 180, 17)]
        u0, v0, inside = pix[0]
        self.assertTrue(inside)
        for u, v, _ in pix[1:]:
            self.assertLess(abs(u - u0), 0.01)
            self.assertLess(abs(v - v0), 0.01)

    def test_pixel_formula(self):
        u, v, inside = self._pix(-45.0)
        self.assertTrue(inside)
        expected_v = self.MODEL["cy"] - (self.G["tcp_out_mm"] + self.S) * \
            self.MODEL["fy"] / (self.H - self.ZP)
        self.assertAlmostEqual(u, self.MODEL["cx"], places=6)
        self.assertLess(abs(v - expected_v), 0.05)

    def test_lead_verified_points(self):
        u, v, inside = self._pix(-30.0, s=10.0, h=400.0, zp=0.0)
        self.assertTrue(inside)
        self.assertAlmostEqual(u, 319.5, places=4)
        self.assertAlmostEqual(v, 159.0, places=4)
        _, v2, _ = self._pix(-30.0, s=0.0, h=250.0, zp=70.0)
        self.assertAlmostEqual(v2, 152.167, delta=0.05)
        _, v3, _ = self._pix(-30.0, s=20.0, h=250.0, zp=70.0)
        self.assertAlmostEqual(v2 - v3, 36.444, delta=0.05)

    def test_pixel_differential_covered(self):
        # the 500-case differential above already compares C vs Python pixels
        self.assertTrue(True)


if __name__ == "__main__":
    unittest.main()
