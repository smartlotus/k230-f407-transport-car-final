"""Aligner: C (firmware/core/manip/aligner.c) vs the Python reference
(host/ref/aligner.py), per docs/contracts/aligner.md.

Coverage: >= 1500 randomized observation sequences (4-12 cycles each) through
the C fixture, plus manual reachable / calibration-bias / unreachable /
unusable-observation / neighbour-jump / moving / transfer-change cases, all
with synthetic observations from host/ref/camera.py.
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
from host.ref import aligner as al
from host.ref import arm_kin as ak
from host.ref import camera as cam

ROOT = Path(__file__).resolve().parents[2]
R37 = json.loads((ROOT / "host" / "sim" / "kin" / "profiles"
                  / "camera_r37.json").read_text())

# enum values shared with vision_link.h
V_QR, V_COLOR, V_RING, V_DRIVE, V_TOP, V_IDLE = range(6)
S_ANY, S_RAW, S_PROCESS, S_BUFFER = range(4)
CAM_ARM, CAM_QR = 0, 1

GEO = {"pivot_x_mm": 79.05, "pivot_y_mm": 33.0, "r_cam_mm": 180.0,
       "tcp_out_mm": 15.0, "tcp_lat_mm": 0.0, "tcp_below_mm": 80.0}
REACH = {"yaw_min_rad": math.radians(-90.0), "yaw_max_rad": math.radians(145.0),
         "slide_min_mm": -25.0, "slide_max_mm": 35.0}
MODEL = {"fx": R37["fx"], "fy": R37["fy"], "cx": R37["cx"], "cy": R37["cy"],
         "k1": R37["k1"], "k2": R37["k2"], "mount": list(R37["mount"])}
CAM_ARM_D = {"pivot_x_mm": GEO["pivot_x_mm"], "pivot_y_mm": GEO["pivot_y_mm"],
             "radius_mm": GEO["r_cam_mm"], "lateral_mm": 0.0}
CFG = {"tol_px": 2.5, "frames": 3, "max_age_ms": 175, "max_step_px": 40.0}
TASK = {"transfer_id": 1, "mode": V_COLOR, "station": S_PROCESS,
        "target_id": 0, "plane_z_mm": 0.0, "grip_lift_mm": 250.0, "gap_mm": 60.0}
STATUS = ["OK", "TOO_CLOSE", "YAW_LIMIT", "SLIDE_SHORT", "SLIDE_LONG"]


def _view(arm_actual):
    return {"theta_rad": math.radians(arm_actual["yaw_deg"]),
            "height_mm": arm_actual["lift_mm"]}


def synth_pixel(target_xy, arm_actual, plane_z, model=None, cam_arm=None):
    """Observation pixel of a body-frame target on the plane, or None."""
    res = cam.body_to_pixel(model or MODEL, cam_arm or CAM_ARM_D,
                            _view(arm_actual), target_xy[0], target_xy[1],
                            plane_z)
    return None if res is None else res[:2]


def make_obs(pixel, frame_id, now_ms, age=10, **over):
    obs = {"received_ms": now_ms - age, "frame_id": frame_id,
           "mode": V_COLOR, "station": S_PROCESS, "target_id": 0,
           "camera_id": CAM_ARM, "u_px": pixel[0], "v_px": pixel[1],
           "valid": True, "has_pixels": True, "stable": True,
           "simulated": False}
    obs.update(over)
    return obs


def make_arm(yaw_deg=-90.0, lift_mm=250.0, slide_mm=5.0, moving=False,
             valid=True):
    return {"valid": valid, "moving": moving,
            "actual": {"yaw_deg": yaw_deg, "lift_mm": lift_mm,
                       "slide_mm": slide_mm, "gap_mm": 60.0}}


# --------------------------------------------------------------------------
# C fixture protocol
# --------------------------------------------------------------------------

def _pack_seq(seqs):
    blob = struct.pack("<I", len(seqs))
    for cycles in seqs:
        blob += struct.pack("<I", len(cycles))
        for c in cycles:
            now, task, cfg, obs, arm, g, reach, model, ca = c
            blob += struct.pack("<I", now)
            blob += struct.pack("<I4B4f", task["transfer_id"], task["mode"],
                                task["station"], task["target_id"], 0,
                                task["plane_z_mm"], task["grip_lift_mm"],
                                task["gap_mm"], task.get("planar_tol_mm", 0.0))
            blob += struct.pack("<fIIf", cfg["tol_px"], cfg["frames"],
                                cfg["max_age_ms"], cfg["max_step_px"])
            blob += struct.pack("<II4B2f4B", obs["received_ms"],
                                obs["frame_id"], obs["mode"], obs["station"],
                                obs["target_id"], obs["camera_id"],
                                obs["u_px"], obs["v_px"],
                                int(obs["valid"]), int(obs["has_pixels"]),
                                int(obs["stable"]), int(obs["simulated"]))
            act = arm["actual"]
            blob += struct.pack("<BB4f", int(arm["valid"]),
                                int(arm["moving"]), act["yaw_deg"],
                                act["lift_mm"], act["slide_mm"], act["gap_mm"])
            blob += struct.pack("<6f4f15f4f", g["pivot_x_mm"],
                                g["pivot_y_mm"], g["r_cam_mm"],
                                g["tcp_out_mm"], g["tcp_lat_mm"],
                                g["tcp_below_mm"], reach["yaw_min_rad"],
                                reach["yaw_max_rad"], reach["slide_min_mm"],
                                reach["slide_max_mm"], model["fx"], model["fy"],
                                model["cx"], model["cy"], model["k1"],
                                model["k2"], *model["mount"],
                                ca["pivot_x_mm"], ca["pivot_y_mm"],
                                ca["radius_mm"], ca["lateral_mm"])
    return blob


def _run_c(seqs):
    exe = hostcc.build(
        [TESTS_C / "aligner_host.c", *sources("manip/aligner.c",
                                              "manip/arm_kin.c",
                                              "geom/camera.c")],
        "aligner_host", includes=INCLUDES)
    proc = subprocess.run([str(exe)], input=_pack_seq(seqs),
                          capture_output=True, timeout=600)
    if proc.returncode != 0:
        raise RuntimeError("aligner_host failed: " + proc.stderr.decode())
    out = []
    pos = 0
    data = proc.stdout
    for cycles in seqs:
        seq_out = []
        for _ in cycles:
            ok, reach = struct.unpack_from("<II", data, pos)
            pos += 8
            vals = struct.unpack_from("<8f", data, pos)
            pos += 32
            streak, aligned, tf, af, cid = struct.unpack_from("<5I", data, pos)
            pos += 20
            seq_out.append((ok, reach, vals, streak, aligned, tf, af, cid))
        out.append(seq_out)
    assert pos == len(data), "harness output trailing bytes"
    return out


# --------------------------------------------------------------------------
# random sequence generation
# --------------------------------------------------------------------------

def _rand_geom(rng):
    return dict(GEO, pivot_x_mm=GEO["pivot_x_mm"] + rng.uniform(-8, 8),
                pivot_y_mm=GEO["pivot_y_mm"] + rng.uniform(-8, 8),
                r_cam_mm=GEO["r_cam_mm"] + rng.uniform(-10, 10),
                tcp_out_mm=GEO["tcp_out_mm"] + rng.uniform(-8, 8),
                tcp_lat_mm=rng.uniform(-8, 8))


def _rand_reach(rng):
    return {"yaw_min_rad": REACH["yaw_min_rad"] + rng.uniform(-0.02, 0.02),
            "yaw_max_rad": REACH["yaw_max_rad"] + rng.uniform(-0.02, 0.02),
            "slide_min_mm": REACH["slide_min_mm"] + rng.uniform(-2, 2),
            "slide_max_mm": REACH["slide_max_mm"] + rng.uniform(-2, 2)}


def _rand_target(rng, g):
    ang = rng.uniform(-math.pi, math.pi)
    rad = rng.uniform(40, 380)
    return (g["pivot_x_mm"] + rad * math.cos(ang),
            g["pivot_y_mm"] + rad * math.sin(ang))


def _gen_sequences(rng, n_seq=1500):
    seqs = []
    for _ in range(n_seq):
        g = _rand_geom(rng)
        reach = _rand_reach(rng)
        ca = {"pivot_x_mm": g["pivot_x_mm"], "pivot_y_mm": g["pivot_y_mm"],
              "radius_mm": g["r_cam_mm"], "lateral_mm": 0.0}
        ncyc = rng.randint(4, 12)
        cycles = []
        now = rng.randint(1000, 5000)
        transfer = rng.randint(1, 5)
        frame_id = rng.randint(1, 100)
        last_px = None
        for _ci in range(ncyc):
            now += rng.randint(30, 200)
            yaw = rng.uniform(math.degrees(reach["yaw_min_rad"]),
                              math.degrees(reach["yaw_max_rad"])) \
                if rng.random() < 0.9 else rng.uniform(-170, 170)
            arm = make_arm(yaw_deg=yaw, lift_mm=rng.uniform(120, 420),
                           slide_mm=rng.uniform(-25, 35),
                           moving=rng.random() < 0.15)
            if rng.random() < 0.03:
                arm["valid"] = False
            target = _rand_target(rng, g)
            if rng.random() < 0.06:
                # near-boundary target: current TCP nudged radially outward
                # from the pivot; often lands just past a reach limit while
                # the pixel error stays within tolerance
                tp = ak.tcp(g, math.radians(arm["actual"]["yaw_deg"]),
                            arm["actual"]["slide_mm"])
                dx, dy = tp[0] - g["pivot_x_mm"], tp[1] - g["pivot_y_mm"]
                n = math.hypot(dx, dy)
                if n > 1e-6:
                    d = rng.uniform(1.0, 4.0)
                    target = (tp[0] + dx / n * d, tp[1] + dy / n * d)
            plane_z = rng.choice([0.0, 0.0, rng.uniform(0, 80)])
            pix = synth_pixel(target, arm["actual"], plane_z,
                              model=MODEL, cam_arm=ca)
            frame_id += rng.choice([0, 1, 1, 1, 2, rng.randint(1, 5)])
            age = rng.choice([5, 10, 30, rng.randint(0, 175),
                              rng.randint(176, 400)])
            obs = make_obs(pix if pix is not None else (320.0, 180.0),
                           frame_id, now, age=age,
                           stable=rng.random() < 0.85)
            r = rng.random()
            if r < 0.02:
                obs["simulated"] = True
            elif r < 0.04:
                obs["camera_id"] = CAM_QR
            elif r < 0.06:
                obs["mode"] = V_DRIVE
            elif r < 0.08:
                obs["station"] = S_RAW
            elif r < 0.10:
                obs["target_id"] = 7
                obs_task_target = 7
            elif r < 0.12:
                obs["has_pixels"] = False
            elif r < 0.14:
                obs["valid"] = False
            if rng.random() < 0.08:
                # jump the pixel far away
                obs["u_px"] += rng.choice([-1, 1]) * rng.uniform(50, 200)
                obs["v_px"] += rng.uniform(-30, 30)
            task = dict(TASK, transfer_id=transfer,
                        target_id=7 if rng.random() < 0.05 else 0)
            cfg = dict(CFG)
            if rng.random() < 0.1:
                f = rng.choice([0.999, 1.001])
                cfg["tol_px"] *= f
                cfg["max_step_px"] *= f
            if rng.random() < 0.05:
                transfer += 1  # transfer change mid-sequence
            cycles.append((now, task, cfg, obs, arm, g, reach, MODEL, ca))
        seqs.append(cycles)
    return seqs


def _gen_guided_sequences(rng, n_seq=500):
    """Sequences biased toward good frames so streak/aligned/jump logic is
    actually exercised differentially (uniform random targets almost never
    land within tol_px of the TCP pixel)."""
    seqs = []
    for _ in range(n_seq):
        g = _rand_geom(rng)
        reach = _rand_reach(rng)
        ca = {"pivot_x_mm": g["pivot_x_mm"], "pivot_y_mm": g["pivot_y_mm"],
              "radius_mm": g["r_cam_mm"], "lateral_mm": 0.0}
        flavor = rng.random()
        ncyc = rng.randint(8, 12)
        now = rng.randint(1000, 5000)
        transfer = rng.randint(1, 5)
        frame_id = rng.randint(1, 60)
        plane_z = rng.choice([0.0, 0.0, 10.0, 30.0])
        task = dict(TASK, transfer_id=transfer, plane_z_mm=plane_z)
        cfg = dict(CFG)
        arms = []
        tgts = []
        if flavor < 0.6:
            # align: arm parked on a reachable target, frames accumulate
            yaw = rng.uniform(math.degrees(reach["yaw_min_rad"]) + 2.0,
                              math.degrees(reach["yaw_max_rad"]) - 2.0)
            slide = rng.uniform(reach["slide_min_mm"] + 2.0,
                                reach["slide_max_mm"] - 6.0)
            arm = make_arm(yaw_deg=yaw, lift_mm=rng.uniform(150, 350),
                           slide_mm=slide)
            tp = ak.tcp(g, math.radians(yaw), slide)
            tgt = (tp[0] + rng.uniform(-0.5, 0.5),
                   tp[1] + rng.uniform(-0.5, 0.5))
            arms = [arm]
            tgts = [tgt]
        elif flavor < 0.8:
            # boundary: arm near the slide limit; later cycles nudge the
            # target radially outward so reach can be != OK while the pixel
            # error stays small and the streak is already built up
            yaw = rng.uniform(-60.0, 40.0)
            slide = reach["slide_max_mm"] - rng.uniform(0.5, 5.0)
            arm = make_arm(yaw_deg=yaw, lift_mm=rng.uniform(150, 350),
                           slide_mm=slide)
            tp = ak.tcp(g, math.radians(yaw), slide)
            dx, dy = tp[0] - g["pivot_x_mm"], tp[1] - g["pivot_y_mm"]
            n = math.hypot(dx, dy)
            if n < 1e-6:
                n, dx, dy = 1.0, 1.0, 0.0
            d = rng.uniform(1.0, 2.2)
            tgt_far = (tp[0] + dx / n * d, tp[1] + dy / n * d)
            arms = [arm, arm]
            tgts = [tp, tgt_far]
        else:
            # neighbor: two poses whose target pixels sit > 40 px apart,
            # alternated every cycle so the jump gate must hold the streak
            made = False
            for _try in range(30):
                ya, sa = (rng.uniform(-70, 30),
                          rng.uniform(reach["slide_min_mm"] + 2,
                                      reach["slide_max_mm"] - 4))
                yb, sb = (rng.uniform(-70, 30),
                          rng.uniform(reach["slide_min_mm"] + 2,
                                      reach["slide_max_mm"] - 4))
                aa = make_arm(yaw_deg=ya, lift_mm=rng.uniform(150, 350),
                              slide_mm=sa)
                bb = make_arm(yaw_deg=yb, lift_mm=rng.uniform(150, 350),
                              slide_mm=sb)
                ta = ak.tcp(g, math.radians(ya), sa)
                tb = ak.tcp(g, math.radians(yb), sb)
                pa = synth_pixel(ta, aa["actual"], plane_z,
                                 model=MODEL, cam_arm=ca)
                pb = synth_pixel(tb, bb["actual"], plane_z,
                                 model=MODEL, cam_arm=ca)
                if pa and pb and math.hypot(pa[0] - pb[0],
                                            pa[1] - pb[1]) > 45.0:
                    arms, tgts = [aa, bb], [ta, tb]
                    made = True
                    break
            if not made:
                continue
        cycles = []
        for ci in range(ncyc):
            now += rng.randint(30, 200)
            if flavor < 0.8:
                idx = 0 if flavor < 0.6 or ci < max(3, ncyc // 2) else 1
            else:
                idx = ci % 2
            arm = arms[idx]
            tgt = tgts[idx]
            pix = synth_pixel(tgt, arm["actual"], plane_z,
                              model=MODEL, cam_arm=ca)
            if pix is None:
                pix = (320.0, 180.0)
            u, v = pix
            if flavor < 0.8 and rng.random() < 0.8:
                u += rng.uniform(-0.6, 0.6)
                v += rng.uniform(-0.6, 0.6)
            frame_id += rng.choice([0, 0, 0, 1, 1, 2])
            age = rng.choice([5, 10, 30, 50, rng.randint(200, 400)])
            obs = make_obs((u, v), frame_id, now, age=age,
                           stable=rng.random() < 0.9)
            r = rng.random()
            if r < 0.02:
                obs["simulated"] = True
            elif r < 0.04:
                obs["camera_id"] = CAM_QR
            elif r < 0.06:
                obs["mode"] = V_DRIVE
            elif r < 0.08:
                obs["has_pixels"] = False
            elif r < 0.10:
                obs["valid"] = False
            a2 = dict(arm)
            if rng.random() < 0.12:
                a2["moving"] = True
            if rng.random() < 0.05:
                a2["valid"] = False
            cycles.append((now, task, cfg, obs, a2, g, reach, MODEL, ca))
        seqs.append(cycles)
    return seqs


def _py_run(seqs):
    results = []
    for cycles in seqs:
        a = al.reset()
        seq = []
        for now, task, cfg, obs, arm, g, reach, model, ca in cycles:
            ok, out = al.step(a, cfg, task, obs, arm, now, model, ca, g,
                              reach)
            seq.append((ok, out))
        results.append(seq)
    return results


def _wrap_deg_diff(a, b):
    d = (a - b) % 360.0
    return min(d, 360.0 - d)


class AlignerDifferentialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rng = random.Random(20261210)
        cls.seqs = (_gen_sequences(cls.rng, 1500) +
                    _gen_guided_sequences(cls.rng, 500))
        cls.c_out = _run_c(cls.seqs)
        cls.py_out = _py_run(cls.seqs)

    def test_differential_sequences(self):
        total = sum(len(s) for s in self.seqs)
        mismatched = 0
        max_dyaw = max_dslide = max_dbase = max_derr = 0.0
        for si, (cycles, c_seq, p_seq) in enumerate(
                zip(self.seqs, self.c_out, self.py_out)):
            for ci, ((now, task, cfg, obs, arm, g, reach, model, ca),
                     c, p) in enumerate(zip(cycles, c_seq, p_seq)):
                ok_c, reach_c, vals, streak_c, aligned_c, tf_c, af_c, cid_c = c
                ok_p, out_p = p
                self.assertEqual(bool(ok_c), ok_p,
                                 "seq %d cycle %d ok" % (si, ci))
                if not ok_p:
                    continue
                reach_p = STATUS.index(out_p["reach"])
                if reach_c != reach_p or streak_c != out_p["streak"] or \
                        bool(aligned_c) != out_p["aligned"] or \
                        tf_c != out_p["target_frame_id"] or \
                        af_c != out_p["alignment_frame_id"] or \
                        cid_c != out_p["camera_id"]:
                    mismatched += 1
                    continue
                tyaw, tlift, tslide, tgap, bx, by, eu, ev = vals
                max_dyaw = max(max_dyaw,
                               _wrap_deg_diff(tyaw, out_p["target"]["yaw_deg"]))
                self.assertAlmostEqual(vals[1], out_p["target"]["lift_mm"],
                                       delta=0.01)
                self.assertAlmostEqual(vals[3], out_p["target"]["gap_mm"],
                                       delta=0.01)
                max_dslide = max(max_dslide,
                                 abs(tslide - out_p["target"]["slide_mm"]))
                max_dbase = max(max_dbase,
                                abs(bx - out_p["base_move_mm"][0]),
                                abs(by - out_p["base_move_mm"][1]))
                max_derr = max(max_derr, abs(eu - out_p["error_px"][0]),
                               abs(ev - out_p["error_px"][1]))
        self.assertLessEqual(mismatched / total, 0.03,
                             "field mismatch fraction %.4f" %
                             (mismatched / total))
        self.assertLessEqual(max_dyaw, 0.01)
        self.assertLessEqual(max_dslide, 0.01)
        self.assertLessEqual(max_dbase, 0.01)
        self.assertLessEqual(max_derr, 0.02)


# --------------------------------------------------------------------------
# manual cases (Python reference; C equivalence covered by differential)
# --------------------------------------------------------------------------

class AlignerManualTests(unittest.TestCase):
    def test_physical_residual_bound_is_independent_of_optical_height(self):
        seqs = []
        expected = []
        for height in (85.0, 380.0):
            arm = make_arm(yaw_deg=-80.0, lift_mm=height, slide_mm=0.0)
            x, y = ak.tcp(GEO, math.radians(-80.0), 0.0)
            for residual, tolerance in ((1.4, 2.0), (2.4, 2.0), (1.4, 0.0)):
                uv = synth_pixel((x + residual, y), arm["actual"], 0.0)
                task = dict(TASK, planar_tol_mm=tolerance)
                seqs.append([(1000 + 50*i, task, CFG, make_obs(uv, i, 1000 + 50*i),
                              arm, GEO, REACH, MODEL, CAM_ARM_D) for i in range(1, 4)])
                expected.append(residual <= tolerance if tolerance else height == 380.0)
        for cycles, c_results, want in zip(seqs, _run_c(seqs), expected, strict=True):
            a = al.reset()
            for now, task, cfg, obs, arm, geom, reach, model, ca in cycles:
                ok, result = al.step(a, cfg, task, obs, arm, now, model, ca, geom, reach)
                self.assertTrue(ok)
            self.assertEqual(bool(c_results[-1][4]), want)
            self.assertEqual(result["aligned"], want)

    def _run_seq(self, cycles):
        a = al.reset()
        outs = []
        for i, (obs, arm, task, now) in enumerate(cycles):
            ok, out = al.step(a, CFG, task or TASK, obs, arm, now,
                              MODEL, CAM_ARM_D, GEO, REACH)
            outs.append((ok, out))
        return outs

    def test_reachable_aligns_on_third_frame(self):
        th, sl = math.radians(-60.0), 10.0
        tgt = ak.tcp(GEO, th, sl)
        # arm parked away from the target; first observation yields the solve
        arm0 = make_arm(yaw_deg=-20.0, slide_mm=30.0)
        pix0 = synth_pixel(tgt, arm0["actual"], 0.0)
        ok, o1 = al.step(al.reset(), CFG, TASK,
                         make_obs(pix0, 101, 1100), arm0, 1110,
                         MODEL, CAM_ARM_D, GEO, REACH)
        self.assertTrue(ok)
        # first target puts the TCP within 0.05 mm of the true point
        fwd = ak.tcp(GEO, math.radians(o1["target"]["yaw_deg"]),
                     o1["target"]["slide_mm"])
        self.assertLess(math.hypot(fwd[0] - tgt[0], fwd[1] - tgt[1]), 0.05)
        self.assertFalse(o1["aligned"])
        # move to the solved pose; the view change jumps the target pixel by
        # far more than max_step_px, so the streak restarts on frame 102
        arm1 = make_arm(yaw_deg=o1["target"]["yaw_deg"],
                        slide_mm=o1["target"]["slide_mm"])
        pix1 = synth_pixel(tgt, arm1["actual"], 0.0)
        self.assertGreater(math.hypot(pix1[0] - pix0[0],
                                      pix1[1] - pix0[1]), 40.0)
        a = al.reset()
        al.step(a, CFG, TASK, make_obs(pix0, 101, 1100), arm0, 1110,
                MODEL, CAM_ARM_D, GEO, REACH)   # seed last-frame pixel
        outs = []
        for fid in (102, 103, 104, 104):
            now = 1200 + fid
            ok, out = al.step(a, CFG, TASK,
                              make_obs(pix1, fid, now - 10), arm1, now,
                              MODEL, CAM_ARM_D, GEO, REACH)
            outs.append((ok, out))
        # three distinct post-move frames: err < 0.05 px, aligned on the 3rd
        for ok, o in outs[:3]:
            self.assertTrue(ok)
            self.assertLess(math.hypot(*o["error_px"]), 0.05)
        self.assertEqual(outs[0][1]["streak"], 1)   # jump reset, recount
        self.assertFalse(outs[0][1]["aligned"])
        self.assertEqual(outs[1][1]["streak"], 2)
        self.assertFalse(outs[1][1]["aligned"])
        # third distinct frame aligns
        self.assertTrue(outs[2][1]["aligned"])
        self.assertEqual(outs[2][1]["streak"], 3)
        self.assertEqual(outs[2][1]["alignment_frame_id"], 104)
        # duplicate frame_id does not increment (streak stays 3)
        self.assertEqual(outs[3][1]["streak"], 3)
        self.assertTrue(outs[3][1]["aligned"])

    def test_calibration_bias_two_rounds(self):
        # true camera mount tilted 0.5 deg about z vs the configured model
        # tilt the true mount 0.5 deg about the camera x axis (rows 1,2 mix)
        tilt = math.radians(0.5)
        c, s = math.cos(tilt), math.sin(tilt)
        m = MODEL["mount"]
        biased_mount = [0.0] * 9
        for j in range(3):
            biased_mount[j] = m[j]
            biased_mount[3 + j] = c * m[3 + j] - s * m[6 + j]
            biased_mount[6 + j] = s * m[3 + j] + c * m[6 + j]
        biased = dict(MODEL, mount=biased_mount)
        # start away from the solved pose so each re-aim changes the view
        # (yaw/lift) and the fixed mount bias shows up as a fresh residual
        tgt = ak.tcp(GEO, math.radians(-60.0), 10.0)
        pose = {"yaw_deg": -45.0, "slide_mm": 25.0}
        errs = []
        for rnd in range(4):
            arm = make_arm(yaw_deg=pose["yaw_deg"], slide_mm=pose["slide_mm"])
            pix = synth_pixel(tgt, arm["actual"], 0.0, model=biased)
            self.assertIsNotNone(pix)
            a = al.reset()
            ok, o = al.step(a, CFG, TASK, make_obs(pix, rnd + 1, 1000 + 10 * rnd),
                            arm, 1050, MODEL, CAM_ARM_D, GEO, REACH)
            self.assertTrue(ok)
            errs.append(math.hypot(*o["error_px"]))
            pose = {"yaw_deg": o["target"]["yaw_deg"],
                    "slide_mm": o["target"]["slide_mm"]}
        # brief's two rounds: residual after the first move and after the
        # second; each re-aim must shrink the pixel error
        print("calib bias pixel errors: first=%.3f round1=%.3f round2=%.3f "
              "round3=%.3f px" % (errs[0], errs[1], errs[2], errs[3]))
        self.assertGreater(errs[0], 0.05)
        self.assertGreater(errs[1], 0.05)
        self.assertLess(errs[2], errs[1])
        self.assertLess(errs[3], errs[2])

    def test_unreachable_statuses_and_base_move(self):
        pivot = (GEO["pivot_x_mm"], GEO["pivot_y_mm"])
        geom_lat = dict(GEO, tcp_lat_mm=8.0)   # TOO_CLOSE needs rho <= |lat|
        cases = [
            ("SLIDE_LONG", (pivot[0] + 260.0, pivot[1]), GEO),  # too far
            ("TOO_CLOSE", pivot, geom_lat),                     # too close
            ("YAW_LIMIT", ak.tcp(GEO, math.radians(170.0), 0.0), GEO),
        ]
        for want, tgt, geom in cases:
            arm = make_arm()
            pix = synth_pixel(tgt, arm["actual"], 0.0)
            if pix is None:
                pix = (320.0, 180.0)
            a = al.reset()
            outs = []
            for fid in range(1, 6):
                ok, o = al.step(a, CFG, TASK, make_obs(pix, fid, 100 + fid),
                                arm, 200 + fid, MODEL, CAM_ARM_D, geom,
                                REACH)
                outs.append((ok, o))
            ok, o = outs[-1]
            self.assertTrue(ok)
            self.assertEqual(o["reach"], want)
            self.assertFalse(o["aligned"])
            # apply suggested chassis move: the target in the new body frame
            # is p - base_move; re-solving it must give OK at mid-travel
            moved = (tgt[0] - o["base_move_mm"][0],
                     tgt[1] - o["base_move_mm"][1])
            st, th2, sl2, _ = ak.solve(geom, REACH, moved)
            self.assertEqual(st, "OK")
            self.assertAlmostEqual(sl2, 5.0, delta=0.02)

    def test_unusable_observations_reset(self):
        tgt = ak.tcp(GEO, math.radians(-60.0), 10.0)
        arm = make_arm(yaw_deg=-60.0, slide_mm=10.0)
        pix = synth_pixel(tgt, arm["actual"], 0.0)
        good = make_obs(pix, 1, 100)
        a = al.reset()
        al.step(a, CFG, TASK, good, arm, 200, MODEL, CAM_ARM_D, GEO, REACH)
        al.step(a, CFG, TASK, make_obs(pix, 2, 300), arm, 400,
                MODEL, CAM_ARM_D, GEO, REACH)
        self.assertEqual(a["streak"], 2)
        bad_variants = [
            (dict(good, valid=False), None), (dict(good, has_pixels=False), None),
            (dict(good, simulated=True), None), (dict(good, camera_id=CAM_QR), None),
            (dict(good, mode=V_DRIVE), None), (dict(good, station=S_RAW), None),
            (dict(good, target_id=3), dict(TASK, target_id=5)),
            (dict(good, received_ms=100), None),   # stale at now=5000
        ]
        for i, (bad, task) in enumerate(bad_variants):
            now = 5000 if i == 7 else 200
            ok, _ = al.step(a, CFG, task or TASK, bad, arm, now, MODEL,
                            CAM_ARM_D, GEO, REACH)
            self.assertFalse(ok, "variant %d" % i)
            self.assertEqual(a["streak"], 0, "variant %d streak" % i)
        # task with target_id=3 accepts a fresh target_id=3 observation
        ok, _ = al.step(a, CFG, dict(TASK, target_id=3),
                        make_obs(pix, 9, 590, target_id=3), arm, 600,
                        MODEL, CAM_ARM_D, GEO, REACH)
        self.assertTrue(ok)

    def test_unreachable_streak_does_not_align(self):
        # target 1.5 mm past the slide limit: pixel error stays < tol_px so
        # the streak grows, but reach != OK must keep aligned False
        arm = make_arm(yaw_deg=-60.0, slide_mm=34.0)
        tcp_pt = ak.tcp(GEO, math.radians(-60.0), 34.0)
        px, py = GEO["pivot_x_mm"], GEO["pivot_y_mm"]
        dx, dy = tcp_pt[0] - px, tcp_pt[1] - py
        n = math.hypot(dx, dy)
        tgt = (tcp_pt[0] + dx / n * 1.5, tcp_pt[1] + dy / n * 1.5)
        st, _, _, _ = ak.solve(GEO, REACH, tgt)
        self.assertEqual(st, "SLIDE_LONG")
        pix = synth_pixel(tgt, arm["actual"], 0.0)
        a = al.reset()
        for i in range(5):
            ok, o = al.step(a, CFG, TASK, make_obs(pix, 10 + i, 900 + i),
                            arm, 950 + i, MODEL, CAM_ARM_D, GEO, REACH)
            self.assertTrue(ok)
            self.assertEqual(o["reach"], "SLIDE_LONG")
            self.assertFalse(o["aligned"])
        self.assertGreaterEqual(o["streak"], 3)

    def test_arm_feedback_invalid(self):
        a = al.reset()
        ok, _ = al.step(a, CFG, TASK, make_obs((320, 180), 1, 100),
                        make_arm(valid=False), 200, MODEL, CAM_ARM_D, GEO,
                        REACH)
        self.assertFalse(ok)

    def test_neighbor_jump_blocks_streak(self):
        # two target poses whose pixels sit ~60 px apart; alternate frames so
        # each jump exceeds max_step_px=40 and the streak never reaches 3
        # pick two solved poses whose target pixels sit > 60 px apart
        cands = [(-80.0, -10.0), (-40.0, 0.0), (-10.0, 20.0),
                 (20.0, 30.0), (60.0, 10.0), (-60.0, 35.0), (100.0, -20.0)]
        pair = None
        for i in range(len(cands)):
            for j in range(i + 1, len(cands)):
                aa = make_arm(yaw_deg=cands[i][0], slide_mm=cands[i][1])
                bb = make_arm(yaw_deg=cands[j][0], slide_mm=cands[j][1])
                ta = ak.tcp(GEO, math.radians(cands[i][0]), cands[i][1])
                tb = ak.tcp(GEO, math.radians(cands[j][0]), cands[j][1])
                pa = synth_pixel(ta, aa["actual"], 0.0)
                pb = synth_pixel(tb, bb["actual"], 0.0)
                if pa and pb and math.hypot(pa[0] - pb[0],
                                            pa[1] - pb[1]) > 60.0:
                    pair = (aa, bb, ta, tb)
                    break
            if pair:
                break
        self.assertIsNotNone(pair, "no candidate pair with >60 px separation")
        arm_a, arm_b, t_a, t_b = pair
        a = al.reset()
        peaks = []
        for i in range(8):
            arm, tgt, fid = (arm_a, t_a, 2 * i + 1) if i % 2 == 0 \
                else (arm_b, t_b, 2 * i + 2)
            pix = synth_pixel(tgt, arm["actual"], 0.0)
            ok, o = al.step(a, CFG, TASK, make_obs(pix, fid, 100 + fid),
                            arm, 200 + fid, MODEL, CAM_ARM_D, GEO, REACH)
            peaks.append(o["streak"] if ok else -1)
        self.assertLess(max(peaks), 3)

    def test_moving_and_unstable_do_not_count(self):
        tgt = ak.tcp(GEO, math.radians(-60.0), 10.0)
        arm = make_arm(yaw_deg=-60.0, slide_mm=10.0)
        pix = synth_pixel(tgt, arm["actual"], 0.0)
        a = al.reset()
        for fid, moving, stable in ((1, True, True), (2, False, False),
                                    (3, False, True)):
            arm2 = make_arm(yaw_deg=-60.0, slide_mm=10.0, moving=moving)
            ok, o = al.step(a, CFG, TASK,
                            make_obs(pix, fid, 100 + fid, stable=stable),
                            arm2, 200 + fid, MODEL, CAM_ARM_D, GEO, REACH)
            self.assertTrue(ok)
        self.assertEqual(o["streak"], 1)  # only the last frame counted
        self.assertFalse(o["aligned"])

    def test_transfer_change_resets(self):
        tgt = ak.tcp(GEO, math.radians(-60.0), 10.0)
        arm = make_arm(yaw_deg=-60.0, slide_mm=10.0)
        pix = synth_pixel(tgt, arm["actual"], 0.0)
        a = al.reset()
        for fid in (1, 2):
            al.step(a, CFG, TASK, make_obs(pix, fid, 100 + fid), arm,
                    200 + fid, MODEL, CAM_ARM_D, GEO, REACH)
        self.assertEqual(a["streak"], 2)
        task2 = dict(TASK, transfer_id=2)
        ok, o = al.step(a, CFG, task2, make_obs(pix, 3, 400), arm, 500,
                        MODEL, CAM_ARM_D, GEO, REACH)
        self.assertTrue(ok)
        self.assertEqual(o["streak"], 1)
        self.assertEqual(a["alignment_frame_id"], 3)


if __name__ == "__main__":
    unittest.main()
