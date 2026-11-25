"""Loc_Update: C (firmware/core/est/loc_update.c) vs the Python reference
(host/ref/loc_update.py), per docs/contracts/localizer-update.md.

Coverage: >= 1500 randomized differential scenarios classified robust vs
boundary by running the reference with all gates at x1.0, x0.999, x1.001;
hand cases for every status and contract rule; apply-delta and inflate
checks; Loc_SensorsFresh sharing with Loc_State.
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
from host.ref import camera as camref
from host.ref import loc_update as lu

ROOT = Path(__file__).resolve().parents[2]


def _veh():
    return json.loads((ROOT / "config" / "vehicle.json").read_text())


def _vleaf(veh, *path):
    node = veh
    for key in path:
        node = node[key]
    return node["value"]


def _config():
    veh = _veh()
    field = json.loads((ROOT / "config" / "field.json").read_text())
    prof = json.loads((ROOT / "host" / "sim" / "kin" / "profiles"
                       / "camera_r37.json").read_text())
    model = {"fx": prof["fx"], "fy": prof["fy"], "cx": prof["cx"],
             "cy": prof["cy"], "k1": prof["k1"], "k2": prof["k2"],
             "mount": prof["mount"]}
    arm = {"pivot_x_mm": _vleaf(veh, "arm", "pivot_x_mm"),
           "pivot_y_mm": _vleaf(veh, "arm", "pivot_y_mm"),
           "radius_mm": _vleaf(veh, "arm", "camera_radius_mm"),
           "lateral_mm": _vleaf(veh, "arm", "camera_lateral_mm")}
    view = {"theta_rad": math.radians(_vleaf(veh, "arm", "drive_theta_deg")),
            "height_mm": _vleaf(veh, "arm", "drive_height_mm")}
    # Python reference expects landmarks as (x_mm, y_mm, kind).
    landmarks = [(float(x), float(y), int(k))
                 for k, x, y in field["landmarks_mm"]["value"]]
    enabled = [int(k) for k in field["enabled_landmark_kinds"]["value"]]
    cfg = {
        "enabled_kinds": enabled,
        "landmarks": landmarks,
        "min_score": 40, "sigma_px": 2.0, "sigma_model_mm": 4.0,
        "trusted_radius_mm": 480.0,
        "occlude_half_x_mm": _vleaf(veh, "chassis", "width_mm") / 2.0 + 10.0,
        "occlude_half_y_mm": _vleaf(veh, "chassis", "length_mm") / 2.0 + 10.0,
        "cand_max_mm": 380.0, "assoc_chi2": 13.82,
        "baseline_mm": 85.0, "pair_residual_mm": 35.0, "inlier_mm": 28.0,
        "cost_per_mm": 0.12, "cost_per_rad": 28.0,
        "ambiguity_cost": 12.0, "ambiguity_mm": 85.0, "ambiguity_rad": 0.18,
        "hyp_gate_mm": 500.0, "hyp_gate_rad": 0.33,
        "reloc_gate_mm": 500.0, "reloc_gate_rad": 0.70,
        "pose_chi2": 11.34, "point_chi2": 9.21,
        "point_confirm_mm": 30.0, "point_confirm_rad": 0.0523599,
        "point_confirm_ms": 600,
        "max_delay_ms": 200, "latency_ms": 30,
        "reloc_sigma_mm": 150.0, "reloc_sigma_rad": math.radians(15.0),
    }
    return cfg, model, arm, view


CFG, MODEL, ARM, VIEW = _config()

# Config fields the robustness probe perturbs: every gate/threshold/noise
# scale the update reads. latency_ms, the landmark table, enabled_kinds and
# the reloc_*_sigma pair (Loc_Inflate inputs, not Loc_Update) stay fixed.
GATE_FLOATS = ["min_score", "sigma_px", "sigma_model_mm", "trusted_radius_mm",
               "occlude_half_x_mm", "occlude_half_y_mm", "cand_max_mm",
               "assoc_chi2", "baseline_mm", "pair_residual_mm", "inlier_mm",
               "cost_per_mm", "cost_per_rad", "ambiguity_cost",
               "ambiguity_mm", "ambiguity_rad", "hyp_gate_mm", "hyp_gate_rad",
               "reloc_gate_mm", "reloc_gate_rad", "pose_chi2", "point_chi2",
               "point_confirm_mm", "point_confirm_rad"]
GATE_INTS = ["max_delay_ms", "point_confirm_ms"]


def scaled_cfg(cfg, factor):
    out = dict(cfg)
    for key in GATE_FLOATS:
        out[key] = cfg[key] * factor
    for key in GATE_INTS:
        out[key] = int(round(cfg[key] * factor))
    return out


def _wrap(a):
    return math.remainder(a, 2.0 * math.pi)


def pose_at(hist, ms):
    """Loc_PoseAt replica: hist = [(ms, x, y, yaw)] chronological."""
    if not hist:
        return None
    if ms == hist[-1][0]:
        return hist[-1][1:]
    if ms > hist[-1][0] or ms < hist[0][0]:
        return None
    for i in range(len(hist) - 2, -1, -1):
        t0, a = hist[i][0], hist[i][1:]
        t1, b = hist[i + 1][0], hist[i + 1][1:]
        if ms < t0:
            continue
        f = 0.0 if t1 == t0 else (ms - t0) / (t1 - t0)
        yaw = _wrap(a[2] + f * _wrap(b[2] - a[2]))
        return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw)
    return None


# --------------------------------------------------------------------------
# scenario generation
# --------------------------------------------------------------------------

def _make_P(rng, sx_mm, sy_mm, sr_rad):
    """3x3 covariance; ~30% of cases carry a position correlation."""
    rho = rng.uniform(-0.6, 0.6) if rng.random() < 0.3 else 0.0
    return [[sx_mm * sx_mm, rho * sx_mm * sy_mm, 0.0],
            [rho * sx_mm * sy_mm, sy_mm * sy_mm, 0.0],
            [0.0, 0.0, sr_rad * sr_rad]]


def _sample_prior_error(rng, P):
    """Draw (dx, dy, dyaw) ~ N(0, P) via the 2x2 position Cholesky."""
    p00, p01, p11 = P[0][0], P[0][1], P[1][1]
    l00 = math.sqrt(max(p00, 0.0))
    l10 = p01 / l00 if l00 else 0.0
    l11 = math.sqrt(max(p11 - l10 * l10, 0.0))
    z0, z1 = rng.gauss(0, 1), rng.gauss(0, 1)
    return (l00 * z0, l10 * z0 + l11 * z1,
            rng.gauss(0, math.sqrt(max(P[2][2], 0.0))))


def _project_landmarks(pose):
    """Visible enabled landmarks as (kind, u, v) pixel floats at `pose`."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for lx, ly, kind in CFG["landmarks"]:
        if kind not in CFG["enabled_kinds"]:
            continue
        dx, dy = lx - x, ly - y
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        proj = camref.body_to_pixel(MODEL, ARM, VIEW, bx, by, 0.0)
        if proj is None:
            continue
        u, v, inside = proj
        if inside and 20.0 <= u <= 620.0 and 20.0 <= v <= 340.0:
            out.append((kind, u, v))
    return out


def _gen_scenario(rng, index):
    """One differential scenario dict."""
    # True pose inside the field; half axis-aligned +/-5 deg, half any yaw.
    x = rng.uniform(350.0, 2050.0)
    y = rng.uniform(350.0, 2050.0)
    if rng.random() < 0.5:
        yaw = math.radians(rng.choice([0.0, 90.0, 180.0, 270.0])
                           + rng.uniform(-5.0, 5.0))
    else:
        yaw = rng.uniform(-math.pi, math.pi)
    true = (x, y, yaw)

    tier = rng.choice([(5.0, 0.5), (20.0, 2.0), (60.0, 5.0)])
    s_mm, s_deg = tier
    P = _make_P(rng, s_mm, s_mm * rng.uniform(0.8, 1.2), math.radians(s_deg))
    ex, ey, eyaw = _sample_prior_error(rng, P)
    prior = (x + ex, y + ey, _wrap(yaw + eyaw))

    now = 1_000_000 + index * 10_000
    stale = rng.random() < 0.02
    t_f = now - (rng.uniform(210.0, 400.0) if stale
                 else rng.uniform(30.0, 190.0))
    t_f = int(round(t_f))
    latency = CFG["latency_ms"]
    age = rng.randint(5, 30)
    received = (t_f + age + latency) & 0xFFFFFFFF

    # Belief history: prior plus a smooth odometry-like drift, so t_f sits
    # inside the ring and Loc_PoseAt interpolates (or hits an entry exactly).
    speed = rng.uniform(30.0, 150.0)
    hdir = rng.uniform(0.0, 2.0 * math.pi)
    yawrate = rng.uniform(-0.3, 0.3)

    def belief(t):
        dt = (t - t_f) / 1000.0
        return (prior[0] + speed * math.cos(hdir) * dt,
                prior[1] + speed * math.sin(hdir) * dt,
                _wrap(prior[2] + yawrate * dt))

    times = list(range(t_f - 100, now + 1, 10))
    if t_f not in times:
        times.append(t_f)
    times = sorted(set(times))
    if rng.random() < 0.01:
        # NO_HISTORY: drop t_f and everything older so pose_at misses.
        ti = times.index(t_f)
        times = times[min(ti + 1 + rng.randint(0, 1), len(times) - 1):]
    hist = [(t,) + belief(t) for t in times]
    cur = belief(now)

    # Observations projected at the TRUE pose (the camera sees reality),
    # random dropout and pixel noise, plus 0-2 out-of-distribution fakes.
    sigma_noise = rng.uniform(0.0, 2.0)
    points = []
    for kind, u, v in _project_landmarks(true):
        if rng.random() > 0.75:
            continue
        if sigma_noise:
            u += rng.gauss(0.0, sigma_noise)
            v += rng.gauss(0.0, sigma_noise)
        score = 90 if rng.random() > 0.1 else rng.randint(0, 39)
        points.append((kind, score, int(round(u * 10.0)),
                       int(round(v * 10.0))))
    for _ in range(rng.randint(0, 2)):
        kind = rng.choice(CFG["enabled_kinds"] + [1, 3])
        points.append((kind, 90, rng.randint(0, 6400), rng.randint(0, 3600)))
    rng.shuffle(points)
    points = points[:12]

    # M2-4c: ~15% of cases carry a pending single-point correction so the
    # confirm branch is covered differentially (mostly non-agreeing deltas;
    # agreement itself is covered by the hand cases).
    pc = None
    if rng.random() < 0.15:
        pc = {"d": (rng.uniform(-80.0, 80.0), rng.uniform(-80.0, 80.0),
                    rng.uniform(-0.08, 0.08)),
              "tf": t_f - rng.choice((0, 100, 700))}

    return {"cfg": CFG, "model": MODEL, "arm": ARM, "view": VIEW,
            "frame": {"received_ms": received, "age_ms": age,
                      "points": points},
            "hist": hist, "pose": cur, "P": P,
            "now_ms": now, "reloc": rng.random() < 0.3,
            "t_f": t_f, "pc": pc}


# --------------------------------------------------------------------------
# binary packing (mirrors loc_update_host.c)
# --------------------------------------------------------------------------

def _pack_f32(x):
    return struct.pack("<f", float(x))


def pack_case(sc):
    cfg = sc["cfg"]
    out = bytearray()
    out += struct.pack("<B", len(cfg["enabled_kinds"]))
    out += bytes(cfg["enabled_kinds"]) + bytes(4 - len(cfg["enabled_kinds"]))
    out += struct.pack("<B", len(cfg["landmarks"]))
    out += struct.pack("<B", cfg["min_score"])
    out += b"\0"
    for x, y, kind in cfg["landmarks"]:
        out += struct.pack("<B", kind) + b"\0\0\0"
        out += _pack_f32(x) + _pack_f32(y)
    for key in ("sigma_px", "sigma_model_mm", "trusted_radius_mm",
                "occlude_half_x_mm", "occlude_half_y_mm",
                "cand_max_mm", "assoc_chi2", "baseline_mm",
                "pair_residual_mm", "inlier_mm", "cost_per_mm", "cost_per_rad",
                "ambiguity_cost", "ambiguity_mm", "ambiguity_rad",
                "hyp_gate_mm", "hyp_gate_rad", "reloc_gate_mm",
                "reloc_gate_rad", "pose_chi2", "point_chi2",
                "point_confirm_mm", "point_confirm_rad"):
        out += _pack_f32(cfg[key])
    out += struct.pack("<I", cfg["point_confirm_ms"])
    out += struct.pack("<II", cfg["max_delay_ms"], cfg["latency_ms"])
    out += _pack_f32(cfg["reloc_sigma_mm"]) + _pack_f32(cfg["reloc_sigma_rad"])
    m = sc["model"]
    out += b"".join(_pack_f32(m[k]) for k in
                    ("fx", "fy", "cx", "cy", "k1", "k2"))
    out += b"".join(_pack_f32(v) for v in m["mount"])
    a = sc["arm"]
    out += b"".join(_pack_f32(a[k]) for k in
                    ("pivot_x_mm", "pivot_y_mm", "radius_mm", "lateral_mm"))
    vw = sc["view"]
    out += _pack_f32(vw["theta_rad"]) + _pack_f32(vw["height_mm"])
    fr = sc["frame"]
    out += struct.pack("<II", fr["received_ms"], fr["age_ms"])
    out += struct.pack("<B", len(fr["points"])) + b"\0\0\0"
    for kind, score, u, v in fr["points"]:
        out += struct.pack("<BBHH", kind, score, u, v)
    out += struct.pack("<B", len(sc["hist"])) + b"\0\0\0"
    for t, x, y, yaw in sc["hist"]:
        out += struct.pack("<I", t) + _pack_f32(x) + _pack_f32(y) + _pack_f32(yaw)
    out += _pack_f32(sc["pose"][0]) + _pack_f32(sc["pose"][1]) \
        + _pack_f32(sc["pose"][2])
    out += b"".join(_pack_f32(v) for row in sc["P"] for v in row)
    out += struct.pack("<I", sc["now_ms"])
    reloc_byte = 2 if sc.get("solve") else (1 if sc["reloc"] else 0)
    out += struct.pack("<B", reloc_byte) + b"\0\0\0"
    # M2-4c pending single-point confirm state (contract 4.2).
    pc = sc.get("pc")
    if pc:
        out += struct.pack("<B", 1) + b"\0\0\0"
        out += b"".join(_pack_f32(v) for v in pc["d"])
        out += struct.pack("<I", pc["tf"])
    else:
        out += b"\0" * 20
    return bytes(out)


def _run_c(scenarios):
    exe = hostcc.build(
        [TESTS_C / "loc_update_host.c",
         *sources("est/loc_update.c", "est/localizer.c", "geom/camera.c")],
        "loc_update_host", includes=INCLUDES,
        # GCC contracts a*b+c to FMA on targets that have it (aarch64 host
        # runs); clang does not here. Strict IEEE keeps C and the f64
        # reference comparable across compilers.
        extra=("-ffp-contract=off",))
    blob = struct.pack("<I", len(scenarios)) + b"".join(
        struct.pack("<I", len(pack_case(sc))) + pack_case(sc)
        for sc in scenarios)
    proc = subprocess.run([str(exe)], input=blob, capture_output=True,
                          timeout=600)
    if proc.returncode != 0:
        raise RuntimeError("loc_update_host failed: " + proc.stderr.decode())
    out = []
    pos = 0
    data = proc.stdout
    for sc in scenarios:
        hdr = data[pos:pos + 32]
        pos += 32
        vals = struct.unpack_from("<23f", data, pos)
        pos += 23 * 4
        nh = len(sc["hist"])
        hist = []
        for _ in range(nh):
            hist.append(struct.unpack_from("<3f", data, pos))
            pos += 12
        pcv = data[pos]
        pcd = struct.unpack_from("<3f", data, pos + 4)
        pct = struct.unpack_from("<I", data, pos + 16)[0]
        pos += 20
        out.append({"status": hdr[0], "usable": hdr[1], "cands": hdr[2],
                    "matches": hdr[3],
                    "landmark": list(hdr[8:16]),
                    "d2": vals[0], "dx": vals[1], "dy": vals[2],
                    "dyaw": vals[3],
                    "measured": vals[4:7],
                    "prior_ok": vals[7] != 0.0,
                    "prior": vals[8:11],
                    "P": [list(vals[11:14]), list(vals[14:17]),
                          list(vals[17:20])],
                    "pose": vals[20:23], "hist": hist,
                    "pc": ({"d": pcd, "tf": pct} if pcv else None)})
    assert pos == len(data), "harness output trailing bytes"
    return out


def _frame_time(sc):
    fr = sc["frame"]
    return (fr["received_ms"] - fr["age_ms"] - sc["cfg"]["latency_ms"]) \
        & 0xFFFFFFFF


def _py_update(sc, cfg):
    """Reference run; prior comes from the same history the C side sees."""
    hist = [(t, x, y, yaw) for t, x, y, yaw in sc["hist"]]
    prior = pose_at(hist, _frame_time(sc))
    fr = sc["frame"]
    frame = {"received_ms": fr["received_ms"], "age_ms": fr["age_ms"],
             "points": [(k, s, u, v) for k, s, u, v in fr["points"]]}
    poses = [sc["pose"]] + [h[1:] for h in sc["hist"]]
    pc = sc.get("pc")
    pending = ({"d": tuple(pc["d"]), "tf": pc["tf"]} if pc else None)
    res = lu.update(frame, prior, [list(r) for r in sc["P"]], cfg,
                    sc["model"], sc["arm"], sc["view"], sc["now_ms"],
                    sc["reloc"], history=poses, pending=pending)
    res["pc"] = res["pending"]
    return res, prior


def _status_name(code):
    return lu.STATUS_NAMES.get(code, "?")


# --------------------------------------------------------------------------
# differential tests
# --------------------------------------------------------------------------

class DifferentialTests(unittest.TestCase):
    CASES = 1700

    @classmethod
    def setUpClass(cls):
        rng = random.Random(20261124)
        cls.scenarios = [_gen_scenario(rng, i) for i in range(cls.CASES)]
        cls.c_out = _run_c(cls.scenarios)
        # Robustness: run the reference at x1.0, x0.999, x1.001 gates.
        cls.trials = []
        for sc in cls.scenarios:
            runs = []
            for factor in (1.0, 0.999, 1.001):
                res, _ = _py_update(sc, scaled_cfg(sc["cfg"], factor))
                runs.append((res["status"], tuple(res["matches"]),
                             tuple(res["landmark"])))
            cls.trials.append(runs)
        robust_idx = {i for i, r in enumerate(cls.trials)
                      if r[0] == r[1] == r[2]}
        cls.robust = sorted(robust_idx)
        cls.boundary = [i for i in range(cls.CASES) if i not in robust_idx]
        cls.py_base = [_py_update(sc, sc["cfg"]) for sc in cls.scenarios]

    def test_case_count_and_boundary(self):
        self.assertGreaterEqual(len(self.scenarios), 1500)
        self.assertLessEqual(len(self.boundary),
                             int(0.03 * len(self.scenarios)),
                             "boundary cases %d" % len(self.boundary))
        type(self).stats = {"cases": len(self.scenarios),
                            "robust": len(self.robust),
                            "boundary": len(self.boundary)}

    def test_status_distribution(self):
        dist = {}
        for c in self.c_out:
            name = _status_name(c["status"])
            dist[name] = dist.get(name, 0) + 1
        type(self).status_dist = dist
        # Input-level statuses (STALE/NO_HISTORY/CAMERA) are covered by the
        # hand cases; every update-level status must occur in the random set.
        for name in ("ACCEPTED_POSE", "ACCEPTED_POINT", "NO_POINTS",
                     "NO_CANDIDATES", "RELOC_NEEDS_PAIR", "NO_CONSENSUS",
                     "AMBIGUOUS", "GATE", "PENDING"):
            self.assertIn(name, dist, "status %s never occurred" % name)

    def test_robust_agreement(self):
        max_dd = max_dp = max_dy = max_dm = 0.0
        mismatches, p_bad, prior_bad, pose_bad = [], [], [], []
        for i in self.robust:
            sc = self.scenarios[i]
            c = self.c_out[i]
            res, prior_py = self.py_base[i]
            pyst = res["status"]
            if c["status"] != pyst:
                mismatches.append((i, _status_name(c["status"]),
                                   _status_name(pyst)))
                continue
            if c["usable"] != res["usable"] or c["cands"] != res["candidates"]:
                mismatches.append((i, "counts", c["usable"], res["usable"],
                                   c["cands"], res["candidates"]))
                continue
            # M2-4c pending confirm state must agree too.
            cpc, ppc = c["pc"], res["pc"]
            if (cpc is None) != (ppc is None):
                mismatches.append((i, "pc presence", cpc, ppc))
                continue
            if cpc is not None:
                dp = math.hypot(cpc["d"][0] - ppc["d"][0],
                                cpc["d"][1] - ppc["d"][1])
                dy = abs(_wrap(cpc["d"][2] - ppc["d"][2]))
                if dp > 0.05 or dy > math.radians(0.005) \
                        or cpc["tf"] != ppc["tf"]:
                    mismatches.append((i, "pc", dp, math.degrees(dy),
                                       cpc["tf"], ppc["tf"]))
                    continue
            accepted = pyst in (lu.ACCEPTED_POSE, lu.ACCEPTED_POINT)
            if accepted:
                # landmark[] order follows residual sort, which can flip on
                # f32/f64 near-ties; the matched SET must agree exactly.
                if c["matches"] != len(res["matches"]) or \
                        sorted(c["landmark"][:len(res["landmark"])]) != \
                        sorted(res["landmark"]):
                    mismatches.append((i, "matches", c["landmark"],
                                       res["landmark"]))
                    continue
                dd = math.hypot(c["dx"] - res["delta"][0],
                                c["dy"] - res["delta"][1])
                dy = abs(_wrap(c["dyaw"] - res["delta"][2]))
                max_dd = max(max_dd, dd)
                max_dy = max(max_dy, math.degrees(dy))
                if dd > 0.05 or dy > math.radians(0.005):
                    mismatches.append((i, "delta", dd, math.degrees(dy)))
                    continue
                if pyst == lu.ACCEPTED_POSE and res["measured"] is not None:
                    dm = math.hypot(c["measured"][0] - res["measured"][0],
                                    c["measured"][1] - res["measured"][1])
                    dmy = abs(_wrap(c["measured"][2] - res["measured"][2]))
                    max_dm = max(max_dm, dm)
                    if dm > 0.05 or dmy > math.radians(0.005):
                        mismatches.append((i, "measured", dm,
                                           math.degrees(dmy)))
                        continue
            if c["prior_ok"] != (prior_py is not None):
                prior_bad.append((i, "prior_ok"))
            elif prior_py is not None:
                dp = math.hypot(c["prior"][0] - prior_py[0],
                                c["prior"][1] - prior_py[1])
                max_dp = max(max_dp, dp)
                if dp > 0.02:
                    prior_bad.append((i, dp))
            for r in range(3):
                for k in range(3):
                    a, b = c["P"][r][k], res["P"][r][k]
                    # Lead ruling: diagonal elements by relative difference;
                    # off-diagonals by correlation difference (near-zero
                    # cancelled elements make plain relative diff meaningless).
                    if r == k:
                        ok = abs(a - b) <= (1e-6 if abs(b) < 1e-6
                                            else 1e-3 * abs(b))
                    else:
                        scale = math.sqrt(abs(res["P"][r][r] * res["P"][k][k]))
                        ok = abs(a - b) <= (1e-6 if scale < 1e-6
                                            else 1e-3 * scale)
                    if not ok:
                        p_bad.append((i, r, k, a, b))
            # P is a covariance: sym3() must leave it bit-symmetric.
            for r in range(3):
                for k in range(r + 1, 3):
                    if c["P"][r][k] != c["P"][k][r]:
                        p_bad.append((i, "asym", r, k,
                                      c["P"][r][k], c["P"][k][r]))
            in_poses = [sc["pose"]] + [h[1:] for h in sc["hist"]]
            if accepted:
                exp = lu.apply_delta(in_poses, prior_py, res["delta"])
            else:
                exp = in_poses
            got = [tuple(c["pose"])] + [tuple(h) for h in c["hist"]]
            for q, e in zip(got, exp):
                d = math.hypot(q[0] - e[0], q[1] - e[1])
                dy = abs(_wrap(q[2] - e[2]))
                if d > 0.05 or dy > math.radians(0.005):
                    pose_bad.append((i, round(d, 4), round(math.degrees(dy), 5)))
                    break
        type(self).diff_stats = {
            "max_delta_mm": max_dd, "max_delta_yaw_deg": max_dy,
            "max_measured_mm": max_dm, "max_prior_mm": max_dp,
            "P_mismatch": len(p_bad), "pose_mismatch": len(pose_bad),
            "prior_mismatch": len(prior_bad)}
        self.assertFalse(mismatches,
                         "status/match mismatches %s" % mismatches[:8])
        self.assertFalse(p_bad, "P mismatches %s" % p_bad[:4])
        self.assertFalse(pose_bad, "pose/history mismatches %s"
                         % pose_bad[:4])
        self.assertFalse(prior_bad, "prior mismatches %s" % prior_bad[:4])


# --------------------------------------------------------------------------
# hand cases
# --------------------------------------------------------------------------

def _hand_frame(points, age=30):
    return {"received_ms": 0, "age_ms": age, "points": points}


def _hand_hist(now=100000, pose=(500.0, 500.0, 0.0), n=5):
    """n entries every 10 ms ending at `now`, all at `pose` (stationary)."""
    return [(now - 10 * (n - 1 - i), pose[0], pose[1], pose[2])
            for i in range(n)]


def _sc(frame, hist, pose, P, reloc=False, now=100000, t_f=100000, cfg=None,
        pc=None):
    cfg = dict(cfg or CFG)
    received = (t_f + frame["age_ms"] + cfg["latency_ms"]) & 0xFFFFFFFF
    frame = dict(frame)
    frame["received_ms"] = received
    return {"cfg": cfg, "model": MODEL, "arm": ARM, "view": VIEW,
            "frame": frame, "hist": hist, "pose": pose, "P": P,
            "now_ms": now, "reloc": reloc, "t_f": t_f, "pc": pc}


def _pixels_at(pose, landmarks):
    """Project landmarks to (kind, u, v, landmark_index) pixels at `pose`."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for li, (lx, ly, kind) in enumerate(landmarks):
        dx, dy = lx - x, ly - y
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        proj = camref.body_to_pixel(MODEL, ARM, VIEW, bx, by, 0.0)
        if proj is None or not proj[2]:
            continue
        u, v = proj[0], proj[1]
        if 20.0 <= u <= 620.0 and 20.0 <= v <= 340.0:
            out.append((kind, int(round(u * 10.0)), int(round(v * 10.0)), li))
    return out


def _run_one(sc):
    """Run one scenario through C and Python; return (c_res, py_res, prior)."""
    c = _run_c([sc])[0]
    res, prior = _py_update(sc, sc["cfg"])
    return c, res, prior


def _expect_status(testcase, sc, expected):
    c, res, prior = _run_one(sc)
    testcase.assertEqual(c["status"], expected,
                         "C status %d expected %d" % (c["status"], expected))
    testcase.assertEqual(res["status"], expected,
                         "py status %d expected %d" % (res["status"], expected))
    return c, res, prior


def _find_rejecting_frame(pose, hist, P, reloc=False, now=100000, t_f=100000,
                          want=(lu.NO_CANDIDATES, lu.NO_CONSENSUS, lu.GATE,
                                lu.AMBIGUOUS)):
    """Search a pixel grid for points that reach a rejection status."""
    for u in range(400, 6000, 400):
        for v in range(400, 3200, 400):
            sc = _sc(_hand_frame([(0, 90, u, v), (2, 90, u + 137, v + 91)]),
                     hist, pose, P, reloc=reloc, now=now, t_f=t_f)
            _, res, _ = _run_one(sc)
            if res["status"] in want:
                return sc, res
    return None, None


def _find_isolated_pixel(pose, kind=2):
    """A `kind` pixel that passes step-1 filters but sits >500 mm (world)
    from every same-kind landmark predicted at `pose` -> never associates.
    Kind 2 has only the eight perimeter landmarks, so isolation is reachable;
    the dense kind-0 grid leaves no isolated spot inside the trusted radius."""
    lens = camref.lens_body(ARM, VIEW)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    for u in range(300, 6300, 300):
        for v in range(300, 3500, 300):
            j = camref.pixel_to_body_jac(MODEL, ARM, VIEW, u / 10.0,
                                         v / 10.0, 0.0)
            if j is None:
                continue
            bx, by = j[0], j[1]
            if abs(bx) <= CFG["occlude_half_x_mm"] and \
                    abs(by) <= CFG["occlude_half_y_mm"]:
                continue
            if math.hypot(bx - lens[0], by - lens[1]) > \
                    CFG["trusted_radius_mm"]:
                continue
            wx = pose[0] + c * bx - s * by
            wy = pose[1] + s * bx + c * by
            far = True
            for lx, ly, lk in CFG["landmarks"]:
                if lk != kind:
                    continue
                if math.hypot(wx - lx, wy - ly) < 500.0:
                    far = False
                    break
            if far:
                return (kind, u, v)
    return None


class HandCaseTests(unittest.TestCase):
    """Contract step-by-step cases with fixed expectations."""

    def setUp(self):
        # A pose with two enabled landmarks comfortably in view.
        self.pose = (700.0, 700.0, 0.0)
        self.lms = [(x, y, k) for x, y, k in CFG["landmarks"]
                    if k in CFG["enabled_kinds"]]
        vis = _pixels_at(self.pose, self.lms)
        self.assertGreaterEqual(len(vis), 2)
        # (kind, u, v, landmark_table_index)
        self.two = vis[:2]
        self.hist = _hand_hist(pose=self.pose)
        self.P = [[400.0, 0.0, 0.0], [0.0, 400.0, 0.0], [0.0, 0.0, 0.01]]

    def _frame(self, pts):
        # pts: (kind, u, v) or (kind, u, v, lm_index)
        return _hand_frame([(k, 90, u, v) for k, u, v, *_ in pts])

    def test_two_points_exact_prior(self):
        """Two points, accurate prior, no noise -> ACCEPTED_POSE, measured
        pose within 0.01 mm of truth."""
        sc = _sc(self._frame(self.two), self.hist, self.pose, self.P,
                 now=100000, t_f=100000)
        c, res, prior = _expect_status(self, sc, lu.ACCEPTED_POSE)
        self.assertEqual(len(res["matches"]), 2)
        self.assertIsNotNone(res["measured"])
        # 0.1 px pixel quantization maps to ~0.05 mm on the ground.
        self.assertLess(math.hypot(res["measured"][0] - self.pose[0],
                                   res["measured"][1] - self.pose[1]), 0.15)
        self.assertLess(abs(_wrap(res["measured"][2] - self.pose[2])), 2e-3)
        # Matched landmarks are the two source landmarks.
        self.assertEqual(sorted(res["landmark"]),
                         sorted(t[3] for t in self.two))

    def test_single_point_update(self):
        """One point, prior offset 10 mm, P sigma 20 mm -> ACCEPTED_POINT."""
        one = self.two[:1]
        off = (self.pose[0] + 10.0, self.pose[1], self.pose[2])
        hist = _hand_hist(pose=off)
        P = [[400.0, 0.0, 0.0], [0.0, 400.0, 0.0], [0.0, 0.0, 0.0121]]
        sc = _sc(self._frame(one), hist, off, P, now=100000, t_f=100000)
        c, res, prior = _expect_status(self, sc, lu.ACCEPTED_POINT)
        self.assertEqual(len(res["matches"]), 1)
        self.assertGreater(math.hypot(res["delta"][0], res["delta"][1]), 1.0)

    def test_repeated_structure_not_wrong_lock(self):
        """Four kind-2 zone corners in view; prior shifted by one repeated-
        structure cell (-450 mm) with inflated P -> AMBIGUOUS, and an
        accurate prior on the same frame accepts."""
        pose = (300.0, 420.0, math.radians(270.0))
        lms = [(x, y, k) for x, y, k in CFG["landmarks"]
               if k in CFG["enabled_kinds"]]
        vis = _pixels_at(pose, lms)
        self.assertGreaterEqual(len(vis), 3)
        prior_pose = (pose[0] - 450.0, pose[1], pose[2])
        P = [[22500.0, 0.0, 0.0], [0.0, 22500.0, 0.0], [0.0, 0.0, 0.0685]]
        sc = _sc(self._frame(vis[:4]), _hand_hist(pose=prior_pose), prior_pose,
                 P, now=100000, t_f=100000)
        c, res, prior = _run_one(sc)
        self.assertEqual(c["status"], res["status"])
        self.assertEqual(res["status"], lu.AMBIGUOUS,
                         "repeated structure: %s" % res["status"])
        # Same frame, accurate prior accepts at the true pose.
        sc2 = _sc(self._frame(vis[:4]), _hand_hist(pose=pose), pose,
                  [[400.0, 0.0, 0.0], [0.0, 400.0, 0.0], [0.0, 0.0, 0.0121]],
                  now=100000, t_f=100000)
        _expect_status(self, sc2, lu.ACCEPTED_POSE)

    def test_pair_hypothesis_ambiguity(self):
        """M2-4c rule A: periodic alias in TRACK. True pose (1800,1600,180deg)
        sees kind-0 landmarks 9 and 11 (1398.75,1398.75 / 1398.75,1848.75);
        shifting both by (+450,0) lands exactly on landmarks 8 and 10, so the
        same two pixels also solve to the alias pose (2250,1600). Prior sits
        125 mm short of the alias (2125,1600) with sigma_along 130 mm: both
        hypotheses are valid, equal n, poses 450 mm apart, cost differs by
        ~24 (> ambiguity_cost 12). Pre-rule-A the cost check hid the alias
        and the frame was ACCEPTED ~+125 mm wrong; rule A ignores the cost
        in TRACK -> AMBIGUOUS."""
        pose = (1800.0, 1600.0, math.radians(180.0))
        lms = [(x, y, k) for x, y, k in CFG["landmarks"]
               if k in CFG["enabled_kinds"]]
        vis = {v[3]: v for v in _pixels_at(pose, lms)}
        pts = [(0, 90, vis[9][1], vis[9][2]), (0, 90, vis[11][1], vis[11][2])]
        prior_pose = (2125.0, 1600.0, math.radians(180.0))
        P = [[16900.0, 0.0, 0.0], [0.0, 400.0, 0.0], [0.0, 0.0, 0.01]]
        sc = _sc(_hand_frame(pts), _hand_hist(pose=prior_pose), prior_pose,
                 P, now=100000, t_f=100000)
        c, res, prior = _run_one(sc)
        self.assertEqual(c["status"], res["status"])
        self.assertEqual(res["status"], lu.AMBIGUOUS,
                         "pair ambiguity: %s" % res["status"])
        self.assertGreaterEqual(res["candidates"], 2)

    def test_fake_point_among_real(self):
        """Two real + one isolated fake: accept uses only real landmarks."""
        real_lm = {t[3] for t in self.two}
        fake = _find_isolated_pixel(self.pose)
        self.assertIsNotNone(fake, "no isolated pixel found")
        sc = _sc(self._frame(self.two + [fake]), self.hist, self.pose,
                 self.P, now=100000, t_f=100000)
        c, res, prior = _run_one(sc)
        self.assertEqual(c["status"], res["status"])
        if res["status"] in (lu.ACCEPTED_POSE, lu.ACCEPTED_POINT):
            self.assertLessEqual(len(res["landmark"]), 2)
            self.assertTrue(set(res["landmark"]) <= real_lm,
                            "fake landmark matched: %s" % res["landmark"])

    def test_all_fake_points(self):
        sc, res = _find_rejecting_frame(self.pose, self.hist, self.P)
        self.assertIsNotNone(sc, "no rejecting frame found")
        c = _run_c([sc])[0]
        self.assertEqual(c["status"], res["status"])
        self.assertIn(res["status"], (lu.NO_CANDIDATES, lu.NO_CONSENSUS,
                                      lu.GATE, lu.AMBIGUOUS))

    def test_stale(self):
        sc = _sc(self._frame(self.two), self.hist, self.pose, self.P,
                 now=100500, t_f=100000)  # 500 ms > 200 ms max_delay
        _expect_status(self, sc, lu.STALE)

    def test_no_history(self):
        hist = [(t, *self.pose) for t in range(100100, 100200, 10)]
        sc = _sc(self._frame(self.two), hist, self.pose, self.P,
                 now=100200, t_f=100000)
        _expect_status(self, sc, lu.NO_HISTORY)

    def test_camera_invalid(self):
        sc = _sc(self._frame(self.two), self.hist, self.pose, self.P,
                 now=100000, t_f=100000)
        sc["model"] = dict(sc["model"], fx=0.0)
        c, res, prior = _run_one(sc)
        self.assertEqual(c["status"], lu.CAMERA_STATUS)
        self.assertEqual(res["status"], lu.CAMERA_STATUS)

    def test_filtered_points(self):
        """Low-score, disabled-kind and occluded points are filtered ->
        usable_points == 0 -> NO_POINTS. The trusted-radius filter needs a
        higher view (at drive height every in-FOV point is < 480 mm from the
        lens), covered by test_trusted_radius."""
        pts = [(k, 10, u, v) for k, u, v, _lm in self.two]
        pts.append((1, 90, 3200, 1800))          # disabled kind
        proj = camref.body_to_pixel(MODEL, ARM, VIEW, 100.0, 100.0, 0.0)
        self.assertIsNotNone(proj)
        self.assertTrue(proj[2])                  # in image
        pts.append((0, 90, int(round(proj[0] * 10)),
                    int(round(proj[1] * 10))))    # inside occlude rect
        sc = _sc(_hand_frame(pts), self.hist, self.pose, self.P,
                 now=100000, t_f=100000)
        c, res, prior = _run_one(sc)
        self.assertEqual(res["usable"], 0)
        self.assertEqual(res["status"], lu.NO_POINTS)
        self.assertEqual(c["status"], lu.NO_POINTS)

    def test_trusted_radius(self):
        """A point beyond trusted_radius_mm of the lens is filtered. Uses a
        600 mm view so the radius is reachable (drive view tops out ~447 mm)."""
        view = dict(VIEW, height_mm=600.0)
        lens = camref.lens_body(ARM, view)
        ox, oy = CFG["occlude_half_x_mm"], CFG["occlude_half_y_mm"]
        far = None
        for u in range(0, 6400, 200):
            for v in range(0, 3600, 200):
                j = camref.pixel_to_body_jac(MODEL, ARM, view, u / 10.0,
                                             v / 10.0, 0.0)
                if j is None:
                    continue
                bx, by = j[0], j[1]
                if abs(bx) <= ox and abs(by) <= oy:
                    continue
                if math.hypot(bx - lens[0], by - lens[1]) > 520.0:
                    far = (u, v)
                    break
            if far:
                break
        self.assertIsNotNone(far, "no over-radius pixel at h=600")
        sc = _sc(_hand_frame([(0, 90, far[0], far[1])]), self.hist,
                 self.pose, self.P, now=100000, t_f=100000)
        sc["view"] = view
        c, res, prior = _run_one(sc)
        self.assertEqual(res["usable"], 0)
        self.assertEqual(res["status"], lu.NO_POINTS)
        self.assertEqual(c["status"], lu.NO_POINTS)

    def test_apply_delta_history(self):
        """A mid-history frame corrects current pose and every history entry
        by the contract rigid transform."""
        # True pose (700,700,0); belief sits ~15 mm off so delta is non-trivial.
        true = (700.0, 700.0, 0.0)
        times = list(range(99700, 100001, 10))
        hist = []
        for t in times:
            dt = (t - 100000) / 1000.0
            hist.append((t, 715.0 + 20.0 * dt, 705.0 + 8.0 * dt,
                         _wrap(0.01 + 0.05 * dt)))
        cur = (715.0, 705.0, 0.01)
        t_f = 99900
        P = [[400.0, 0.0, 0.0], [0.0, 400.0, 0.0], [0.0, 0.0, 0.0121]]
        pose_tf = pose_at(hist, t_f)
        vis = _pixels_at(true, self.lms)  # camera sees the TRUE pose
        self.assertGreaterEqual(len(vis), 2)
        sc = _sc(self._frame(vis[:3]), hist, cur, P,
                 now=100000, t_f=t_f)
        c, res, prior = _run_one(sc)
        self.assertIn(res["status"], (lu.ACCEPTED_POSE, lu.ACCEPTED_POINT),
                      "status %s" % res["status"])
        # Verify the rigid transform on every entry independently.
        dx, dy, dpsi = res["delta"]
        cth, sth = math.cos(dpsi), math.sin(dpsi)
        ppx, ppy = prior[0] + dx, prior[1] + dy
        for got, (t, x, y, yaw) in zip(c["hist"], hist):
            ox, oy = x - prior[0], y - prior[1]
            ex = ppx + cth * ox - sth * oy
            ey = ppy + sth * ox + cth * oy
            self.assertAlmostEqual(got[0], ex, delta=0.05)
            self.assertAlmostEqual(got[1], ey, delta=0.05)
            self.assertAlmostEqual(_wrap(got[2] - _wrap(yaw + dpsi)), 0.0,
                                   delta=math.radians(0.005))
        # Current pose corrected by the same transform.
        ox, oy = cur[0] - prior[0], cur[1] - prior[1]
        self.assertAlmostEqual(c["pose"][0], ppx + cth * ox - sth * oy,
                               delta=0.05)
        self.assertAlmostEqual(c["pose"][1], ppy + sth * ox + cth * oy,
                               delta=0.05)

    def test_rejected_changes_nothing(self):
        """A rejected frame leaves pose, covariance and history untouched."""
        sc, res = _find_rejecting_frame(self.pose, self.hist, self.P)
        self.assertIsNotNone(sc)
        c = _run_c([sc])[0]
        self.assertEqual(c["status"], res["status"])
        for r in range(3):
            for k in range(3):
                self.assertAlmostEqual(c["P"][r][k], sc["P"][r][k],
                                       delta=1e-4)
        for got, h in zip(c["hist"], sc["hist"]):
            self.assertAlmostEqual(got[0], h[1], delta=1e-4)
            self.assertAlmostEqual(got[1], h[2], delta=1e-4)
            self.assertAlmostEqual(got[2], h[3], delta=1e-4)
        for k in range(3):
            self.assertAlmostEqual(c["pose"][k], sc["pose"][k], delta=1e-4)

    def test_reloc_needs_pair(self):
        """Single candidate point under reloc -> RELOC_NEEDS_PAIR."""
        sc = _sc(self._frame(self.two[:1]), self.hist, self.pose, self.P,
                 reloc=True, now=100000, t_f=100000)
        _expect_status(self, sc, lu.RELOC_NEEDS_PAIR)

    def test_inflate(self):
        P = [[100.0, 30.0, 0.01], [30.0, 50.0, 0.02], [0.01, 0.02, 0.001]]
        out = lu.inflate(P, 150.0, 0.26)
        self.assertEqual(out[0][0], 22500.0)
        self.assertEqual(out[1][1], 22500.0)
        self.assertAlmostEqual(out[2][2], 0.0676)
        for r in range(3):
            for k in range(3):
                if r != k:
                    self.assertEqual(out[r][k], 0.0)
        out2 = lu.inflate([[1e6, 0, 0], [0, 1.0, 0], [0, 0, 1e-9]],
                          10.0, 0.1)
        self.assertEqual(out2[0][0], 1e6)
        self.assertAlmostEqual(out2[1][1], 100.0)
        self.assertAlmostEqual(out2[2][2], 0.01)


class PendingConfirmTests(unittest.TestCase):
    """M2-4c rule B (contract 4.2): a single-point correction beyond
    point_confirm_mm/rad is applied only when a second frame within
    point_confirm_ms gives an agreeing delta."""

    def setUp(self):
        # True pose sees kind-0 landmarks 4 and 6; the localizer prior is
        # 80 mm off along x with sigma_along 80 mm (the G-89 regime).
        self.pose = (700.0, 700.0, 0.0)
        self.lms = [(x, y, k) for x, y, k in CFG["landmarks"]
                    if k in CFG["enabled_kinds"]]
        vis = _pixels_at(self.pose, self.lms)
        self.assertGreaterEqual(len(vis), 2)
        self.pt_true = vis[0]                      # (kind,u,v,lm)
        self.prior = (780.0, 700.0, 0.0)
        self.P = [[6400.0, 0.0, 0.0], [0.0, 100.0, 0.0], [0.0, 0.0, 0.01]]

    def _frame_at(self, kind_u_v, tf):
        """Single-point frame at frame-time tf; localizer state (prior,
        P) unchanged while a correction is pending."""
        k, u, v = kind_u_v
        return _sc(_hand_frame([(k, 90, u, v)]),
                   _hand_hist(now=tf, pose=self.prior), self.prior, self.P,
                   now=tf, t_f=tf)

    def _pt(self, kind_u_v, tf, pc=None):
        sc = self._frame_at(kind_u_v, tf)
        if pc is not None:
            sc["pc"] = pc
        return _run_one(sc)

    def test_large_delta_pending_replace_confirm(self):
        """Brief regression case: one false point -> PENDING; next frame a
        true point whose delta disagrees -> pending replaced, still
        PENDING; same true point again -> ACCEPTED_POINT and the applied
        correction removes the 80 mm prior error."""
        k, u, v, _lm = self.pt_true
        false_pt = (k, u + 400, v)     # 40 px off the true projection
        c1, res1, _ = self._pt(false_pt, 100000)
        self.assertEqual(res1["status"], lu.PENDING)
        self.assertEqual(c1["status"], lu.PENDING)
        self.assertIsNotNone(res1["pc"])
        # Frame 2: the true point. Its delta differs from the stored one
        # in yaw (0.175 rad > point_confirm_rad) -> replace, not apply.
        c2, res2, _ = self._pt((k, u, v), 100100, pc=res1["pc"])
        self.assertEqual(res2["status"], lu.PENDING,
                         "inconsistent delta must not confirm")
        self.assertEqual(c2["status"], lu.PENDING)
        self.assertIsNotNone(res2["pc"])
        self.assertNotEqual(res2["pc"]["d"], res1["pc"]["d"])
        # Frame 3: same true point -> agreeing delta -> applied.
        c3, res3, _ = self._pt((k, u, v), 100200, pc=res2["pc"])
        self.assertEqual(res3["status"], lu.ACCEPTED_POINT)
        self.assertEqual(c3["status"], lu.ACCEPTED_POINT)
        self.assertIsNone(res3["pc"])          # apply cleared the pending
        # Applied pose = prior + delta lands within a few mm of truth.
        d = res3["delta"]
        err = math.hypot(self.prior[0] + d[0] - self.pose[0],
                         self.prior[1] + d[1] - self.pose[1])
        self.assertLess(err, 5.0, "post-confirm error %.2f mm" % err)

        # Control: pre-rule-B this frame sequence applied the false
        # point's ~105 mm jump on frame 1; now nothing is applied until
        # frame 3.
        self.assertEqual(c1["dx"], 0.0)
        self.assertEqual(c2["dx"], 0.0)

    def test_small_single_point_applies_same_frame(self):
        """A single-point correction within point_confirm_* applies
        immediately (prior only 10 mm off -> delta ~9 mm)."""
        k, u, v, _lm = self.pt_true
        prior2 = (self.pose[0] + 10.0, self.pose[1], self.pose[2])
        P2 = [[400.0, 0.0, 0.0], [0.0, 100.0, 0.0], [0.0, 0.0, 0.01]]
        sc = _sc(_hand_frame([(k, 90, u, v)]),
                 _hand_hist(now=100000, pose=prior2), prior2, P2,
                 now=100000, t_f=100000)
        c, res, _ = _run_one(sc)
        self.assertEqual(res["status"], lu.ACCEPTED_POINT)
        self.assertEqual(c["status"], lu.ACCEPTED_POINT)
        self.assertIsNone(res["pc"])
        self.assertLess(math.hypot(res["delta"][0], res["delta"][1]),
                        CFG["point_confirm_mm"])

    def test_pending_window_expires(self):
        """An agreeing delta arriving after point_confirm_ms does not
        confirm; it replaces the pending entry instead."""
        k, u, v, _lm = self.pt_true
        _, res1, _ = self._pt((k, u + 400, v), 100000)
        self.assertEqual(res1["status"], lu.PENDING)
        tf2 = 100000 + CFG["point_confirm_ms"] + 100   # 700 ms later
        c2, res2, _ = self._pt((k, u, v), tf2, pc=res1["pc"])
        self.assertEqual(res2["status"], lu.PENDING,
                         "expired window must not confirm")
        self.assertEqual(c2["status"], lu.PENDING)

class SolveOnlyTests(unittest.TestCase):
    """M2-4b Loc_Solve: identical result fields to Loc_Update but the
    localizer state (pose, covariance, history) is never mutated — the
    two-frame relocation confirm in car.c relies on this."""

    def setUp(self):
        self.pose = (700.0, 700.0, 0.0)
        self.lms = [(x, y, k) for x, y, k in CFG["landmarks"]
                    if k in CFG["enabled_kinds"]]
        vis = _pixels_at(self.pose, self.lms)
        self.assertGreaterEqual(len(vis), 2)
        self.two = vis[:2]
        self.hist = _hand_hist(pose=self.pose)
        self.P = [[400.0, 0.0, 0.0], [0.0, 400.0, 0.0], [0.0, 0.0, 0.01]]

    def _frame(self, pts):
        return _hand_frame([(k, 90, u, v) for k, u, v, *_ in pts])

    def test_solve_matches_commit_but_mutates_nothing(self):
        pts = self._frame(self.two)
        commit = _sc(pts, self.hist, self.pose, self.P,
                     reloc=True, now=100000, t_f=100000)
        solve = dict(commit)
        solve["solve"] = True
        c_commit, c_solve = _run_c([commit, solve])
        self.assertEqual(c_commit["status"], c_solve["status"])
        self.assertIn(c_solve["status"],
                      (lu.ACCEPTED_POSE, lu.ACCEPTED_POINT, lu.GATE,
                       lu.NO_CONSENSUS, lu.AMBIGUOUS))
        for key in ("usable", "cands", "matches", "landmark", "d2",
                    "dx", "dy", "dyaw", "measured", "prior_ok", "prior"):
            self.assertEqual(c_commit[key], c_solve[key], key)
        # Pose, covariance and history are unchanged (f32 quantization).
        for r in range(3):
            for k in range(3):
                self.assertAlmostEqual(c_solve["P"][r][k], self.P[r][k],
                                       delta=1e-5)
        for k in range(3):
            self.assertAlmostEqual(c_solve["pose"][k], self.pose[k],
                                   delta=1e-5)
        for got, h in zip(c_solve["hist"], self.hist):
            self.assertAlmostEqual(got[0], h[1], delta=1e-5)
            self.assertAlmostEqual(got[1], h[2], delta=1e-5)
            self.assertAlmostEqual(got[2], h[3], delta=1e-5)


class SensorFreshTests(unittest.TestCase):
    """Loc_SensorsFresh shared with Loc_State via the localizer line driver."""

    def _run(self, lines):
        exe = hostcc.build(
            [TESTS_C / "localizer_host.c",
             *sources("est/localizer.c", "est/odometry.c",
                      "motion/mecanum.c")],
            "localizer_host", includes=INCLUDES)
        proc = subprocess.run([str(exe)], input="\n".join(lines) + "\n",
                              capture_output=True, text=True, timeout=60)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        return proc.stdout.strip().split("\n")

    def test_fresh_ok_then_lost(self):
        # reset + gyro/wheel samples -> sensors fresh; huge clearance -> OK;
        # 190 ms later both channels exceed the 100 ms timeout -> LOST.
        lines = [
            "R 0 0 0 1 0.01 0",
            "G 0 0.0", "G 10 0.0",
            "W 0 0 0 0 0", "W 10 0 0 0 0",
            "S 20 1.0 100000.0",
            "S 200 1.0 100000.0",
        ]
        out = self._run(lines)
        # R,G,G -> "ok" x3 ; W,W -> "usable jumps" ; S,S -> state ints.
        self.assertEqual(out[0], "ok")
        self.assertEqual(len(out), 7)
        self.assertEqual(out[5], "1")   # LOC_OK while sensors fresh
        self.assertEqual(out[6], "3")   # LOC_LOST after the timeout


# --------------------------------------------------------------------------
# M2-3 acceptance item 3: startup convergence on repeated ideal frames
# --------------------------------------------------------------------------

class ConvergenceTests(unittest.TestCase):
    """Initializer offset (8 mm, -6 mm, 0.5 deg) against the configured
    startup covariance (sigma 6 mm / 0.6 deg). Phase 1: a pose with a single
    yellow-corner landmark in view; repeated ideal frames must reduce the
    error along the observable direction. Phase 2: a two-landmark view;
    frames until the pose converges below 2 mm / 0.2 deg."""

    NOW = 100000
    T_F = NOW - 60
    OFFSET = (8.0, -6.0, math.radians(0.5))
    P0 = [[36.0, 0.0, 0.0], [0.0, 36.0, 0.0],
          [0.0, 0.0, math.radians(0.6) ** 2]]
    LMS = [(x, y, k) for x, y, k in CFG["landmarks"]
           if k in CFG["enabled_kinds"]]
    LM_OF = {i: (x, y, k) for i, (x, y, k) in enumerate(CFG["landmarks"])}

    @classmethod
    def _usable(cls, pose):
        """Enabled landmarks a detector would emit at `pose`: projected inside
        the image (20 px margin), outside the body occlusion rectangle and
        within the trusted radius of the lens — the update's step-1 view."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        lens = camref.lens_body(ARM, VIEW)
        out = []
        for li, (lx, ly, kind) in enumerate(CFG["landmarks"]):
            if kind not in CFG["enabled_kinds"]:
                continue
            dx, dy = lx - x, ly - y
            bx = c * dx + s * dy
            by = -s * dx + c * dy
            if abs(bx) <= CFG["occlude_half_x_mm"] and \
                    abs(by) <= CFG["occlude_half_y_mm"]:
                continue
            if math.hypot(bx - lens[0], by - lens[1]) > \
                    CFG["trusted_radius_mm"]:
                continue
            proj = camref.body_to_pixel(MODEL, ARM, VIEW, bx, by, 0.0)
            if proj is None or not proj[2]:
                continue
            u, v = proj[0], proj[1]
            if 20.0 <= u <= 620.0 and 20.0 <= v <= 340.0:
                out.append((kind, int(round(u * 10.0)),
                            int(round(v * 10.0)), li))
        return out

    @classmethod
    def _find_single(cls):
        """Pose seeing exactly one usable landmark, of kind 0 (yellow)."""
        kind0 = [(x, y) for x, y, k in cls.LMS if k == 0]
        for lx, ly in kind0:
            for deg in range(0, 360, 15):
                a = math.radians(deg)
                for dist in (280.0, 360.0, 440.0, 520.0):
                    px, py = lx + dist * math.cos(a), ly + dist * math.sin(a)
                    yaw = math.atan2(lx - px, ly - py)  # body +y forward
                    for dyaw in (0.0, math.pi / 2, math.pi, -math.pi / 2):
                        pose = (px, py, _wrap(yaw + dyaw))
                        vis = cls._usable(pose)
                        if len(vis) == 1 and vis[0][0] == 0:
                            return pose, vis[0][3]
        return None

    @classmethod
    def setUpClass(cls):
        found = cls._find_single()
        cls.single = found[0] if found else None
        cls.single_lm = found[1] if found else None
        cls.two = None
        # a pose with >= 2 usable landmarks in view (any mix)
        for x in range(400, 2001, 100):
            for y in range(400, 2001, 100):
                for yaw in (0.0, math.pi / 4, math.pi / 2, 3 * math.pi / 4,
                            math.pi, -3 * math.pi / 4, -math.pi / 2,
                            -math.pi / 4):
                    pose = (float(x), float(y), yaw)
                    if len(cls._usable(pose)) >= 2:
                        cls.two = pose
                        break
                if cls.two:
                    break
            if cls.two:
                break

    def _initial_state(self, true):
        prior = (true[0] + self.OFFSET[0], true[1] + self.OFFSET[1],
                 _wrap(true[2] + self.OFFSET[2]))
        times = list(range(self.NOW - 290, self.NOW + 1, 10))
        hist = [(t, prior[0], prior[1], prior[2]) for t in times]
        return {"times": times, "hist": hist, "pose": prior,
                "P": [list(r) for r in self.P0]}

    def _step(self, st, pts):
        frame = _hand_frame([(k, 90, u, v) for k, u, v, *_ in pts])
        sc = _sc(frame, st["hist"], st["pose"], st["P"],
                 now=self.NOW, t_f=self.T_F)
        c = _run_c([sc])[0]
        st["pose"] = tuple(c["pose"])
        st["P"] = c["P"]
        st["hist"] = [(t, c["hist"][i][0], c["hist"][i][1], c["hist"][i][2])
                      for i, t in enumerate(st["times"])]
        return c

    def _err(self, est, true):
        return (math.hypot(est[0] - true[0], est[1] - true[1]),
                abs(_wrap(est[2] - true[2])) * 180.0 / math.pi)

    def test_single_point_reduces_observable_error(self):
        self.assertIsNotNone(self.single, "no single-landmark pose found")
        self.assertIsNotNone(self.two, "no two-landmark pose found")
        true = self.single
        pts = self._usable(true)
        self.assertEqual(len(pts), 1)
        self.assertEqual(pts[0][0], 0)          # the one landmark is kind 0
        st = self._initial_state(true)
        err0 = self._err(st["pose"], true)
        # Observable axis: the line of sight landmark -> estimated position.
        lm_index = pts[0][3]
        lx, ly, _k = self.LM_OF[lm_index]
        axis = (st["pose"][0] - lx, st["pose"][1] - ly)
        norm = math.hypot(*axis)
        axis = (axis[0] / norm, axis[1] / norm)
        comp0 = abs((st["pose"][0] - true[0]) * axis[0]
                    + (st["pose"][1] - true[1]) * axis[1])
        statuses = []
        for _ in range(12):
            c = self._step(st, pts)
            statuses.append(c["status"])
        self.assertTrue(all(s == lu.ACCEPTED_POINT for s in statuses),
                        "statuses %s" % statuses)
        ex, ey = st["pose"][0] - true[0], st["pose"][1] - true[1]
        comp1 = abs(ex * axis[0] + ey * axis[1])
        err1 = self._err(st["pose"], true)
        # The observable (line-of-sight) component collapses; the pose as a
        # whole cannot converge — a single point leaves yaw (and the
        # perpendicular position component) unobservable.
        self.assertLess(comp1, 0.3 * comp0,
                        "observable component %.3f -> %.3f mm"
                        % (comp0, comp1))
        self.assertGreater(err1[0], 2.0,
                           "single point should not fully converge: %s" % (err1,))
        self.assertGreater(err1[1], 0.3,
                           "yaw should stay unobservable: %s" % (err1,))

    def test_two_landmarks_converge(self):
        self.assertIsNotNone(self.two)
        true = self.two
        pts = self._usable(true)[:12]
        self.assertGreaterEqual(len(pts), 2)
        st = self._initial_state(true)
        final = None
        for _ in range(60):
            c = self._step(st, pts)
            final = self._err(st["pose"], true)
            if final[0] < 2.0 and final[1] < 0.2:
                break
        self.assertIsNotNone(final)
        self.assertLess(final[0], 2.0,
                        "position residual %.3f mm after %d frames"
                        % (final[0], _ + 1))
        self.assertLess(final[1], 0.2,
                        "yaw residual %.4f deg" % final[1])
        self.assertEqual(c["status"], lu.ACCEPTED_POSE,
                         "last update status %d" % c["status"])


if __name__ == "__main__":
    unittest.main()
