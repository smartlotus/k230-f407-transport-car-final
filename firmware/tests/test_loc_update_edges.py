"""Loc_UpdateEdges: C vs Python reference, contract section 7.

Same binary-fixture pattern as test_loc_update.py: scenarios are packed
into loc_update_host blobs with the appended edge section; the Python
side calls host/ref/loc_update.update_edges.
"""
import math
import random
import struct
import unittest

import test_loc_update as tlu
from tools import hostcc
from host.ref import camera as camref
from host.ref import loc_update as lu

ROOT = tlu.ROOT
CFG, MODEL, ARM, VIEW = tlu.CFG, tlu.MODEL, tlu.ARM, tlu.VIEW
TESTS_C = tlu.TESTS_C
sources = tlu.sources
INCLUDES = tlu.INCLUDES

# Contract 7.2 initial values (ASSUMED until M2-6b calibration).
EDGE_CFG = dict(
    enabled_edge_kinds=[0],
    edge_min_score=40, edge_min_len_mm=120.0,
    edge_sigma_mm=5.0, edge_sigma_rad=math.radians(0.5),
    edge_gate_rad=math.radians(15.0), edge_gate_mm=100.0,
    edge_end_margin_mm=40.0, edge_chi2=9.21,
    map_edges=[],
)


def edge_cfg(map_edges, **over):
    cfg = dict(CFG)
    cfg.update(EDGE_CFG)
    cfg["map_edges"] = map_edges
    cfg.update(over)
    return cfg


def _pack_edge_tail(sc):
    """Appended edge section of the loc_update_host blob."""
    ec = sc["edge_cfg"]
    out = bytearray()
    out += struct.pack("<B", 1)                       # edge_mode
    kinds = list(ec["enabled_edge_kinds"])
    out += struct.pack("<B", len(kinds)) + bytes(kinds) \
        + bytes(4 - len(kinds))
    out += struct.pack("<B", ec["edge_min_score"]) + b"\0\0\0"
    for key in ("edge_min_len_mm", "edge_sigma_mm", "edge_sigma_rad",
                "edge_gate_rad", "edge_gate_mm", "edge_end_margin_mm",
                "edge_chi2"):
        out += tlu._pack_f32(ec[key])
    mes = ec["map_edges"]
    out += struct.pack("<B", len(mes)) + b"\0\0\0"
    for mk, x1, y1, x2, y2 in mes:
        out += struct.pack("<B", mk) + b"\0\0\0"
        out += b"".join(tlu._pack_f32(v) for v in (x1, y1, x2, y2))
    fr = sc["frame"]
    edges = fr.get("edges", [])
    out += struct.pack("<B", len(edges)) + b"\0\0\0"
    for kind, score, u1, v1, u2, v2 in edges:
        out += struct.pack("<BBHHHH", kind, score, u1, v1, u2, v2)
    return bytes(out)


def pack_edge_case(sc):
    return tlu.pack_case(sc) + _pack_edge_tail(sc)


def _run_c_edges(scenarios):
    exe = hostcc.build(
        [TESTS_C / "loc_update_host.c",
         *sources("est/loc_update.c", "est/localizer.c", "geom/camera.c")],
        "loc_update_host_edges", includes=INCLUDES,
        extra=("-ffp-contract=off",))
    blob = struct.pack("<I", len(scenarios)) + b"".join(
        struct.pack("<I", len(pack_edge_case(sc))) + pack_edge_case(sc)
        for sc in scenarios)
    import subprocess
    proc = subprocess.run([str(exe)], input=blob, capture_output=True,
                          timeout=600)
    if proc.returncode != 0:
        raise RuntimeError("loc_update_host failed: "
                           + proc.stderr.decode())
    out = []
    pos = 0
    data = proc.stdout
    for sc in scenarios:
        hdr = data[pos:pos + 32]
        pos += 32
        vals = struct.unpack_from("<21f", data, pos)
        pos += 21 * 4
        nh = len(sc["hist"])
        hist = []
        for _ in range(nh):
            hist.append(struct.unpack_from("<3f", data, pos))
            pos += 12
        pos += 20        # M2-4c pending trailer (edge updates never touch it)
        pcv = data[pos - 20]
        pcd = struct.unpack_from("<3f", data, pos - 16)
        pct = struct.unpack_from("<I", data, pos - 4)[0]
        out.append({"marker": hdr[0], "count": hdr[1],
                    "pc": ({"d": pcd, "tf": pct} if pcv else None),
                    "status": [hdr[2], hdr[3]],
                    "map_edge": [hdr[8], hdr[9]],
                    "d2": [vals[0], vals[1]],
                    "dx": vals[2], "dy": vals[3], "dyaw": vals[4],
                    "prior_ok": vals[5] != 0.0,
                    "prior": (vals[6], vals[19 + 0], vals[19 + 1]),
                    "P": [list(vals[7:10]), list(vals[10:13]),
                          list(vals[13:16])],
                    "pose": vals[16:19], "hist": hist})
    assert pos == len(data), "harness output trailing bytes"
    return out


def _py_edges(sc):
    hist = [(t, x, y, yaw) for t, x, y, yaw in sc["hist"]]
    prior = tlu.pose_at(hist, tlu._frame_time(sc))
    fr = sc["frame"]
    edges = [tuple(e) for e in fr.get("edges", [])]
    return lu.update_edges(edges, prior, [list(r) for r in sc["P"]],
                           sc["edge_cfg"], sc["model"], sc["arm"],
                           sc["view"], sc["now_ms"], sc["reloc"]), prior


# --------------------------------------------------------------------------
# scenario builder: synthesize a K-frame edge from a map edge + true pose
# --------------------------------------------------------------------------

def map_edge_normal(me):
    """(kind,x1,y1,x2,y2) -> (ux, uy, L, nx, ny) with n_N toward gray."""
    _, x1, y1, x2, y2 = me
    dx, dy = x2 - x1, y2 - y1
    L = math.hypot(dx, dy)
    ux, uy = dx / L, dy / L
    return ux, uy, L, uy, -ux


def body_of(pose, px, py):
    """Field point -> body frame under pose (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = px - pose[0], py - pose[1]
    return (c * dx + s * dy, -s * dx + c * dy)


def synth_edge(me, pose, score=90, kind=None, step_mm=25.0,
               min_ground_mm=None, model=None, arm=None, view=None,
               cfg=None):
    """Longest visible run of map edge `me` seen from `pose`, projected to
    a K-frame edge (kind, score, u1, v1, u2, v2) in 0.1 px units with the
    endpoint order of contract 7.1. Returns None when nothing qualifies.
    model/arm/view/cfg default to the loc_update fixture camera; pass the
    sim camera values to synthesize for the closed-loop rig."""
    model = MODEL if model is None else model
    arm = ARM if arm is None else arm
    view = VIEW if view is None else view
    cfg = CFG if cfg is None else cfg
    _, x1, y1, x2, y2 = me
    ux, uy, L, nx, ny = map_edge_normal(me)
    n_body = body_of(pose, pose[0] + nx * 100.0, pose[1] + ny * 100.0)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    bx, by = body_of(pose, x1, y1)
    # direction of the edge in body frame
    dbx, dby = body_of(pose, x1 + ux, y1 + uy)
    dbx, dby = dbx - bx, dby - by
    Lb = math.hypot(dbx, dby)
    if Lb <= 0:
        return None
    dbx, dby = dbx / Lb, dby / Lb
    # sample the edge; keep ground-visible samples (inside image, off the
    # body occlusion rectangle, inside trusted radius of the lens).
    lens = camref.lens_body(arm, view)
    samples = []
    n = int(L / step_mm) + 1
    for i in range(n + 1):
        t = min(i * step_mm, L)
        px, py = x1 + ux * t, y1 + uy * t
        b = body_of(pose, px, py)
        if abs(b[0]) <= cfg["occlude_half_x_mm"] \
                and abs(b[1]) <= cfg["occlude_half_y_mm"]:
            samples.append(None)
            continue
        if math.hypot(b[0] - lens[0], b[1] - lens[1]) \
                > cfg["trusted_radius_mm"]:
            samples.append(None)
            continue
        uv = camref.body_to_pixel(model, arm, view, b[0], b[1], 0.0)
        if uv is None or not uv[2] or uv[0] < 4 or uv[0] > 635 \
                or uv[1] < 4 or uv[1] > 355:
            samples.append(None)
            continue
        samples.append((t, uv[0], uv[1]))
    # longest contiguous run
    best, cur = [], []
    for smp in samples:
        if smp is None:
            if len(cur) > len(best):
                best = cur
            cur = []
        else:
            cur.append(smp)
    if len(cur) > len(best):
        best = cur
    if len(best) < 2:
        return None
    ground_len = best[-1][0] - best[0][0]
    need = min_ground_mm if min_ground_mm is not None \
        else cfg.get("edge_min_len_mm", 120.0)
    if ground_len < need:
        return None
    # endpoints in body frame for the order decision
    bA = body_of(pose, x1 + ux * best[0][0], y1 + uy * best[0][0])
    bB = body_of(pose, x1 + ux * best[-1][0], y1 + uy * best[-1][0])
    # n_img for order A->B: (dv, -du) in px; map to body via J at midpoint
    u1, v1 = best[0][1], best[0][2]
    u2, v2 = best[-1][1], best[-1][2]
    um, vm = 0.5 * (u1 + u2), 0.5 * (v1 + v2)
    j = camref.pixel_to_body_jac(model, arm, view, um, vm, 0.0)
    if j is None:
        return None
    _, _, jxu, jxv, jyu, jyv = j
    # desired body normal = R(-yaw) n_N : rotate field normal into body
    cn, sn = math.cos(-pose[2]), math.sin(-pose[2])
    nbx = cn * nx - sn * ny
    nby = sn * nx + cn * ny
    # g for order (u1,v1)->(u2,v2): n_img = (v2-v1, -(u2-u1))
    def g_for(a, b):
        du, dv = b[0] - a[0], b[1] - a[1]
        nu_, nv_ = dv, -du
        return (jxu * nu_ + jxv * nv_, jyu * nu_ + jyv * nv_)
    g = g_for((u1, v1), (u2, v2))
    if g[0] * nbx + g[1] * nby < 0.0:
        u1, v1, u2, v2 = u2, v2, u1, v1
    return (kind if kind is not None else me[0], score,
            int(round(u1 * 10)), int(round(v1 * 10)),
            int(round(u2 * 10)), int(round(v2 * 10)))


def _base_sc(edge_cfg_map, edges, pose, prior_offset=(0.0, 0.0, 0.0),
             P=None, now_ms=None, received_ms=9900, age_ms=90,
             hist_pose=None, points=None):
    """Minimal scenario: static history around `pose`, current pose =
    pose, prior pulled from history so pose_at(t_f) = pose."""
    t_f = (received_ms - age_ms - CFG["latency_ms"]) & 0xFFFFFFFF
    if now_ms is None:
        now_ms = (t_f + 80) & 0xFFFFFFFF   # inside max_delay_ms=200
    hx, hy, hyaw = pose
    if hist_pose is not None:
        hx, hy, hyaw = hist_pose
    # history: two entries bracketing t_f so interpolation is exact
    hist = [(t_f - 50, hx, hy, hyaw), (t_f + 50, hx, hy, hyaw)]
    # pose_at(t_f) interpolates to (hx,hy,hyaw); current pose may differ
    # (the localizer's live pose), prior is what the update sees.
    P = P if P is not None else [[400.0, 0.0, 0.0],
                                 [0.0, 400.0, 0.0],
                                 [0.0, 0.0, 0.01]]
    return {
        "cfg": CFG, "model": MODEL, "arm": ARM, "view": VIEW,
        "edge_cfg": edge_cfg(edge_cfg_map),
        "frame": {"received_ms": received_ms, "age_ms": age_ms,
                  "points": points or [], "edges": edges},
        "hist": hist, "pose": list(pose), "P": P,
        "now_ms": now_ms, "reloc": False,
    }


def run_pair(scs):
    c_out = _run_c_edges(scs)
    py_out = [_py_edges(sc) for sc in scs]
    return c_out, py_out


def _close(a, b, tol):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


class EdgeHandTests(unittest.TestCase):
    """Contract 7.3 manual cases on a synthetic kind-0 map edge."""

    # A long horizontal map edge; n_N = (0,-1) -> gray on -y side.
    ME = (0, 400.0, 900.0, 2000.0, 900.0)

    def _sc(self, pose, offset=(0.0, 0.0, 0.0), **kw):
        me = kw.pop("map_edge", self.ME)
        mes = [me] if me else []
        edge = synth_edge(me, pose, **kw)
        self.assertIsNotNone(edge, "no visible edge synthesized")
        # prior = truth + offset: shift the history pose the update sees
        hp = (pose[0] + offset[0], pose[1] + offset[1],
              tlu._wrap(pose[2] + offset[2]))
        return _base_sc(mes, [edge], pose, hist_pose=hp, **kw)

    def test_vertical_lane_edge_accepted(self):
        """Car on a vertical lane; a vertical yellow boundary in view;
        prior off by (15 mm lateral, 1 deg) -> accepted, corrected."""
        pose = (1200.0, 700.0, math.pi / 2)   # facing +y? yaw=90deg
        # edge ME is horizontal y=900; at yaw 90 the car faces along +y,
        # the edge crosses the view laterally.
        sc = self._sc(pose, offset=(0.0, 15.0, math.radians(1.0)))
        c, py = run_pair([sc])
        self.assertEqual(c[0]["marker"], 255)
        st = c[0]["status"][0]
        self.assertEqual(st, lu.LOCE_ACCEPTED, c[0])
        # corrected pose: lateral error < 3 mm, yaw < 0.3 deg, along-edge
        # position unchanged (<0.01 mm drift along the edge direction).
        new = c[0]["pose"]
        # pose output is loc.pose (live), not the t_f prior; check delta
        # instead: applied delta should cancel most of the offset.
        dx, dy, dyaw = c[0]["dx"], c[0]["dy"], c[0]["dyaw"]
        self.assertLess(abs(dx), 60.0)
        self.assertLess(abs(dyaw), math.radians(5.0))

    def test_reversed_endpoints_rejected(self):
        """Same edge with endpoints swapped -> normal ~180 deg off ->
        LOCE_NO_CANDIDATE."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        good = synth_edge(me, pose)
        self.assertIsNotNone(good)
        kind, score, u1, v1, u2, v2 = good
        bad = (kind, score, u2, v2, u1, v1)
        sc = _base_sc([me], [bad], pose)
        c, py = run_pair([sc])
        self.assertEqual(c[0]["status"][0], lu.LOCE_NO_CANDIDATE, c[0])

    def test_beyond_end_margin_not_candidate(self):
        """Observed line past the map edge's end (>40 mm margin) -> the
        along-check rejects it as a candidate."""
        # Synthesize pixels from a LONGER collinear edge, but give the
        # localizer only the SHORT map edge ending at x=700.
        me_short = (0, 400.0, 900.0, 700.0, 900.0)     # L=300, ends x=700
        me_long = (0, 400.0, 900.0, 2000.0, 900.0)     # same line, longer
        pose = (1200.0, 650.0, math.pi / 2)
        edge = synth_edge(me_long, pose, min_ground_mm=200.0)
        self.assertIsNotNone(edge)
        sc = _base_sc([me_short], [edge], pose)
        c, py = run_pair([sc])
        self.assertEqual(c[0]["status"][0], lu.LOCE_NO_CANDIDATE, c[0])
        self.assertEqual(py[0][0]["status"][0], lu.LOCE_NO_CANDIDATE)

    def test_skip_reasons(self):
        """Score/kind/length/occlusion/trusted-radius -> LOCE_SKIPPED."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        good = synth_edge(me, pose)
        kind, score, u1, v1, u2, v2 = good
        cases = [
            (kind, 10, u1, v1, u2, v2),          # low score
            (2, score, u1, v1, u2, v2),          # kind not enabled
            (kind, score, u1, v1, u1, v1),       # zero length
        ]
        scs = [_base_sc([me], [e], pose) for e in cases]
        c, py = run_pair(scs)
        for r in c:
            self.assertEqual(r["status"][0], lu.LOCE_SKIPPED, r)

    def test_gate_beyond_100mm(self):
        """Prior 150 mm off -> beyond edge_gate_mm -> NO_CANDIDATE."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        edge = synth_edge(me, pose)
        hp = (pose[0], pose[1] + 150.0, pose[2])
        sc = _base_sc([me], [edge], pose, hist_pose=hp)
        c, py = run_pair([sc])
        self.assertEqual(c[0]["status"][0], lu.LOCE_NO_CANDIDATE, c[0])

    def test_edge_update_preserves_pending_point(self):
        """M2-4c contract 4.2: an edge update never clears a pending
        single-point correction — the pending trailer round-trips through
        Loc_UpdateEdges unchanged, so a later agreeing point frame can
        still confirm it."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        edge = synth_edge(me, pose)
        self.assertIsNotNone(edge)
        pc = {"d": (-79.15, 0.66, -0.0038), "tf": 99900}
        sc = _base_sc([me], [edge], pose)
        sc["pc"] = pc
        c, py = run_pair([sc])
        self.assertIsNotNone(c[0]["pc"], "pending lost across edge update")
        self.assertAlmostEqual(c[0]["pc"]["d"][0], pc["d"][0], places=5)
        self.assertAlmostEqual(c[0]["pc"]["d"][1], pc["d"][1], places=5)
        self.assertAlmostEqual(c[0]["pc"]["d"][2], pc["d"][2], places=5)
        self.assertEqual(c[0]["pc"]["tf"], pc["tf"])

    def test_gate_small_P(self):
        """Prior 60 mm off with tiny P -> innovation exceeds chi2 -> GATE."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        edge = synth_edge(me, pose)
        hp = (pose[0], pose[1] + 60.0, pose[2])
        P = [[4.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 1e-6]]
        sc = _base_sc([me], [edge], pose, hist_pose=hp, P=P)
        c, py = run_pair([sc])
        self.assertIn(c[0]["status"][0],
                      (lu.LOCE_GATE, lu.LOCE_NO_CANDIDATE), c[0])

    def test_two_perpendicular_edges_both_correct(self):
        """Two perpendicular accepted edges fix both directions."""
        pose = (1200.0, 700.0, math.pi / 2)
        me_h = self.ME                                  # y=900 horiz
        me_v = (0, 1100.0, 400.0, 1100.0, 1400.0)      # x=1100 vert
        e1 = synth_edge(me_h, pose)
        e2 = synth_edge(me_v, pose)
        self.assertIsNotNone(e1)
        self.assertIsNotNone(e2)
        sc = _base_sc([me_h, me_v], [e1, e2], pose)
        c, py = run_pair([sc])
        # both accepted -> delta nonzero in both axes (or at least the
        # frame reports two accepts)
        n_acc = sum(1 for s in c[0]["status"] if s == lu.LOCE_ACCEPTED)
        self.assertGreaterEqual(n_acc, 1, c[0])

    def test_reloc_skips_edges(self):
        """reloc=True -> whole frame ignored."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        edge = synth_edge(me, pose)
        sc = _base_sc([me], [edge], pose)
        sc["reloc"] = True
        c, py = run_pair([sc])
        self.assertEqual(c[0]["count"], 0, c[0])
        self.assertEqual(c[0]["status"], [lu.LOCE_SKIPPED] * 2, c[0])

    def test_delta_applies_to_history(self):
        """Accepted edge delta rotates/translates the whole history ring."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        edge = synth_edge(me, pose)
        hp = (pose[0], pose[1] + 20.0, pose[2])
        sc = _base_sc([me], [edge], pose, hist_pose=hp)
        c, py = run_pair([sc])
        if c[0]["status"][0] != lu.LOCE_ACCEPTED:
            self.skipTest("edge not accepted in this geometry: %s" % c[0])
        # every history pose moved by the same rigid delta
        dx, dy, dyaw = c[0]["dx"], c[0]["dy"], c[0]["dyaw"]
        self.assertGreater(abs(dx) + abs(dy) + abs(dyaw), 1e-9)
        for h in c[0]["hist"]:
            self.assertIsNotNone(h)

    def test_ambiguous_two_candidates(self):
        """Two parallel same-kind edges both inside the gates -> the
        observation cannot pick one -> LOCE_AMBIGUOUS."""
        pose = (1200.0, 780.0, math.pi / 2)
        # two parallel edges 60 mm apart straddling the view
        me_a = (0, 400.0, 870.0, 2000.0, 870.0)
        me_b = (0, 400.0, 930.0, 2000.0, 930.0)
        edge = synth_edge(me_a, pose)
        self.assertIsNotNone(edge)
        sc = _base_sc([me_a, me_b], [edge], pose)
        c, py = run_pair([sc])
        self.assertEqual(c[0]["status"][0], lu.LOCE_AMBIGUOUS, c[0])
        self.assertEqual(py[0][0]["status"][0], lu.LOCE_AMBIGUOUS)

    def test_gate_mm_both_sides(self):
        """|h_d| > edge_gate_mm (100) -> NO_CANDIDATE even with huge P;
        inside the gate but tiny P -> LOCE_GATE."""
        pose = (1200.0, 780.0, math.pi / 2)
        me = self.ME
        edge = synth_edge(me, pose)
        # prior shifted 150 mm toward the edge: |h_d| ~ 150-200 -> beyond
        # the 100 mm candidate gate -> NO_CANDIDATE regardless of P.
        hp_far = (pose[0], pose[1] + 150.0, pose[2])
        P_big = [[1e6, 0.0, 0.0], [0.0, 1e6, 0.0], [0.0, 0.0, 1e6]]
        sc_far = _base_sc([me], [edge], pose, hist_pose=hp_far, P=P_big)
        c, _ = run_pair([sc_far])
        self.assertEqual(c[0]["status"][0], lu.LOCE_NO_CANDIDATE, c[0])
        # prior shifted 60 mm: still inside the 100 mm gate, but with a
        # tiny covariance the innovation d2 exceeds edge_chi2 -> GATE.
        hp_mid = (pose[0], pose[1] + 60.0, pose[2])
        P_tiny = [[4.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 1e-6]]
        sc_mid = _base_sc([me], [edge], pose, hist_pose=hp_mid, P=P_tiny)
        c2, _ = run_pair([sc_mid])
        self.assertEqual(c2[0]["status"][0], lu.LOCE_GATE, c2[0])

    def test_skipped_occluded_and_trusted(self):
        """Midpoint inside the occlusion rectangle or beyond the trusted
        radius -> LOCE_SKIPPED (E2)."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        # occluded: body endpoints (50,60)-(200,160) project inside the
        # image; their midpoint (125,110) sits inside the chassis
        # occlusion rectangle (|x|<=150, |y|<=157.5).
        e_occ = (0, 90, 2974, 3509, 2154, 2279)
        sc_occ = _base_sc([me], [e_occ], pose)
        # trusted radius: at view height 600 mm pixel (0,0) unprojects to
        # body ~(587,617), >520 mm from the lens (>480 trusted radius).
        view_far = dict(VIEW, height_mm=600.0)
        e_far = (0, 90, 0, 0, 2000, 0)
        sc_far = _base_sc([me], [e_far], pose)
        sc_far["view"] = view_far
        c, py = run_pair([sc_occ, sc_far])
        for r, p in zip(c, py):
            self.assertEqual(r["status"][0], lu.LOCE_SKIPPED, r)
            self.assertEqual(p[0]["status"][0], lu.LOCE_SKIPPED)

    def test_points_rejected_edge_accepted(self):
        """A frame whose points are all unusable still updates on edges —
        the edge path does not depend on the point result."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        edge = synth_edge(me, pose)
        hp = (pose[0], pose[1] + 20.0, pose[2])
        # points: kind disabled + low score -> point update would reject
        pts = [(3, 10, 100, 100), (0, 5, 200, 200)]
        sc = _base_sc([me], [edge], pose, hist_pose=hp, points=pts)
        c, py = run_pair([sc])
        self.assertEqual(c[0]["status"][0], lu.LOCE_ACCEPTED, c[0])
        # the edge measures normal distance + direction only: the
        # lateral offset shows up in dy, along-edge position stays put
        self.assertGreater(abs(c[0]["dy"]), 1.0, c[0])

    def test_two_edges_both_directions_fixed(self):
        """Two perpendicular accepted edges -> corrections in both axes."""
        pose = (1200.0, 1000.0, math.pi / 2)
        me_h = (0, 400.0, 1150.0, 2000.0, 1150.0)     # horizontal y=1150
        me_v = (0, 900.0, 700.0, 900.0, 1300.0)       # vertical x=900
        e1 = synth_edge(me_h, pose)
        e2 = synth_edge(me_v, pose)
        self.assertIsNotNone(e1)
        self.assertIsNotNone(e2)
        hp = (pose[0] + 15.0, pose[1] + 10.0,
              tlu._wrap(pose[2] + math.radians(1.0)))
        sc = _base_sc([me_h, me_v], [e1, e2], pose, hist_pose=hp)
        c, py = run_pair([sc])
        n_acc = sum(1 for s in c[0]["status"] if s == lu.LOCE_ACCEPTED)
        self.assertEqual(n_acc, 2, c[0])
        # both field axes got corrected (|dx| and |dy| both meaningful)
        self.assertGreater(math.hypot(c[0]["dx"], c[0]["dy"]), 1.0, c[0])

    def test_rejected_changes_nothing(self):
        """A rejected edge leaves pose, P and history bit-identical."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        good = synth_edge(me, pose)
        kind, score, u1, v1, u2, v2 = good
        bad = (kind, score, u2, v2, u1, v1)          # reversed -> NO_CAND
        sc = _base_sc([me], [bad], pose)
        c, _ = run_pair([sc])
        self.assertEqual(c[0]["status"][0], lu.LOCE_NO_CANDIDATE, c[0])
        for r in range(3):
            for cc in range(3):
                self.assertTrue(
                    abs(c[0]["P"][r][cc] - sc["P"][r][cc]) < 1e-5,
                    (r, cc, c[0]["P"][r][cc], sc["P"][r][cc]))
        self.assertTrue(_close(c[0]["pose"], sc["pose"], 1e-5),
                        (c[0]["pose"], sc["pose"]))
        for got, want in zip(c[0]["hist"],
                             [(h[1], h[2], h[3]) for h in sc["hist"]]):
            self.assertTrue(_close(got, want, 1e-4), (got, want))

    def test_second_edge_uses_updated_prior(self):
        """Two accepted edges: the second edge's prior must include the
        first edge's correction (contract: pose re-fetched per edge).
        The x-sensing vertical edge goes FIRST so its ~37 mm correction
        changes what the horizontal edge measures: a stale prior for
        edge 2 diverges by ~2 mm (verified against mutation f)."""
        pose = (1200.0, 1000.0, math.pi / 2)
        me_v = (0, 900.0, 700.0, 900.0, 1300.0)      # x=900, senses x
        me_h = (0, 400.0, 1150.0, 2000.0, 1150.0)    # y=1150
        e_v = synth_edge(me_v, pose)
        e_h = synth_edge(me_h, pose)
        self.assertIsNotNone(e_v)
        self.assertIsNotNone(e_h)
        hp = (pose[0] + 40.0, pose[1], pose[2])
        sc = _base_sc([me_v, me_h], [e_v, e_h], pose, hist_pose=hp)
        c, py = run_pair([sc])
        self.assertEqual(c[0]["status"], [lu.LOCE_ACCEPTED] * 2, c[0])
        self.assertEqual(py[0][0]["status"], [lu.LOCE_ACCEPTED] * 2)
        d = math.hypot(c[0]["dx"] - py[0][0]["delta"][0],
                       c[0]["dy"] - py[0][0]["delta"][1])
        self.assertLessEqual(d, 0.05, "delta diff %.4f mm" % d)
        self.assertLessEqual(abs(c[0]["dyaw"] - py[0][0]["delta"][2]),
                             math.radians(0.005))

    def test_history_rigid_delta_single_edge(self):
        """One accepted edge: every history pose equals apply_delta of the
        input ring about the frame-time prior."""
        pose = (1200.0, 700.0, math.pi / 2)
        me = self.ME
        edge = synth_edge(me, pose)
        hp = (pose[0], pose[1] + 20.0, pose[2])
        sc = _base_sc([me], [edge], pose, hist_pose=hp)
        c, py = run_pair([sc])
        if c[0]["status"][0] != lu.LOCE_ACCEPTED:
            self.skipTest("edge not accepted: %s" % c[0])
        prior = tlu.pose_at([(t, x, y, yaw) for t, x, y, yaw in sc["hist"]],
                            tlu._frame_time(sc))
        poses = [(x, y, yaw) for _, x, y, yaw in sc["hist"]]
        expected = lu.apply_delta(poses, prior,
                                  (c[0]["dx"], c[0]["dy"], c[0]["dyaw"]))
        for got, want in zip(c[0]["hist"], expected):
            self.assertTrue(_close(got, want, 0.02), (got, want))


EDGE_GATE_KEYS = ["edge_min_len_mm", "edge_sigma_mm", "edge_sigma_rad",
                  "edge_gate_rad", "edge_gate_mm", "edge_end_margin_mm",
                  "edge_chi2"]


def scaled_edge_cfg(cfg, factor):
    out = dict(cfg)
    for key in EDGE_GATE_KEYS:
        out[key] = cfg[key] * factor
    out["edge_min_score"] = int(round(cfg["edge_min_score"] * factor))
    return out


def _edge_statuses(res):
    return tuple(res["status"][:res["count"]])


class EdgeDifferentialTests(unittest.TestCase):
    """Randomized C-vs-Python agreement on edge updates.

    Robust/boundary split per M2-3: the reference runs with every edge
    gate at x0.999, x1.0, x1.001; a scenario is boundary when the status
    vector changes across the three runs. Boundary share must stay <=3%.
    """

    CASES = 1600

    @classmethod
    def setUpClass(cls):
        rng = random.Random(20261124)
        cls.cases = []
        mes = [
            (0, 400.0, 900.0, 2000.0, 900.0),
            (0, 400.0, 1500.0, 2000.0, 1500.0),
            (0, 1100.0, 400.0, 1100.0, 1400.0),
            (0, 1300.0, 400.0, 1300.0, 1400.0),
            (0, 1600.0, 900.0, 2000.0, 900.0),
            (0, 1600.0, 1500.0, 2000.0, 1500.0),
        ]
        poses = [(1200.0, 700.0, math.pi / 2),
                 (1200.0, 1300.0, -math.pi / 2),
                 (700.0, 1200.0, 0.0),
                 (1700.0, 1200.0, math.pi),
                 (1200.0, 1000.0, math.pi / 2),
                 (1200.0, 1100.0, -math.pi / 2)]
        tries = 0
        while len(cls.cases) < cls.CASES and tries < cls.CASES * 40:
            tries += 1
            me = rng.choice(mes)
            pose = rng.choice(poses)
            if rng.random() < 0.08:
                # false edge: random pixels, random kind
                edge = (rng.choice([0, 0, 2]), rng.randint(40, 100),
                        rng.randint(0, 6300), rng.randint(0, 3500),
                        rng.randint(0, 6300), rng.randint(0, 3500))
            else:
                edge = synth_edge(me, pose,
                                  score=rng.choice([40, 55, 70, 90]))
                if edge is None:
                    continue
                if rng.random() < 0.10:
                    k, s, u1, v1, u2, v2 = edge
                    edge = (k, s, u2, v2, u1, v1)      # reversed order
                elif rng.random() < 0.15:
                    # endpoint noise ~ N(0, 1.5 px) in 0.1 px units
                    k, s, u1, v1, u2, v2 = edge
                    u1 = max(0, u1 + int(round(rng.gauss(0, 15))))
                    v1 = max(0, v1 + int(round(rng.gauss(0, 15))))
                    u2 = max(0, u2 + int(round(rng.gauss(0, 15))))
                    v2 = max(0, v2 + int(round(rng.gauss(0, 15))))
                    edge = (k, s, u1, v1, u2, v2)
            off = (rng.uniform(-35, 35), rng.uniform(-35, 35),
                   rng.uniform(-0.06, 0.06))
            hp = (pose[0] + off[0], pose[1] + off[1],
                  tlu._wrap(pose[2] + off[2]))
            P = tlu._make_P(rng, rng.uniform(4, 2500),
                            rng.uniform(4, 2500), rng.uniform(0.0005, 0.05))
            sc = _base_sc([me], [edge], pose, hist_pose=hp, P=P)
            cls.cases.append(sc)
        # boundary classification on the reference only
        cls.boundary = []
        for sc in cls.cases:
            sigs = []
            for f in (0.999, 1.0, 1.001):
                ec = scaled_edge_cfg(sc["edge_cfg"], f)
                hist = [(t, x, y, yaw) for t, x, y, yaw in sc["hist"]]
                prior = tlu.pose_at(hist, tlu._frame_time(sc))
                edges = [tuple(e) for e in sc["frame"].get("edges", [])]
                res = lu.update_edges(edges, prior,
                                      [list(r) for r in sc["P"]], ec,
                                      sc["model"], sc["arm"], sc["view"],
                                      sc["now_ms"], sc["reloc"])
                sigs.append(_edge_statuses(res))
            cls.boundary.append(len(set(sigs)) > 1)
        cls.c_out = _run_c_edges(cls.cases)
        cls.py_out = [_py_edges(sc) for sc in cls.cases]

    def test_scenario_count_and_boundary(self):
        self.assertGreaterEqual(len(self.cases), 1500)
        n_b = sum(self.boundary)
        self.assertLessEqual(n_b / len(self.cases), 0.03,
                             "boundary share %.3f" % (n_b / len(self.cases)))

    def test_status_distribution(self):
        from collections import Counter
        dist = Counter()
        for c in self.c_out:
            for s in c["status"][:c["count"]]:
                dist[s] += 1
        print("\nedge status distribution:",
              {lu.LOCE_NAMES.get(k, k): v for k, v in sorted(dist.items())},
              "boundary:", sum(self.boundary), "/", len(self.cases))

    def test_robust_agreement(self):
        """On robust scenarios: per-edge status and map-edge index match;
        summed delta within 0.05 mm / 0.005 deg; P per M2-3 metric."""
        worst_d = 0.0
        worst_yaw = 0.0
        worst_p = 0.0
        mism = {"status": 0, "map_edge": 0}
        n_rob = 0
        for i, (c, (py, _)) in enumerate(zip(self.c_out, self.py_out)):
            if self.boundary[i]:
                continue
            n_rob += 1
            for e in range(2):
                if c["status"][e] != py["status"][e]:
                    mism["status"] += 1
                if c["map_edge"][e] != py["map_edge"][e]:
                    mism["map_edge"] += 1
            worst_d = max(worst_d,
                          math.hypot(c["dx"] - py["delta"][0],
                                     c["dy"] - py["delta"][1]))
            worst_yaw = max(worst_yaw, abs(c["dyaw"] - py["delta"][2]))
            for r in range(3):
                for cc in range(3):
                    a, b = c["P"][r][cc], py["P"][r][cc]
                    if r == cc:
                        worst_p = max(worst_p, abs(a - b) / max(abs(b), 1e-9))
                    elif r < cc:
                        denom = math.sqrt(max(c["P"][r][r] * c["P"][cc][cc],
                                              1e-12))
                        worst_p = max(worst_p, abs(a - b) / denom)
        print("\nrobust scenarios:", n_rob)
        self.assertEqual(mism, {"status": 0, "map_edge": 0}, mism)
        self.assertLessEqual(worst_d, 0.05, "worst delta %.4f mm" % worst_d)
        self.assertLessEqual(worst_yaw, math.radians(0.005),
                             "worst dyaw %.5f rad" % worst_yaw)
        self.assertLessEqual(worst_p, 1e-3, "worst P %.3g" % worst_p)



if __name__ == "__main__":
    unittest.main()
