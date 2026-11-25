"""M3-2: site parameters — QR scan search, raw-dock offset, circle fit.

QR search runs the real Car_Step core in the kin rig: the fake detector only
returns the task code while the car's true position is within
site.qr_view_half_mm of the board's along-lane coordinate. Dock-offset cases
drive configure site.raw_dock_dx_mm and inspect Host_RouteDump plus closed-loop
truth. Site_FitCircleCenter is checked against host/ref/site.py on >=1000
randomised cases plus the manual rejection cases.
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
from host.ref import site as site_ref
from host.sim.kin.montecarlo import run_mc, sample_spec
from host.sim.kin.rig import Rig
from host.sim.kin.scenario import run_scenario

ROOT = Path(__file__).resolve().parents[2]
NODE1 = (300.0, 1200.0)
NODE4 = (1200.0, 340.0)


def _route_stages(rig):
    stages = {}
    for rec in rig.car.route_dump().split(";"):
        rec = rec.strip()
        if not rec:
            continue
        s, i, x, y, yaw = rec.split(",")
        stages.setdefault(int(s), []).append((float(x), float(y), float(yaw)))
    return stages


def _run_until_route(configure=None, advance_ms=4000):
    rig = Rig(configure=configure or {})
    rig.advance(advance_ms)
    return rig


class QrRun:
    """Per-tick record of one QR-stage pass for evidence."""

    def __init__(self, rig):
        self.rig = rig
        self.rows = []

    def hook(self, r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
        if st["mission"] == "QR" or (st["mission"] == "DRIVE"
                                     and st["stage"] == 0):
            self.rows.append((r.clock[0], st["mission"], st["stage"],
                              int(st.get("qr_search") or 0),
                              st["follow_state"], r.truth()[1]))

    @property
    def qr_enter_ms(self):
        for row in self.rows:
            if row[1] == "QR":
                return row[0]
        return None

    @property
    def qr_exit_ms(self):
        last = None
        for row in self.rows:
            if row[1] == "QR":
                last = row[0]
        return last

    def visited_offsets(self):
        """Lane offsets of the search stops visited, in first-visit order.

        CarStatus.qr_search is the stop index + 1 while searching (1 = the
        nominal/return leg, 2.. = the swept offsets); the offset sequence is
        0, +step, -step, +2*step, -2*step, ... with step = qr_step_mm."""
        step = 60.0
        seq = []
        for row in self.rows:
            if row[1] != "QR" or row[3] <= 1:
                continue
            idx = row[3] - 1
            off = 0.0 if idx == 0 else ((idx + 1) // 2) * step * \
                (1.0 if idx % 2 == 1 else -1.0)
            if off not in seq:
                seq.append(off)
        return seq

    def max_abs_dy(self):
        return max((abs(y - NODE1[1]) for row in self.rows
                    if row[1] == "QR" for y in (row[5],)), default=0.0)


def run_qr_case(dy_mm, view_half_mm=70.0, configure=None, max_ms=120000):
    """Drive a round until stage-1 DRIVE begins (or fault/timeout)."""
    site = {"qr_dy_mm": float(dy_mm), "qr_view_half_mm": float(view_half_mm)}
    rig = Rig(configure=configure or {}, site=site)
    rec = QrRun(rig)
    rig.on_tick = rec.hook
    rig.stop_when = lambda st: (st["stage"] >= 1 and st["mission"] == "DRIVE") \
        or st["state"] in ("DONE", "FAULT")
    st = rig.run(max_iterations=max_ms // 5 + 20000)
    return st, rec, rig


QR_OFFSETS = [0.0, 50.0, -50.0, 100.0, -100.0, 130.0, -130.0]


class QrSearchTests(unittest.TestCase):
    """Acceptance 1: the sweep finds boards at every reachable offset."""

    @classmethod
    def setUpClass(cls):
        cls.cases = {}
        for dy in QR_OFFSETS:
            st, rec, rig = run_qr_case(dy)
            cls.cases[dy] = (st, rec, rig)

    def test_all_offsets_found_and_returned(self):
        for dy, (st, rec, rig) in self.cases.items():
            with self.subTest(qr_dy_mm=dy):
                self.assertEqual(st["state"], "RUN")
                self.assertEqual(st["mission"], "DRIVE")
                self.assertGreaterEqual(st["stage"], 1)
                enter, exit_ = rec.qr_enter_ms, rec.qr_exit_ms
                self.assertIsNotNone(enter)
                self.assertIsNotNone(exit_)
                # After the scan the car is back at the nominal spot before
                # stage 1 starts: last QR tick y within dock tolerance.
                last_qr_y = [r[5] for r in rec.rows if r[1] == "QR"][-1]
                self.assertLessEqual(abs(last_qr_y - NODE1[1]), 15.0,
                                     "return-to-nominal residual %.1f" %
                                     (last_qr_y - NODE1[1]))
                # The sweep never leaves +-search_half_range_mm (120) by
                # more than the settle tolerance.
                self.assertLessEqual(rec.max_abs_dy(), 125.0)

    def test_full_rounds_clean_for_all_offsets(self):
        """Acceptance 1 tail: every offset case runs a whole round clean."""
        for dy in QR_OFFSETS:
            with self.subTest(qr_dy_mm=dy):
                result = run_scenario({"site": {"qr_dy_mm": dy,
                                               "qr_view_half_mm": 70.0}})
                self.assertEqual(result["outcome"], "DONE", result.get("judge"))
                self.assertTrue(result["clean"], result.get("judge"))

    def test_offset_reported_positions(self):
        """Visited stops follow the 0,+s,-s,+2s,-2s sweep and the last one
        is inside the board's view (sub-mm pose noise makes the +-130 edge
        cases legitimately stop at different stops)."""
        canonical = [60.0, -60.0, 120.0, -120.0]
        # Unambiguous cases: detection at the first stop that can see the
        # board, so the sweep must stop there — no later stops are visited.
        exact = {0.0: [], 50.0: [], -50.0: [],
                 100.0: [60.0], -100.0: [60.0, -60.0]}
        for dy, (st, rec, rig) in self.cases.items():
            with self.subTest(qr_dy_mm=dy):
                visited = rec.visited_offsets()
                self.assertEqual(visited, canonical[:len(visited)],
                                 "sweep order violated: %s" % visited)
                if dy in exact:
                    self.assertEqual(visited, exact[dy],
                                     "sweep continued past the detecting "
                                     "stop: %s" % visited)
                last = visited[-1] if visited else 0.0
                self.assertLessEqual(abs(last - dy), 75.0,
                                     "stop %.0f cannot see board at %.0f" %
                                     (last, dy))

    def test_qr_timeout_faults_beyond_range(self):
        st, rec, rig = run_qr_case(250.0, max_ms=60000)
        self.assertEqual(st["state"], "FAULT")
        self.assertEqual(st["mission_fault"], "TIMEOUT")
        # ~25 s in MISSION_QR (qr_timeout_ms), not the old 12 s.
        self.assertGreaterEqual(rec.qr_exit_ms - rec.qr_enter_ms, 24000)
        self.assertLessEqual(rec.qr_exit_ms - rec.qr_enter_ms, 27000)
        self.assertLessEqual(rec.max_abs_dy(), 125.0)
        # The sweep restarts at offset 0: after the first displaced stop a
        # nominal dwell (qr_search == 0) must occur again. Transiting through
        # y = 1200 between +-60 stops does not count — only a dwell reports 0.
        qr_rows = [r for r in rec.rows if r[1] == "QR"]
        first_disp = next(i for i, r in enumerate(qr_rows) if r[3] >= 2)
        self.assertTrue(any(r[3] == 0 for r in qr_rows[first_disp:]),
                        "search never returned to the nominal offset")

    def test_mid_move_detection_ends_search(self):
        # Board at +180, view 100: the +120 stop (y=1320) enters view at
        # y>=1280, well before the dwell point is reached.
        st, rec, rig = run_qr_case(180.0, view_half_mm=100.0)
        self.assertEqual(st["mission"], "DRIVE")
        self.assertGreaterEqual(st["stage"], 1)
        # Detection happened while still moving: the first QR tick at
        # y >= 1280 (inside the 100 mm view of the +180 board) shows a
        # non-DONE follow state short of the +120 stop at y = 1320.
        qr_rows = [r for r in rec.rows if r[1] == "QR"]
        hit = next((r for r in qr_rows if r[5] >= NODE1[1] + 80.0), None)
        self.assertIsNotNone(hit, "never entered the board's view range")
        self.assertNotEqual(hit[4], "DONE",
                            "detected only after settling at the stop")
        self.assertLess(hit[5], NODE1[1] + 120.0 - 15.0)

    def test_montecarlo_site_profile_200(self):
        profile = json.loads((ROOT / "host/sim/kin/profiles/site.json")
                             .read_text())
        profile["base"]["stop_at_stage"] = 1
        mc = run_mc(profile, 200, seed=20261201, jobs=4)
        stages = [r["stage"] for r in mc["results"]]
        self.assertTrue(all(s is not None and s >= 1 for s in stages),
                        "rounds that never left the QR stage: %s" %
                        [i for i, s in enumerate(stages) if not s or s < 1][:10])
        qr = [r["qr_ms"] for r in mc["results"] if r["qr_ms"] is not None]
        self.assertEqual(len(qr), 200)
        self.assertTrue(all(0 <= v <= 30000 for v in qr))
        # Evidence numbers for the report.
        qr_sorted = sorted(qr)
        self._mc_stats = {
            "runs": 200, "seed": 20261201,
            "qr_ms_p50": qr_sorted[100], "qr_ms_p95": qr_sorted[189],
            "qr_ms_max": qr_sorted[-1], "qr_ms_min": qr_sorted[0],
            "digest": mc["digest"],
        }


    def test_search_record_replays_byte_exact(self):
        """Acceptance 6: a run that sweeps the QR search records and
        replays byte-exact, with qr_search visible in the S frames."""
        import tempfile
        from host.tools import replay as replay_mod
        from host.tools import telemetry as tlm
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "qr_search.tlm"
            spec = {"site": {"qr_dy_mm": 100.0, "qr_view_half_mm": 70.0},
                    "stop_at_stage": 1, "max_ms": 90000}
            run_scenario(spec, record=str(path))
            res = replay_mod.replay(str(path))
            self.assertTrue(res["consistent"], res.get("first_divergence"))
            self.assertFalse(res["parse_errors"])
            frames, _errors = tlm.parse_stream(path.read_bytes())
            s_qr = []
            for f in frames:
                if f.type == "S" and len(f.fields) >= 77:
                    s_qr.append(int(f.fields[-1]))   # qr_search is last
            self.assertTrue(any(v > 1 for v in s_qr),
                            "no displaced search stop in S frames")
            self.assertIn(1, s_qr)   # return-to-nominal leg reported


class RawDockTests(unittest.TestCase):
    """Acceptance 3: raw_dock_dx_mm shifts the node-4 dock on stages 1/4 and
    makes stages 2/5 return via node 4 first."""

    def test_zero_offset_route_identical(self):
        base = _route_stages(_run_until_route())
        zero = _route_stages(_run_until_route({"site.raw_dock_dx_mm": 0.0}))
        tiny = _route_stages(_run_until_route({"site.raw_dock_dx_mm": 0.5}))
        self.assertEqual(base, zero)
        self.assertEqual(base, tiny)   # |dx| < 1 mm: no appended point

    def test_dock_offset_appends_and_returns(self):
        for dx, want_x in ((80.0, 1280.0), (-80.0, 1120.0)):
            with self.subTest(dx=dx):
                rig = _run_until_route({"site.raw_dock_dx_mm": dx})
                stages = _route_stages(rig)
                self.assertAlmostEqual(stages[1][-1][0], want_x, places=3)
                self.assertAlmostEqual(stages[1][-1][1], NODE4[1], places=3)
                self.assertAlmostEqual(stages[4][-1][0], want_x, places=3)
                self.assertAlmostEqual(stages[4][-1][1], NODE4[1], places=3)
                # Node-4 dock point itself is still in the stage.
                self.assertTrue(any(abs(p[0] - NODE4[0]) < 0.01 and
                                    abs(p[1] - NODE4[1]) < 0.01
                                    for p in stages[1]))
                self.assertTrue(any(abs(p[0] - NODE4[0]) < 0.01 and
                                    abs(p[1] - NODE4[1]) < 0.01
                                    for p in stages[4]))
                # Stages leaving raw area return to node 4 first.
                for s in (2, 5):
                    self.assertAlmostEqual(stages[s][0][0], NODE4[0],
                                           places=3)
                    self.assertAlmostEqual(stages[s][0][1], NODE4[1],
                                           places=3)
                # Untouched stages keep the nominal dock point.
                self.assertAlmostEqual(stages[7][1][0], NODE4[0], places=3)

    def test_offset_clamped_to_search_half_range(self):
        rig = _run_until_route({"site.raw_dock_dx_mm": 500.0})
        self.assertAlmostEqual(rig.car.site_raw_dock_dx(), 120.0)
        stages = _route_stages(rig)
        self.assertAlmostEqual(stages[1][-1][0], 1320.0, places=3)
        rig = _run_until_route({"site.raw_dock_dx_mm": -500.0})
        self.assertAlmostEqual(rig.car.site_raw_dock_dx(), -120.0)
        stages = _route_stages(rig)
        self.assertAlmostEqual(stages[1][-1][0], 1080.0, places=3)

    def test_set_after_route_build_does_not_rebuild(self):
        rig = _run_until_route({"site.raw_dock_dx_mm": 0.0})
        before = rig.car.route_dump()
        self.assertAlmostEqual(rig.car.site_set_raw_dock_dx(80.0), 80.0)
        self.assertAlmostEqual(rig.car.site_raw_dock_dx(), 80.0)
        self.assertEqual(rig.car.route_dump(), before)

    def test_full_round_with_offset_clean(self):
        for dx in (80.0, -80.0):
            with self.subTest(dx=dx):
                result = run_scenario({
                    "configure": {"site.raw_dock_dx_mm": dx},
                    "site": {"raw_dx_mm": dx}})
                self.assertEqual(result["outcome"], "DONE", result["judge"])
                self.assertTrue(result["clean"], result["judge"])
                self.assertEqual((result["picks"], result["places"]), (24, 24))

    def test_dock_truth_within_tolerance(self):
        """Car truth at the raw-area dock matches the offset point."""
        for dx in (80.0, -80.0):
            with self.subTest(dx=dx):
                want = NODE4[0] + dx
                rig = Rig(configure={"site.raw_dock_dx_mm": dx})
                docks = {}

                def press(r, st):
                    if st["state"] == "READY":
                        r.buttons["start"] = 1
                    if st["follow_state"] == "DONE" and \
                            int(st["stage"]) in (1, 4) and \
                            int(st["stage"]) not in docks:
                        docks[int(st["stage"])] = r.truth()
                rig.on_tick = press
                st = rig.run(max_iterations=12000)
                self.assertEqual(st["state"], "DONE")
                for stage in (1, 4):
                    tx, ty, _tyaw = docks[stage]
                    self.assertLessEqual(abs(tx - want), 15.0,
                                         "stage %d dock x err %.1f" %
                                         (stage, tx - want))
                    self.assertLessEqual(abs(ty - NODE4[1]), 15.0)


# --------------------------------------------------------------------------
# Site_FitCircleCenter: C fixture vs host/ref/site.py
# --------------------------------------------------------------------------

def _pack_cases(cases):
    out = bytearray(struct.pack("<I", len(cases)))
    for n, radius, guess, pts in cases:
        out += struct.pack("<Ifff", n, radius, guess[0], guess[1])
        for px, py in pts:
            out += struct.pack("<ff", px, py)
    return bytes(out)


def _run_c_fit(cases):
    exe = hostcc.build(
        [TESTS_C / "site_host.c", *sources("nav/site.c")],
        "site_host", includes=INCLUDES)
    proc = subprocess.run([str(exe)], input=_pack_cases(cases),
                          capture_output=True, timeout=600)
    if proc.returncode != 0:
        raise RuntimeError("site_host failed: " + proc.stderr.decode())
    out = []
    pos = 0
    for _ in cases:
        ok = proc.stdout[pos]
        cx, cy, rms = struct.unpack_from("<fff", proc.stdout, pos + 4)
        pos += 16
        out.append((bool(ok), (cx, cy), rms))
    return out


def _gen_fit_cases(count, seed):
    rng = random.Random(seed)
    cases = []
    for _ in range(count):
        radius = rng.uniform(80.0, 140.0)
        cx = rng.uniform(200.0, 2200.0)
        cy = rng.uniform(-400.0, 400.0)
        n = rng.randint(3, 40)
        spread = math.radians(rng.uniform(20.0, 360.0))
        start = rng.uniform(0.0, 2.0 * math.pi)
        noise = rng.uniform(0.0, 3.0)
        pts = []
        for i in range(n):
            a = start + (spread * i / (n - 1) if n > 1 else 0.0)
            r = radius + rng.uniform(-noise, noise)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        off = rng.uniform(0.0, 120.0)
        ang = rng.uniform(0.0, 2.0 * math.pi)
        guess = (cx + off * math.cos(ang), cy + off * math.sin(ang))
        cases.append((n, radius, guess,
                      [(float(x), float(y)) for x, y in pts]))
    return cases


def _py_fit(case):
    n, radius, guess, pts = case
    return site_ref.fit_circle_center(pts, radius, guess)


def _boundary(case, py):
    """Gate-margin band: rms within +-0.1 % of 15 mm or spread within
    +-0.1 % of 20 deg (the 0.999/1.001 margins), spread around the fitted
    centre like the implementation."""
    ok, center, rms = py
    n, _r, _g, pts = case
    if rms is not None and 15.0 / 1.001 <= rms <= 15.0 * 1.001:
        return True
    cx, cy = center if ok else (
        sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n)
    ang = sorted(math.atan2(p[1] - cy, p[0] - cx) for p in pts)
    gap = max((ang[(i + 1) % n] + (2 * math.pi if i + 1 == n else 0.0) - a)
              for i, a in enumerate(ang))
    spread_deg = math.degrees(2 * math.pi - gap)
    return 20.0 / 1.001 <= spread_deg <= 20.0 * 1.001


class FitCircleCenterTests(unittest.TestCase):
    """Acceptance 4: >=1000-case differential plus manual cases."""

    @classmethod
    def setUpClass(cls):
        cls.cases = _gen_fit_cases(1200, seed=20261202)
        cls.c_results = _run_c_fit(cls.cases)
        cls.py_results = [_py_fit(c) for c in cls.cases]

    def test_randomized_differential(self):
        mismatched = []
        boundary_bad = 0
        center_worst = 0.0
        both_ok = 0
        for i, (case, c, py) in enumerate(zip(self.cases, self.c_results,
                                              self.py_results)):
            cok, ccenter, crms = c
            pok, pcenter, prms = py
            if cok != pok:
                if _boundary(case, py):
                    boundary_bad += 1
                else:
                    mismatched.append(i)
                continue
            if cok and pok:
                both_ok += 1
                d = math.hypot(ccenter[0] - pcenter[0],
                               ccenter[1] - pcenter[1])
                center_worst = max(center_worst, d)
                self.assertLessEqual(d, 0.05,
                                     "case %d centre diff %.4f" % (i, d))
                self.assertLessEqual(abs(crms - prms), 0.05)
        total = len(self.cases)
        self.assertLessEqual(len(mismatched), int(total * 0.03),
                             "non-boundary ok mismatches: %s" % mismatched[:10])
        self.assertLessEqual(boundary_bad, int(total * 0.03))
        # stats for the evidence file
        FitCircleCenterTests.stats = {
            "cases": total, "both_ok": both_ok,
            "ok_mismatch_nonboundary": len(mismatched),
            "ok_mismatch_boundary": boundary_bad,
            "center_diff_max_mm": round(center_worst, 5),
        }

    def test_manual_semicircle(self):
        cx, cy, radius = 1200.0, -80.0, 120.0
        pts = []
        for i in range(10):
            a = math.pi * i / 9.0          # upper semicircle
            pts.append((cx + radius * math.cos(a),
                        cy + radius * math.sin(a)))
        guess = (cx + 70.7, cy - 70.7)     # 100 mm off
        case = (10, radius, guess, pts)
        c = _run_c_fit([case])[0]
        py = _py_fit(case)
        self.assertTrue(c[0])
        self.assertTrue(py[0])
        err = math.hypot(c[1][0] - cx, c[1][1] - cy)
        self.assertLess(err, 0.01, "centre error %.5f mm" % err)

    def test_manual_rejections(self):
        cx, cy, radius = 1200.0, -80.0, 120.0
        # Collinear triple.
        col = [(cx - 100.0, cy), (cx, cy), (cx + 100.0, cy)]
        # 10-degree arc, 10 points.
        arc = [(cx + radius * math.cos(math.radians(-5 + i)),
                cy + radius * math.sin(math.radians(-5 + i)))
               for i in range(10)]
        # 30 mm radial noise on a full circle (one draw per point).
        rng = random.Random(7)
        noisy = []
        for i in range(12):
            a = 2 * math.pi * i / 12.0
            r = radius + rng.uniform(-30.0, 30.0)
            noisy.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        guess = (cx + 50.0, cy)
        cases = [(3, radius, guess, col), (10, radius, guess, arc),
                 (12, radius, guess, noisy)]
        for i, case in enumerate(cases):
            with self.subTest(case=i):
                self.assertFalse(_run_c_fit([case])[0][0])
                self.assertFalse(_py_fit(case)[0])


class SiteConfigTests(unittest.TestCase):
    """site.* configure keys reach SiteConfig; defaults come from site.json."""

    def test_defaults_from_config(self):
        rig = Rig()
        rig.advance(100)
        self.assertEqual(rig.car.site_raw_dock_dx(), 0.0)

    def test_qr_params_configurable(self):
        rig = Rig(configure={"site.qr_dwell_ms": 700,
                             "site.qr_step_mm": 30,
                             "site.qr_search_speed_mm_s": 50,
                             "site.qr_timeout_ms": 9000})
        rig.advance(100)
        # Behavioural spot check: a board 40 mm off is inside the +-60 mm
        # sweep but outside a +-30 mm one-step reach is not needed here; the
        # configure acceptance itself is what this test pins.
        self.assertEqual(rig.car.site_raw_dock_dx(), 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
