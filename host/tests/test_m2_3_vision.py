"""M2-3 segment 3: synthetic vision closed-loop acceptance (items 3-9).

All scenarios run the real Car_Step core against the plant with the ideal
K-frame synthesizer (host/sim/kin/features.py). Item 3 (startup convergence)
lives in firmware/tests/test_loc_update.py next to the C fixture.
"""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))

from host.ref import camera as camref
from host.sim.kin.features import (BORDER_PX, IMG_H_PX, IMG_W_PX,
                                   LandmarkFeatures, vision_configure)
from host.sim.kin.rig import Rig
from host.sim.kin.scenario import run_scenario
from host.tools import replay as replay_mod
from host.tools import telemetry as tlm

ROOT = Path(__file__).resolve().parents[2]

VISION = {"enabled": True}
NOMINAL = [(1, []), (1, [3]), (1, [3, 7]), (2, []), (2, [3]), (2, [3, 7])]

# The three perturbations named by the M2-3 brief (wheel radius +1.5 %,
# gyro scale +0.5 %, start heading +0.5 deg). Probing shows that on the
# post-M1-9 navigator these magnitudes stay clean without vision on every
# nominal group — the m1-6b violations they were taken from predate the
# M1-9 navigation work. They are kept for the record; the *_strong variants
# are the smallest values that actually violate vision-off on z1-g3
# (radius 1.03 clean / 1.04 violates; imu 1.005 clean / 1.01 violates;
# dyaw 1.5 clean / 2.0 violates) and provide the non-vacuous control.
PERTURBS = [
    ("wheel-radius", {"plant": {"radius_scale_common": 1.015}}),
    ("gyro-scale", {"imu": {"scale": 1.005}}),
    ("start-heading", {"start": [0.0, 0.0, 0.5]}),
]
PERTURBS_STRONG = [
    ("wheel-radius-strong", {"plant": {"radius_scale_common": 1.04}}),
    ("gyro-scale-strong", {"imu": {"scale": 1.01}}),
    ("start-heading-strong", {"start": [0.0, 0.0, 2.0]}),
]


def _spec(zone, grids, vision=True, configure=None, **extra):
    spec = {"zone": zone, "grids": list(grids)}
    if vision:
        spec["vision"] = dict(VISION)
    if configure:
        spec["configure"] = dict(configure)
    spec.update(extra)
    return spec


def _run_reloc(teleport_when, max_ms=240000):
    """Closed-loop run with a one-shot truth teleport during DRIVE.

    teleport_when(rig, status, features) -> bool decides the tick; the plant
    is then shifted 60 mm to the body-left. Returns (final_status, events).
    """
    rig = Rig(configure=vision_configure())
    rig.features = LandmarkFeatures(rig)
    events = {"teleported": False, "t0": None, "reloc_at": None,
              "recovered_at": None, "max_mode": 0, "visible_at_tp": None,
              "last_fix": 0, "fix_at_tp": 0, "pose_fault": None}

    def on_tick(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
            return
        if not events["teleported"] and st.get("mission") == "DRIVE" \
                and teleport_when(r, st):
            tx, ty, tyaw = r.truth()
            yaw = math.radians(tyaw)
            r.plant.x_mm += -math.sin(yaw) * 60.0
            r.plant.y_mm += math.cos(yaw) * 60.0
            events.update(teleported=True, t0=int(st["now_ms"]),
                          visible_at_tp=st.get("_visible", -1),
                          fix_at_tp=int(st.get("fix_pose", 0)
                                        + st.get("fix_point", 0)))
            return
        if events["teleported"]:
            lm = int(st.get("loc_mode") or 0)
            events["max_mode"] = max(events["max_mode"], lm)
            now = int(st["now_ms"])
            if lm == 2 and events["reloc_at"] is None:
                events["reloc_at"] = now
            if events["reloc_at"] is not None and lm == 0 \
                    and events["recovered_at"] is None:
                events["recovered_at"] = now
            fix = int(st.get("fix_pose", 0) + st.get("fix_point", 0))
            events["last_fix"] = fix
            if st["state"] == "FAULT" and events["pose_fault"] is None:
                events["pose_fault"] = st.get("mission_fault")

    rig.on_tick = on_tick
    rig.stop_when = lambda st: int(st["now_ms"]) > max_ms \
        or st.get("state") in ("DONE", "FAULT")
    final = rig.run(max_iterations=max_ms // 5 + 20000)
    return final, events


def _enabled_count(rig, st):
    """Visible landmarks of the kinds the update enables ({0, 2}). Uses
    probe() so the call does not consume a period_ms production slot."""
    frame = {"timestamp_ms": int(st["now_ms"]), "camera_id": "ARM",
             "frame_id": 0}
    feats = rig.features
    probe = getattr(feats, "probe", None)
    try:
        pts, _ = (probe(frame) if probe is not None
                  else feats.observe(frame))
    except Exception:
        return -1
    return sum(1 for k, _u, _v, _s in pts if k in (0, 2))


def _teleport_predicate(rig, st, t0, t1, min_enabled=1):
    """Teleport +60 mm body-left the first moving tick inside [t0, t1) that
    sees at least min_enabled usable landmarks. The windows are z1-g3 route
    timings measured on the nominal vision run (see evidence/m2/m2-3.json)."""
    n = int(st["now_ms"])
    if not (t0 <= n < t1):
        return False
    en = _enabled_count(rig, st)
    st["_visible"] = en
    moving = bool(rig.rpm) and max(abs(v) for v in rig.rpm) > 5.0
    return moving and en >= min_enabled


class TimingTests(unittest.TestCase):
    """t_f must equal the capture instant the synthesizer projects."""

    def test_frame_time_equals_capture_instant(self):
        """Empirical pin of the t_f relationship: for every K frame fed at
        clock T with wire age a, the car consumes it at T+10 (received_ms),
        so t_f = T+10-a-latency_ms must equal the capture instant T-a that
        the synthesizer projects (timestamp_ms = produce_clock - age)."""
        import re
        rig = Rig(configure=vision_configure())
        rig.features = LandmarkFeatures(rig)
        feeds = []     # (clock_at_feed, age_ms parsed from the wire)
        events = []    # (now_ms of the consuming Car_Step,)
        orig_feed = rig.car.feed_vision
        k_re = re.compile(rb"\$K,(-?\d+),(-?\d+),ARM,(\d+),")

        def feed_spy(data):
            orig_feed(data)
            for m in k_re.finditer(bytes(data)):
                feeds.append((rig.clock[0], int(m.group(3))))
        rig.car.feed_vision = feed_spy
        prev = [0]

        def on_tick(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
                return
            total = (st.get("fix_pose", 0) + st.get("fix_point", 0)
                     + st.get("fix_rejected", 0) + st.get("fix_dropped", 0))
            if total > prev[0]:
                events.append(int(st["now_ms"]))
            prev[0] = total

        rig.on_tick = on_tick
        rig.stop_when = lambda st: int(st["now_ms"]) > 15000 \
            or len(events) >= 4
        rig.run(max_iterations=6000)
        self.assertGreaterEqual(len(events), 3, "too few K frames consumed")
        self.assertEqual(len(feeds), len(events),
                         "fed %d frames but %d consumptions"
                         % (len(feeds), len(events)))
        latency = 10                          # vision_configure() default
        for i, ((t_feed, age), now_consume) in enumerate(zip(feeds, events)):
            timestamp = t_feed - age          # capture instant on the clock
            self.assertEqual(now_consume, t_feed + 10,
                             "frame %d consumed at %d, fed at %d"
                             % (i, now_consume, t_feed))
            t_f = now_consume - age - latency
            self.assertEqual(t_f, timestamp,
                             "frame %d: t_f %d != capture %d"
                             % (i, t_f, timestamp))


class VisionAcceptanceTests(unittest.TestCase):
    """Items 4-9 share one setUpClass of scenario runs."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.results = {}

        # -- item 4: perturbations, vision off and on --------------------
        for name, perturb in PERTURBS + PERTURBS_STRONG:
            cls.results["perturb-%s-off" % name] = run_scenario(
                _merge_spec(perturb, vision=False))
            cls.results["perturb-%s-on" % name] = run_scenario(
                _merge_spec(perturb, vision=True))

        # -- item 5: lane gate ON, six nominal + two controls ------------
        gate = {"ignore_lane_clearance": 0}
        for zone, grids in NOMINAL:
            key = "gate-z%d-g%s" % (zone, "".join(str(g) for g in grids) or "0")
            cls.results[key] = run_scenario(
                _spec(zone, grids, configure=gate))
        cls.results["gate-allkinds"] = run_scenario(
            _spec(1, [3], configure=dict(gate, **{"locu.all_kinds": 1})))
        cls.results["gate-kcross"] = run_scenario(
            _spec(1, [3], configure=dict(gate, **{"localizer.k_cross": 0.01})))

        # -- item 7 + 9: z1-g3 nominal vision, latency 10 vs 110 ---------
        # The latency-10 run doubles as the item-9 record (same spec).
        cls.record_path = str(Path(cls.tmp.name) / "z1-g3-vision.tlm")
        cls.results["lat10"] = run_scenario(
            _spec(1, [3]), record=cls.record_path)
        cls.results["lat110"] = run_scenario(
            {"zone": 1, "grids": [3],
             "vision": {"enabled": True, "latency_ms": 110}})

        # -- arm log for the STOW drive-view check (item 8 rework: no test
        # hook; a plain vision run supplies the samples) ------------------
        cls.arm_log = []
        rig = Rig(configure=vision_configure())
        rig.features = LandmarkFeatures(rig)

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
            fb = r.car.arm_feedback()
            if fb is not None:
                cls.arm_log.append((int(st["now_ms"]), st.get("mission"),
                                    st.get("grip_stage"),
                                    fb["actual"]["yaw_deg"],
                                    fb["actual"]["slide_mm"],
                                    fb["actual"]["lift_mm"]))
        rig.on_tick = press
        rig.stop_when = lambda st: int(st["now_ms"]) > 200000
        rig.run(max_iterations=45000)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    # -- item 4 ---------------------------------------------------------
    def test_perturbation_vision_off_baseline_recorded(self):
        for name, _p in PERTURBS:
            r = self.results["perturb-%s-off" % name]
            with self.subTest(perturbation=name):
                # At the brief's magnitudes the post-M1-9 navigator stays
                # clean without vision (verified on all six nominal groups);
                # record the outcome for evidence rather than asserting a
                # violation that no longer exists.
                self.assertIn(r["outcome"], ("DONE", "FAULT", "TIMEOUT"))
        for name, _p in PERTURBS_STRONG:
            r = self.results["perturb-%s-off" % name]
            with self.subTest(perturbation=name):
                self.assertFalse(r["clean"],
                                 "%s unexpectedly clean vision-off" % name)

    def test_perturbation_vision_on_completes_clean(self):
        for name, _p in PERTURBS + PERTURBS_STRONG:
            r = self.results["perturb-%s-on" % name]
            with self.subTest(perturbation=name):
                self.assertFalse(r["judge"]["violation"],
                                 "%s judge: %s" % (name, r["judge"]))
                self.assertEqual(r["outcome"], "DONE",
                                 "%s outcome %s fault %s"
                                 % (name, r["outcome"], r["mission_fault"]))

    # -- item 5 ---------------------------------------------------------
    def test_lane_gate_nominal_no_boundary_violation(self):
        for zone, grids in NOMINAL:
            key = "gate-z%d-g%s" % (zone, "".join(str(g) for g in grids) or "0")
            r = self.results[key]
            with self.subTest(key=key):
                self.assertFalse(r["judge"]["violation"], r["judge"])

    def test_lane_gate_stops_only_by_hold_or_reloc_timeout(self):
        for key, r in self.results.items():
            if not key.startswith("gate-"):
                continue
            with self.subTest(key=key):
                if r["outcome"] == "FAULT":
                    self.assertEqual(r["mission_fault"], "POSE",
                                     "%s fault %s" % (key, r["mission_fault"]))
                # DONE runs have no fault stop. TIMEOUT (the 400 s wall
                # clock) is impossible unmutated: HOLD/RELOC always fault
                # within their timeouts, so reaching it means a stop
                # mechanism broke (mutation j).
                self.assertIn(r["outcome"], ("DONE", "FAULT"),
                              "%s outcome %s" % (key, r["outcome"]))

    def test_lane_gate_reports_hold_reloc_counts(self):
        # Evidence-grade numbers are asserted loosely here; exact values go
        # into evidence/m2/m2-3.json. Every gate-on run must expose the
        # counters (zeros allowed).
        for zone, grids in NOMINAL:
            key = "gate-z%d-g%s" % (zone, "".join(str(g) for g in grids) or "0")
            lm = self.results[key]["loc_mode"]
            with self.subTest(key=key):
                self.assertIn("hold_entries", lm)
                self.assertIn("reloc_entries", lm)
                self.assertGreaterEqual(lm["hold_ms"], 0)
                self.assertGreaterEqual(lm["reloc_ms"], 0)

    # -- item 7 ---------------------------------------------------------
    def test_latency_compensation_matters(self):
        a = self.results["lat10"]["error"]
        b = self.results["lat110"]["error"]
        # +100 ms of unmodelled latency must be noticeably worse.
        self.assertGreater(b["drive_max_mm"], a["drive_max_mm"] + 2.0,
                           "lat10=%s lat110=%s" % (a, b))
        self.assertGreater(b["drive_max_deg"], a["drive_max_deg"])

    # -- item 8 ---------------------------------------------------------
    def test_stow_returns_gimbal_to_drive_view(self):
        # During manipulation the gimbal must leave the drive yaw on at
        # least one transfer, and every post-STOW sample must sit at the
        # drive pose (yaw -90, slide stow, lift travel=400).
        settled = ("IDLE", "DONE")   # grip_stage names; DONE persists between transfers
        yaw_dev = [e for e in self.arm_log
                   if e[2] not in settled
                   and (abs(e[3] - (-90.0)) > 3.0 or abs(e[4] - 35.0) > 3.0
                        or abs(e[5] - 400.0) > 3.0)]
        self.assertTrue(yaw_dev,
                        "gimbal never left the drive pose — check is vacuous")
        stow_slide = 35.0     # vehicle.json arm.stow_slide_mm
        # Only count samples where the grip state machine is settled: the
        # STOW return motion itself is still in a non-settled stage, so this
        # filters out the legitimate transient while still catching a gimbal
        # parked off the drive view between transfers.
        drive_idle = [e for e in self.arm_log
                      if e[1] == "DRIVE" and e[2] in settled and e[0] > 30000]
        self.assertTrue(drive_idle, "no DRIVE+IDLE arm samples recorded")
        bad = [e for e in drive_idle
               if not (abs(e[3] - (-90.0)) <= 2.0
                        and abs(e[4] - stow_slide) <= 2.0
                        and abs(e[5] - 400.0) <= 3.0)]
        self.assertLessEqual(len(bad), max(2, len(drive_idle) // 100),
                             "post-STOW samples off drive view: %s" % bad[:3])

    # -- item 9 ---------------------------------------------------------
    def test_vision_record_replays_byte_exact(self):
        res = replay_mod.replay(self.record_path)
        self.assertTrue(res["consistent"],
                        "divergence: %s" % res.get("first_divergence"))
        self.assertFalse(res["parse_errors"])


class RelocationTests(unittest.TestCase):
    """Item 6: 60 mm lateral truth offset mid-drive (z1-g3 route timings)."""

    def test_reloc_at_landmarks_recovers(self):
        # ~28.0-30.0 s: inside a sustained two-landmark (kind 0) leg. The
        # offset produces effective rejections, RELOC is entered, the next
        # multi-point frames accept and the run completes.
        pred = lambda rig, st: _teleport_predicate(rig, st, 28000, 30000)
        final, ev = _run_reloc(pred, max_ms=120000)
        self.assertTrue(ev["teleported"], "never teleported")
        self.assertEqual(ev["max_mode"], 2, "never entered RELOC: %s" % ev)
        self.assertIsNotNone(ev["reloc_at"])
        self.assertIsNotNone(ev["recovered_at"],
                             "no return to TRACK: %s" % ev)
        recovery_ms = ev["recovered_at"] - ev["reloc_at"]
        self.assertLess(recovery_ms, 20000)
        self.assertEqual(final["state"], "DONE", final.get("mission_fault"))

    def test_reloc_at_no_landmarks_faults(self):
        # ~34.0-37.0 s: a sustained two-landmark (kind 0) leg well before
        # the ~3.5 s kind-1-only apron (kinds 1/3 are disabled, so the
        # update sees no points there). M2-4b's 10 Hz frames need the
        # longer leg: five effective rejects plus 400 mm of reject-driving
        # must elapse before the apron, otherwise the first post-teleport
        # frame already finds candidates in the inflated covariance and
        # TRACK recovers instead of entering RELOC. RELOC is entered on
        # the landmark leg, no multi-point frame ever arrives in the
        # apron, and the RELOC timeout faults.
        # M3-4: the launch flow (expand + ~220 ms wait-fix on zone 1) delays
        # Mission_Start by ~230 ms, so the absolute-time window shifts by the
        # same amount to stay on the same landmark leg.
        pred = lambda rig, st: _teleport_predicate(rig, st, 34230, 37230)
        final, ev = _run_reloc(pred, max_ms=120000)
        self.assertTrue(ev["teleported"], "never teleported")
        self.assertEqual(ev["max_mode"], 2,
                         "expected RELOC entry: %s" % ev)
        self.assertIsNone(ev["recovered_at"],
                          "unexpected recovery: %s" % ev)
        self.assertEqual(final["state"], "FAULT")
        self.assertEqual(final.get("mission_fault"), "POSE",
                         "fault %s events %s" % (final.get("mission_fault"), ev))


class _AnchorPointFeatures(LandmarkFeatures):
    """While the vehicle is within ANCHOR_RADIUS_MM of ANCHOR_MM, emit
    exactly one point: the projection of a fixed world anchor that sits
    >270 mm from every enabled landmark (field centre), so the frame is
    usable but has no candidate. Elsewhere delegate to the real
    synthesizer."""

    ANCHOR_MM = (1200.0, 1200.0)
    ANCHOR_RADIUS_MM = 430.0

    def __init__(self, rig):
        super().__init__(rig)
        self.anchor_frames = 0

    def observe(self, frame):
        if not self._view_ready():
            return ([], [])
        x, y, yaw_deg = self._truth_at(int(frame["timestamp_ms"]))
        dx = self.ANCHOR_MM[0] - x
        dy = self.ANCHOR_MM[1] - y
        if math.hypot(dx, dy) > self.ANCHOR_RADIUS_MM:
            return super().observe(frame)
        yaw = math.radians(yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        if abs(bx) <= self.occlude_x and abs(by) <= self.occlude_y:
            return ([], [])
        out = camref.body_to_pixel(self.model, self.arm, self.view, bx, by, 0.0)
        if out is None:
            return ([], [])
        u, v, inside = out
        if not inside or u < BORDER_PX or u > IMG_W_PX - BORDER_PX \
                or v < BORDER_PX or v > IMG_H_PX - BORDER_PX:
            return ([], [])
        self.anchor_frames += 1
        return ([(0, int(round(u * 10.0)), int(round(v * 10.0)), 90)], [])


class SinglePointRejectTests(unittest.TestCase):
    """Effective rejections count only frames with >= 2 usable points:
    a sustained run of single-point, no-candidate frames over > 400 mm of
    driving must never enter RELOC."""

    def test_single_point_rejects_never_enter_reloc(self):
        rig = Rig(configure=vision_configure())
        feats = _AnchorPointFeatures(rig)
        rig.features = feats
        ev = {"max_mode": 0, "in_win": False, "prev": None,
              "win_dist": 0.0, "win_rej": 0, "rej_start": 0}

        def on_tick(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
                return
            tx, ty, _tyaw = r.truth()
            d = math.hypot(tx - _AnchorPointFeatures.ANCHOR_MM[0],
                          ty - _AnchorPointFeatures.ANCHOR_MM[1])
            in_win = d <= _AnchorPointFeatures.ANCHOR_RADIUS_MM \
                and st.get("mission") == "DRIVE"
            if in_win and not ev["in_win"]:
                ev.update(in_win=True, prev=(tx, ty),
                          rej_start=int(st.get("fix_rejected", 0)))
            elif in_win and ev["prev"] is not None:
                px, py = ev["prev"]
                ev["win_dist"] += math.hypot(tx - px, ty - py)
                ev["prev"] = (tx, ty)
            elif not in_win and ev["in_win"]:
                ev["in_win"] = False
                ev["win_rej"] += int(st.get("fix_rejected", 0)) \
                    - ev["rej_start"]
            lm = int(st.get("loc_mode") or 0)
            ev["max_mode"] = max(ev["max_mode"], lm)

        rig.on_tick = on_tick
        rig.stop_when = lambda st: int(st["now_ms"]) > 200000 \
            or st.get("state") in ("DONE", "FAULT")
        final = rig.run(max_iterations=45000)
        if ev["in_win"]:
            ev["win_rej"] += int(final.get("fix_rejected", 0)) - ev["rej_start"]
        self.assertGreaterEqual(feats.anchor_frames, 20,
                                "anchor window never produced frames")
        self.assertGreaterEqual(ev["win_rej"], 5,
                                "fewer than 5 rejected frames in window: %s" % ev)
        self.assertGreaterEqual(ev["win_dist"], 400.0,
                                "window covered %.1f mm < 400 mm"
                                % ev["win_dist"])
        self.assertLess(ev["max_mode"], 2,
                        "entered RELOC on single-point frames: %s" % ev)
        self.assertEqual(final["state"], "DONE", final.get("mission_fault"))


def _merge_spec(base, vision):
    spec = dict(base)
    spec["vision"] = {"enabled": bool(vision)}
    return spec


if __name__ == "__main__":
    unittest.main()
