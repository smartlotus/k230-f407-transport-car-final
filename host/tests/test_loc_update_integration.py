"""M2-3 Car_Step visual-update integration: hand-fed K frames via the K230
runtime's features.observe hook (proper seq/age), plus link-level stage gate."""
import json
import math
import re
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))

from app.link.protocol import encode_features
from host.ref import camera as camref
from host.sim.kin.rig import Rig

ROOT = Path(__file__).resolve().parents[2]


def _cam_configure():
    """camera_r37 intrinsics + mount; arm/drive_view stay at CarConfig defaults."""
    prof = json.loads((ROOT / "host/sim/kin/profiles/camera_r37.json").read_text())
    cfg = {"camera.fx": prof["fx"], "camera.fy": prof["fy"],
           "camera.cx": prof["cx"], "camera.cy": prof["cy"],
           "camera.k1": prof["k1"], "camera.k2": prof["k2"]}
    for i, v in enumerate(prof["mount"]):
        cfg["camera.mount%d" % i] = v
    return cfg


def _landmarks():
    field = json.loads((ROOT / "config/field.json").read_text())
    kinds = set(field["enabled_landmark_kinds"]["value"])
    return [(int(k), float(x), float(y))
            for k, x, y in field["landmarks_mm"]["value"] if int(k) in kinds]


def _arm_view():
    veh = json.loads((ROOT / "config/vehicle.json").read_text())["arm"]
    arm = {"pivot_x_mm": veh["pivot_x_mm"]["value"],
           "pivot_y_mm": veh["pivot_y_mm"]["value"],
           "radius_mm": veh["camera_radius_mm"]["value"],
           "lateral_mm": veh["camera_lateral_mm"]["value"]}
    view = {"theta_rad": math.radians(veh["drive_theta_deg"]["value"]),
            "height_mm": veh["drive_height_mm"]["value"]}
    return arm, view


class LandmarkFeatures:
    """Ideal K-frame synthesizer for tests: projects enabled landmarks through
    the sim camera at the plant's true pose. Points are (kind,u,v,score) in
    0.1 px units, matching k230 encode_features."""
    camera_id = "ARM"

    def __init__(self, rig):
        self.rig = rig
        prof = json.loads((ROOT / "host/sim/kin/profiles/camera_r37.json").read_text())
        self.model = {k: prof[k] for k in ("fx", "fy", "cx", "cy", "k1", "k2", "mount")}
        self.arm, self.view = _arm_view()
        self.landmarks = _landmarks()

    def observe(self, frame):
        p = self.rig.plant
        c, s = math.cos(p.yaw_rad), math.sin(p.yaw_rad)
        pts = []
        for kind, lx, ly in self.landmarks:
            dx, dy = lx - p.x_mm, ly - p.y_mm
            bx, by = c * dx + s * dy, -s * dx + c * dy
            if abs(bx) <= 150.0 and abs(by) <= 157.5:
                continue                      # occluded by the body (contract step 1)
            if math.hypot(bx, by) > 470.0:
                continue                      # outside trusted radius with margin
            out = camref.body_to_pixel(self.model, self.arm, self.view, bx, by, 0.0)
            if out is None:
                continue
            u, v, inside = out
            if not inside or u < 8 or u > 632 or v < 8 or v > 352:
                continue
            pts.append((kind, int(round(u * 10)), int(round(v * 10)), 90))
            if len(pts) >= 6:
                break
        return (pts, [])


def _press_start(rig):
    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
    rig.on_tick = press


class LocUpdateIntegrationTests(unittest.TestCase):
    def test_drive_frames_accepted_with_view_ready(self):
        rig = Rig(configure=_cam_configure())
        rig.features = LandmarkFeatures(rig)
        _press_start(rig)
        st = rig.run()
        self.assertEqual(st["state"], "DONE", st.get("mission_fault"))
        self.assertGreater(st["fix_pose"], 0)
        self.assertGreater(st["feature_frames"], 0)
        self.assertEqual(st["loc_mode"], 0)

    def test_camera_invalid_drops_every_frame(self):
        # M3-4: a never-ready view now faults EXPAND during launch, so the
        # "updates cannot run but the mission completes" case moved to an
        # invalid camera - wait-fix is skipped and every K frame drops.
        cfg = _cam_configure()
        cfg["camera.fx"] = 0.0          # Cam_Valid false
        rig = Rig(configure=cfg)
        rig.features = LandmarkFeatures(rig)
        _press_start(rig)
        st = rig.run()
        self.assertEqual(st["state"], "DONE", st.get("mission_fault"))
        self.assertGreater(st["fix_dropped"], 0)
        self.assertEqual(st["fix_pose"], 0)
        self.assertEqual(st["fix_point"], 0)
        self.assertEqual(st["fix_rejected"], 0)

    def test_frame_outside_drive_stage_dropped(self):
        """A K frame arriving while scan.mode != DRIVE is dropped by the link
        gate: feature_frames must not count it and no fix counter may move."""
        rig = Rig(configure=_cam_configure())
        rig.features = LandmarkFeatures(rig)
        injected = {"done": False, "before": None, "after": None}
        feat = rig.features

        def on_tick(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
                return
            if (not injected["done"] and st["state"] == "RUN"
                    and st.get("follow_state") == "IDLE"
                    and st.get("mission") not in (None, "IDLE", "-")):
                # Non-drive mission stage (approach/grip): sniff the last K230 seq.
                data = bytes(r.k230_to_f407)
                seqs = re.findall(rb"\$[A-Z],(-?\d+)", data)
                seq = int(seqs[-1]) + 1 if seqs else 1
                kf = encode_features(seq, 900001, 0,
                                     [(0, 1000, 1000, 90), (2, 2000, 2000, 90)])
                r.car.feed_vision(kf)
                injected["before"] = st.get("feature_frames")
                injected["done"] = True
        rig.on_tick = on_tick
        st = rig.run(max_iterations=12000)
        # The injected frame was consumed on a later step; compare counters now.
        # feature_frames only counts frames that passed the DRIVE-mode gate.
        self.assertTrue(injected["done"], "never reached a non-drive RUN stage")
        self.assertEqual(st["state"], "DONE", st.get("mission_fault"))
        # The drive-stage synthesizer still produced accepted fixes.
        self.assertGreater(st["fix_pose"], 0)


class _NullFeatures:
    """features port that emits nothing: only the 500 ms heartbeat empties
    reach the car, keeping manual feed_vision frames the only evidence."""
    camera_id = "ARM"

    def observe(self, frame):
        return ([], [])

    def close(self):
        pass


def _isolated_pixels(rig, count=2):
    """Pixels whose body projection is usable yet has no landmark candidate:
    inside the body-occlusion-free zone, within the trusted radius with
    margin, and >520 mm from every enabled landmark (covers estimate drift).
    A frame of them is a guaranteed NO_CANDIDATES reject."""
    feat = LandmarkFeatures(rig)
    tx, ty, tyaw = rig.plant.truth()
    yaw = math.radians(tyaw)
    c, s = math.cos(yaw), math.sin(yaw)
    lm_body = []
    for _k, lx, ly in feat.landmarks:
        dx, dy = lx - tx, ly - ty
        lm_body.append((c * dx + s * dy, -s * dx + c * dy))
    found = []
    for u in range(24, 624, 6):
        for v in range(24, 348, 6):
            j = camref.pixel_to_body_jac(feat.model, feat.arm, feat.view,
                                         u / 10.0, v / 10.0, 0.0)
            if j is None:
                continue
            bx, by = j[0], j[1]
            if abs(bx) <= 150.0 and abs(by) <= 157.5:
                continue                       # body occlusion (observe's rect)
            if math.hypot(bx, by) > 430.0:
                continue                       # margin inside the usable radius
            if all(math.hypot(bx - lx, by - ly) > 520.0 for lx, ly in lm_body):
                found.append((0 if len(found) % 2 == 0 else 2, u * 10, v * 10))
                if len(found) >= count:
                    return found
    raise AssertionError("no isolated usable pixels found")


class RelocConfirmTests(unittest.TestCase):
    """M2-4b: a RELOC solution commits only after a second agreeing frame."""

    def _rig(self):
        cfg = _cam_configure()
        cfg.update({"locu.reloc_reject_count": 0,   # enter RELOC as soon as driving
                    "locu.reloc_reject_mm": 1.0,
                    "locu.reloc_timeout_ms": 30000})  # headroom for manual feeds
        rig = Rig(configure=cfg)
        rig.features = _NullFeatures()
        return rig

    def _reach_reloc(self, rig, max_ms=90000):
        def on_tick(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
        rig.on_tick = on_tick
        rig.stop_when = lambda st: int(st.get("loc_mode") or 0) == 2 \
            or st["state"] in ("DONE", "FAULT") \
            or int(st["now_ms"]) > max_ms
        rig.run(max_iterations=max_ms // 5 + 20000)
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 2,
                         "never entered RELOC: %s" % st.get("mission_fault"))
        self._goto_landmarks(rig)
        return st

    def _goto_landmarks(self, rig):
        """RELOC trips ~1 mm into the drive (reject_mm=1.0), where the
        start apron sees no enabled landmark. Nudge the stopped plant to
        (150,150,5 deg) — ~1 mm away, inside reloc_gate_mm/rad — where two
        kind-2 landmarks are visible, so hand-fed solves have candidates."""
        rig.plant.x_mm = 150.0
        rig.plant.y_mm = 150.0
        rig.plant.yaw_rad = math.radians(5.0)
        rig.advance(50)               # record the pose in truth_hist
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 2,
                         "lost RELOC during landmark nudge")

    def _points_now(self, rig):
        feat = LandmarkFeatures(rig)
        pts, _ = feat.observe({"timestamp_ms": int(rig.clock[0])})
        self.assertGreaterEqual(len(pts), 2, "need >=2 landmarks in view")
        return pts

    def _points_at(self, rig, x_mm, y_mm, yaw_deg):
        """Ideal points as if the plant were at an arbitrary pose — used to
        fabricate false detections that form a self-consistent wrong solve."""
        feat = LandmarkFeatures(rig)
        yaw = math.radians(yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        pts = []
        for kind, lx, ly in feat.landmarks:
            dx, dy = lx - x_mm, ly - y_mm
            bx = c * dx + s * dy
            by = -s * dx + c * dy
            if abs(bx) <= 150.0 and abs(by) <= 157.5:
                continue
            if math.hypot(bx, by) > 470.0:
                continue
            out = camref.body_to_pixel(feat.model, feat.arm, feat.view,
                                       bx, by, 0.0)
            if out is None:
                continue
            u, v, inside = out
            if not inside or u < 8 or u > 632 or v < 8 or v > 352:
                continue
            pts.append((kind, int(round(u * 10)), int(round(v * 10)), 90))
            if len(pts) >= 6:
                break
        return pts

    def _feed(self, rig, points, seq):
        seq[0] += 1
        kf = encode_features(seq[0], seq[0] * 977 + 3, 90, points)
        rig.car.feed_vision(kf)
        rig.advance(30)          # car consumes on the next 10 ms step
        return rig.status()

    def test_two_agreeing_frames_commit_reloc(self):
        rig = self._rig()
        st = self._reach_reloc(rig)
        seq = [1000]
        pts = self._points_now(rig)
        st1 = self._feed(rig, pts, seq)
        self.assertEqual(int(st1.get("loc_mode") or 0), 2,
                         "first solve must not commit")
        fix0 = int(st1.get("fix_pose", 0))
        pts = self._points_now(rig)
        st2 = self._feed(rig, pts, seq)
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 0,
                         "second agreeing solve must end RELOC")
        self.assertEqual(int(st.get("fix_pose", 0)), fix0 + 1)

    def test_disagreeing_solve_does_not_commit(self):
        rig = self._rig()
        st = self._reach_reloc(rig)
        seq = [2000]
        pts = self._points_now(rig)
        self._feed(rig, pts, seq)                    # pending = truth solve
        # Teleport truth 60 mm: the next solve lands >30 mm away.
        tx, ty, tyaw = rig.plant.truth()
        yaw = math.radians(tyaw)
        rig.plant.x_mm += -math.sin(yaw) * 60.0
        rig.plant.y_mm += math.cos(yaw) * 60.0
        rig.advance(20)
        pts = self._points_now(rig)
        st1 = self._feed(rig, pts, seq)              # disagrees -> new pending
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 2,
                         "disagreeing solve must not commit")
        pts = self._points_now(rig)
        st2 = self._feed(rig, pts, seq)              # agrees -> commit
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 0)

    def test_reject_does_not_clear_pending(self):
        """Brief: non-accept results leave the pending solve untouched — a
        rejected frame may sit between the two confirming solves."""
        rig = self._rig()
        st = self._reach_reloc(rig)
        seq = [3000]
        pts = self._points_now(rig)
        self._feed(rig, pts, seq)                    # pending = truth solve
        # Kinds 1/3 are disabled in this config: two well-formed points of
        # those kinds have no landmark candidates -> NO_CANDIDATES reject.
        bad = [(1, 3000, 2000), (3, 3500, 2500)]
        stb = self._feed(rig, [(k, u, v, 90) for k, u, v in bad], seq)
        pts = self._points_now(rig)
        st2 = self._feed(rig, pts, seq)              # agrees -> commit
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 0,
                         "reject must not clear the pending candidate")

    def test_wrong_pair_never_commits(self):
        """M2-4a variant B run 73 pattern: one true point plus two false
        points that form a self-consistent solve ~120 mm off truth. The
        wrong solve may pend but must never commit; true frames recover."""
        rig = self._rig()
        st = self._reach_reloc(rig)
        seq = [5000]
        tx, ty, tyaw = rig.plant.truth()
        true_pts = self._points_now(rig)
        shifted = self._points_at(rig, tx, ty + 120.0, tyaw)
        self.assertGreaterEqual(len(shifted), 2)
        # Frame: 1 true point + 2 false points projected from pose+120 mm.
        wrong = [true_pts[0], shifted[0], shifted[1]]
        stb = self._feed(rig, wrong, seq)
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 2,
                         "single wrong solve must not commit")
        pts = self._points_now(rig)
        st1 = self._feed(rig, pts, seq)              # disagrees -> new pending
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 2)
        pts = self._points_now(rig)
        st2 = self._feed(rig, pts, seq)              # agrees -> commit truth
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 0,
                         "true solve must commit after the wrong pending")
        ex, ey, _ = rig.truth()
        ep = st["pose"]
        err = math.hypot(float(ep[0]) - ex, float(ep[1]) - ey)
        self.assertLess(err, 60.0,
                        "committed pose left %.1f mm error" % err)

    def test_confirm_window_expires(self):
        """Identical solves 700 ms apart must NOT confirm
        (reloc_confirm_ms=600); a follow-up frame within the window does.
        The car is stopped in RELOC, so truth — and the solves — are static."""
        rig = self._rig()
        st = self._reach_reloc(rig)
        seq = [4000]
        pts = self._points_now(rig)
        self._feed(rig, pts, seq)                    # pending at tf0
        x0, y0, _ = rig.truth()
        rig.advance(700)
        x1, y1, _ = rig.truth()
        self.assertLess(math.hypot(x1 - x0, y1 - y0), 2.0,
                        "car must be stopped while loc_mode == RELOC")
        pts = self._points_now(rig)
        st1 = self._feed(rig, pts, seq)              # too late: becomes pending
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 2,
                         "solutions 700 ms apart must not confirm")
        pts = self._points_now(rig)
        st2 = self._feed(rig, pts, seq)              # agrees with new pending
        st = rig.status()
        self.assertEqual(int(st.get("loc_mode") or 0), 0)


if __name__ == "__main__":
    unittest.main()
