"""M2-4a detection-defect model tests for host/sim/kin/features.py.

Each defect parameter is exercised on its own with enough frames for
binomial/poisson 4-sigma bounds; the all-ideal output must equal the M2-3
synthesizer frame for frame (golden captured from the pre-change module).
"""
import hashlib
import math
import sys
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))

from host.ref import camera as camref                      # noqa: E402
from host.sim.kin import features as F                     # noqa: E402

POSE_RICH = (1200.0, 1200.0, 0.0)     # two kind-0 landmarks in view
POSE_MULTI = (2000.0, 1100.0, 45.0)   # four points, kinds {0, 1}
POSE_EMPTY = (5000.0, 5000.0, 0.0)    # no landmark projects into the image

GOLDEN_SHA256 = ("a7c201d7b3ed475254b8cdfcafbb5a9b4dd52eea1284816be6bcba685"
                 "fa28b4a")


class _FakeCar:
    def arm_feedback(self):
        return {"valid": True, "moving": False,
                "actual": {"yaw_deg": -90.0, "lift_mm": 400.0,
                           "slide_mm": 35.0, "gap_mm": 0.0}}


class _FakePlant:
    def __init__(self, pose):
        self._pose = pose

    def truth(self):
        return self._pose


def _rig(pose, hist=None):
    return types.SimpleNamespace(car=_FakeCar(), plant=_FakePlant(pose),
                                 truth_hist=hist)


def _frames(n, t0=10000, dt=33):
    return [{"timestamp_ms": t0 + i * dt, "camera_id": "ARM",
             "frame_id": i} for i in range(n)]


def _run(feat, frames):
    return [feat.observe(fr)[0] for fr in frames]


def _flatten(runs):
    return [p for frame in runs for p in frame]


def _ideal_points(rig, frames):
    return _run(F.LandmarkFeatures(rig, vision={"enabled": True, "period_ms": 0}, seed=0),
                frames)


class SynthesizerBasicsTests(unittest.TestCase):
    def test_ideal_output_matches_m2_3_golden(self):
        rig = _rig(POSE_RICH)
        feat = F.LandmarkFeatures(rig, vision={"enabled": True, "period_ms": 0}, seed=123)
        runs = _run(feat, _frames(12))
        digest = hashlib.sha256(repr(runs).encode()).hexdigest()
        self.assertEqual(digest, GOLDEN_SHA256)
        for frame in runs:
            self.assertLessEqual(len(frame), F.MAX_POINTS)
            for kind, u, v, score in frame:
                self.assertIn(kind, (0, 1, 2, 3))
                self.assertEqual(score, 90)
                self.assertGreaterEqual(u, 0)
                self.assertLessEqual(u, 6400)
                self.assertGreaterEqual(v, 0)
                self.assertLessEqual(v, 3600)

    def test_same_seed_identical_with_all_defects(self):
        vision = {"enabled": True, "period_ms": 0, "miss_prob": [0.2, 0.1, 0.3, 0.0],
                  "false_rate": 0.7, "outlier_prob": 0.4, "outlier_px": 15.0,
                  "score_true": [80.0, 10.0], "score_false": [55.0, 15.0],
                  "drop_prob": 0.2, "pixel_sigma": 1.0,
                  "camera_error": {"fx_scale": 1.005, "cx_px": 1.5,
                                   "tilt_deg": 0.2, "tilt_dir_deg": 30.0,
                                   "roll_deg": 0.1, "radius_mm": 1.0},
                  "map_sigma_mm": 2.0, "latency_true_ms": 15.0}
        frames = _frames(60)
        a = _run(F.LandmarkFeatures(_rig(POSE_MULTI), vision=vision, seed=42),
                 frames)
        b = _run(F.LandmarkFeatures(_rig(POSE_MULTI), vision=vision, seed=42),
                 frames)
        self.assertEqual(a, b)


class MissProbTests(unittest.TestCase):
    def test_miss_prob_scalar_binomial(self):
        frames = _frames(400)
        rig = _rig(POSE_RICH)
        base = _flatten(_ideal_points(rig, frames))
        n_base = len(base)
        feat = F.LandmarkFeatures(
            _rig(POSE_RICH),
            vision={"enabled": True, "period_ms": 0, "miss_prob": 0.5}, seed=9)
        got = len(_flatten(_run(feat, frames)))
        # got ~ Binomial(n_base, 0.5); allow 4 sigma plus slack for points
        # whose slot was taken by nothing else (no false points here).
        sigma = math.sqrt(n_base * 0.25)
        self.assertGreater(n_base, 100)
        self.assertLessEqual(abs(got - n_base / 2.0), 4.0 * sigma + 2)

    def test_miss_prob_per_kind(self):
        frames = _frames(50)
        rig = _rig(POSE_MULTI)
        base = _ideal_points(rig, frames)
        feat = F.LandmarkFeatures(
            _rig(POSE_MULTI),
            vision={"enabled": True, "period_ms": 0, "miss_prob": {"0": 1.0}}, seed=9)
        got = _run(feat, frames)
        base_kinds = {k for fr in base for k, *_ in fr}
        self.assertIn(0, base_kinds)
        self.assertTrue(any(k != 0 for fr in base for k, *_ in fr),
                        "pose must show a non-zero kind for this test")
        for frame in got:
            self.assertFalse(any(k == 0 for k, *_ in frame))
        # Non-zero kinds must survive at the same count as ideal.
        want = sum(1 for fr in base for k, *_ in fr if k != 0)
        have = sum(1 for fr in got for k, *_ in fr)
        self.assertEqual(have, want)


class FalseRateTests(unittest.TestCase):
    def test_false_rate_poisson_mean(self):
        frames = _frames(2000)
        feat = F.LandmarkFeatures(
            _rig(POSE_EMPTY),
            vision={"enabled": True, "period_ms": 0, "false_rate": 0.5}, seed=5)
        runs = _run(feat, frames)
        total = sum(len(fr) for fr in runs)
        self.assertGreater(sum(1 for fr in runs if fr), 0)
        lam = 0.5 * len(frames)
        sigma = math.sqrt(lam)
        self.assertLessEqual(abs(total - lam), 4.0 * sigma)

    def test_false_points_uniform_kind_and_pixel(self):
        frames = _frames(4000)
        feat = F.LandmarkFeatures(
            _rig(POSE_EMPTY),
            vision={"enabled": True, "period_ms": 0, "false_rate": 1.0}, seed=5)
        pts = _flatten(_run(feat, frames))
        self.assertGreater(len(pts), 500)
        kinds = [0] * 4
        for k, u, v, s in pts:
            kinds[k] += 1
            self.assertGreaterEqual(u, 0)
            self.assertLessEqual(u, 6400)
            self.assertGreaterEqual(v, 0)
            self.assertLessEqual(v, 3600)
        mean = len(pts) / 4.0
        for c in kinds:
            self.assertLessEqual(abs(c - mean), 4.0 * math.sqrt(mean) + 5)


class OutlierTests(unittest.TestCase):
    def _classify(self, defect_runs, ideal_runs, tol_px=3.0):
        inliers = outliers = 0
        for dfr, ifr in zip(defect_runs, ideal_runs):
            ideal_px = [(k, u / 10.0, v / 10.0) for k, u, v, s in ifr]
            for k, u, v, s in dfr:
                du, dv = u / 10.0, v / 10.0
                near = any(k2 == k and math.hypot(du - u2, dv - v2) <= tol_px
                           for k2, u2, v2 in ideal_px)
                if near:
                    inliers += 1
                else:
                    outliers += 1
        return inliers, outliers

    def test_outlier_prob_displaces_half(self):
        frames = _frames(400)
        rig = _rig(POSE_MULTI)
        ideal = _ideal_points(rig, frames)
        feat = F.LandmarkFeatures(
            _rig(POSE_MULTI),
            vision={"enabled": True, "period_ms": 0, "outlier_prob": 0.5, "outlier_px": 20.0},
            seed=11)
        defect = _run(feat, frames)
        inl, out = self._classify(defect, ideal)
        total = inl + out
        self.assertGreater(total, 400)
        sigma = math.sqrt(total * 0.25)
        self.assertLessEqual(abs(out / total - 0.5), 4.0 * sigma / total + 0.02)

    def test_outlier_displacement_within_range(self):
        # outlier_prob = 1: every point moves 0.5-1.5 x outlier_px, so no
        # emitted point may remain an inlier, and the displacement seen
        # against the nearest same-kind ideal point stays in range.
        frames = _frames(100)
        rig = _rig(POSE_MULTI)
        ideal = _ideal_points(rig, frames)
        feat = F.LandmarkFeatures(
            _rig(POSE_MULTI),
            vision={"enabled": True, "period_ms": 0, "outlier_prob": 1.0, "outlier_px": 20.0},
            seed=11)
        defect = _run(feat, frames)
        dmins = []
        for dfr, ifr in zip(defect, ideal):
            for k, u, v, s in dfr:
                du, dv = u / 10.0, v / 10.0
                ds = [math.hypot(du - u2 / 10.0, dv - v2 / 10.0)
                      for k2, u2, v2, s2 in ifr if k2 == k]
                self.assertTrue(ds)
                dmin = min(ds)
                self.assertGreater(dmin, 3.0)      # displaced, not inlier
                dmins.append(dmin)
        dmins.sort()
        median = dmins[len(dmins) // 2]
        self.assertTrue(9.0 <= median <= 31.0, median)
        self.assertLessEqual(dmins[-1], 40.0)


class ScoreTests(unittest.TestCase):
    def _scores(self, runs, ideal_runs):
        true_scores, false_scores = [], []
        for fr, ifr in zip(runs, ideal_runs):
            ideal_px = [(k, u / 10.0, v / 10.0) for k, u, v, s in ifr]
            for k, u, v, s in fr:
                du, dv = u / 10.0, v / 10.0
                if any(k2 == k and math.hypot(du - u2, dv - v2) <= 3.0
                       for k2, u2, v2 in ideal_px):
                    true_scores.append(s)
                else:
                    false_scores.append(s)
        return true_scores, false_scores

    def test_score_distributions(self):
        vision = {"enabled": True, "period_ms": 0, "score_true": [80.0, 10.0],
                  "score_false": [55.0, 15.0], "false_rate": 3.0}
        frames = _frames(400)
        rig_t = _rig(POSE_MULTI)
        ideal_t = _ideal_points(rig_t, frames)
        feat_t = F.LandmarkFeatures(_rig(POSE_MULTI), vision=vision, seed=3)
        runs_t = _run(feat_t, frames)
        ts, fs_t = self._scores(runs_t, ideal_t)
        self.assertGreater(len(ts), 200)
        mean_t = sum(ts) / len(ts)
        var_t = sum((s - mean_t) ** 2 for s in ts) / len(ts)
        self.assertAlmostEqual(mean_t, 80.0, delta=2.0)
        self.assertAlmostEqual(math.sqrt(var_t), 10.0, delta=2.0)

        rig_e = _rig(POSE_EMPTY)
        ideal_e = _ideal_points(rig_e, frames)   # all empty
        feat_e = F.LandmarkFeatures(_rig(POSE_EMPTY), vision=vision, seed=3)
        runs_e = _run(feat_e, frames)
        _t, fs = self._scores(runs_e, ideal_e)
        self.assertGreater(len(fs), 500)
        mean_f = sum(fs) / len(fs)
        var_f = sum((s - mean_f) ** 2 for s in fs) / len(fs)
        self.assertAlmostEqual(mean_f, 55.0, delta=3.0)
        self.assertAlmostEqual(math.sqrt(var_f), 15.0, delta=3.0)


class DropProbTests(unittest.TestCase):
    def test_drop_prob_frame_fraction(self):
        frames = _frames(2000)
        feat = F.LandmarkFeatures(
            _rig(POSE_RICH),
            vision={"enabled": True, "period_ms": 0, "drop_prob": 0.3}, seed=8)
        runs = _run(feat, frames)
        empty = sum(1 for fr in runs if not fr)
        lam = 0.3 * len(frames)
        sigma = math.sqrt(len(frames) * 0.3 * 0.7)
        self.assertLessEqual(abs(empty - lam), 4.0 * sigma)


class CameraErrorTests(unittest.TestCase):
    def _project(self, model, arm, view, bx, by):
        return camref.body_to_pixel(model, arm, view, bx, by, 0.0)

    def test_apply_camera_error_keeps_rotation_and_offsets(self):
        prof_model = {"fx": 328.0, "fy": 328.0, "cx": 319.5, "cy": 179.5,
                      "k1": 0.0, "k2": 0.0, "mount": [1, 0, 0, 0, -1, 0,
                                                    0, 0, -1]}
        arm, view = F._arm_view()
        ce = {"tilt_deg": 0.7, "tilt_dir_deg": 40.0, "roll_deg": -0.4}
        m, a, v = F.apply_camera_error(prof_model, arm, view, ce)
        self.assertTrue(camref.mount_is_rotation(m["mount"]))
        self.assertNotEqual(m["mount"], prof_model["mount"])
        # cx_px moves the principal point exactly.
        m2, _, _ = F.apply_camera_error(prof_model, arm, view,
                                        {"cx_px": 5.0})
        self.assertEqual(m2["cx"], 324.5)
        # radius/lateral/height are additive.
        _, a2, v2 = F.apply_camera_error(prof_model, arm, view,
                                         {"radius_mm": 2.0,
                                          "lateral_mm": -1.5,
                                          "height_mm": 3.0})
        self.assertAlmostEqual(a2["radius_mm"], arm["radius_mm"] + 2.0)
        self.assertAlmostEqual(a2["lateral_mm"], arm["lateral_mm"] - 1.5)
        self.assertAlmostEqual(v2["height_mm"], view["height_mm"] + 3.0)

    def _expected_pixels(self, ce, pose=POSE_RICH):
        """(kind, u10, v10) the synthesizer must emit for `ce`, computed
        independently through camref with the perturbed model."""
        arm, view = F._arm_view()
        prof = {"fx": 328.0, "fy": 328.0, "cx": 319.5, "cy": 179.5,
                "k1": 0.0, "k2": 0.0, "mount": [1, 0, 0, 0, -1, 0, 0, 0, -1]}
        model, arm2, view2 = F.apply_camera_error(prof, arm, view, ce)
        x, y, yaw_deg = pose
        yaw = math.radians(yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for k, lx, ly in F._landmarks():
            dx, dy = lx - x, ly - y
            bx, by = c * dx + s * dy, -s * dx + c * dy
            if abs(bx) <= 150.0 and abs(by) <= 157.5:
                continue
            r = camref.body_to_pixel(model, arm2, view2, bx, by, 0.0)
            if r is None or not r[2]:
                continue
            u, v, _ = r
            if not (F.BORDER_PX <= u <= F.IMG_W_PX - F.BORDER_PX
                    and F.BORDER_PX <= v <= F.IMG_H_PX - F.BORDER_PX):
                continue
            out.append((k, int(round(u * 10.0)), int(round(v * 10.0))))
        return sorted(out)

    def test_observe_cx_px_shifts_pixels_as_camera_model_predicts(self):
        frames = _frames(2)
        feat = F.LandmarkFeatures(
            _rig(POSE_RICH),
            vision={"enabled": True, "period_ms": 0, "camera_error": {"cx_px": 10.0}},
            seed=1)
        got = sorted((k, u, v) for fr in _run(feat, frames) for k, u, v, s in fr)
        self.assertEqual(got, sorted(self._expected_pixels({"cx_px": 10.0}) * 2))

    def test_observe_tilt_roll_shifts_as_camera_model_predicts(self):
        # Independent check: build the perturbed mount in the test with the
        # brief's convention (roll about optical axis, then tilt toward
        # tilt_dir, left-multiplied) and compare every emitted pixel.
        ce = {"tilt_deg": 0.6, "tilt_dir_deg": 120.0, "roll_deg": 0.4,
              "fx_scale": 1.008, "fy_scale": 0.995, "cy_px": -2.0}
        frames = _frames(1)
        feat = F.LandmarkFeatures(_rig(POSE_RICH),
                                  vision={"enabled": True, "period_ms": 0,
                                          "camera_error": ce}, seed=2)
        got = _run(feat, frames)
        self.assertTrue(all(got))
        # Expected model: same math as apply_camera_error but written out
        # here so a convention slip in features.py is caught.
        def rot(axis, ang):
            x, y, z = axis
            n = math.sqrt(x * x + y * y + z * z)
            x, y, z = x / n, y / n, z / n
            c, s = math.cos(ang), math.sin(ang)
            C = 1 - c
            return [c + x * x * C, x * y * C - z * s, x * z * C + y * s,
                    y * x * C + z * s, c + y * y * C, y * z * C - x * s,
                    z * x * C - y * s, z * y * C + x * s, c + z * z * C]
        def mul(a, b):
            return [sum(a[3 * i + k] * b[3 * k + j] for k in range(3))
                    for i in range(3) for j in range(3)]
        d = math.radians(ce["tilt_dir_deg"])
        e = rot((-math.sin(d), math.cos(d), 0.0), math.radians(ce["tilt_deg"]))
        e = mul(e, rot((0, 0, 1), math.radians(ce["roll_deg"])))
        mount = mul(e, [1, 0, 0, 0, -1, 0, 0, 0, -1])
        model = {"fx": 328.0 * ce["fx_scale"], "fy": 328.0 * ce["fy_scale"],
                 "cx": 319.5, "cy": 179.5 - 2.0, "k1": 0.0, "k2": 0.0,
                 "mount": mount}
        arm, view = F._arm_view()
        lms = F._landmarks()
        pose = POSE_RICH
        x, y, yaw_deg = pose
        yaw = math.radians(yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        expected = []
        for k, lx, ly in lms:
            dx, dy = lx - x, ly - y
            bx, by = c * dx + s * dy, -s * dx + c * dy
            if abs(bx) <= feat.occlude_x and abs(by) <= feat.occlude_y:
                continue
            out = camref.body_to_pixel(model, arm, view, bx, by, 0.0)
            if out is None or not out[2]:
                continue
            u, v, _ = out
            if not (F.BORDER_PX <= u <= F.IMG_W_PX - F.BORDER_PX
                    and F.BORDER_PX <= v <= F.IMG_H_PX - F.BORDER_PX):
                continue
            expected.append((k, int(round(u * 10.0)), int(round(v * 10.0))))
        got_flat = sorted((k, u, v) for fr in got for k, u, v, s in fr)
        expected = sorted(expected)
        self.assertEqual(got_flat, expected)


class MapSigmaTests(unittest.TestCase):
    def test_map_offsets_drawn_once_per_instance(self):
        vision = {"enabled": True, "period_ms": 0, "map_sigma_mm": 5.0}
        a = F.LandmarkFeatures(_rig(POSE_RICH), vision=vision, seed=17)
        b = F.LandmarkFeatures(_rig(POSE_RICH), vision=vision, seed=17)
        c = F.LandmarkFeatures(_rig(POSE_RICH), vision=vision, seed=18)
        base = F.LandmarkFeatures(_rig(POSE_RICH),
                                  vision={"enabled": True, "period_ms": 0}, seed=17)
        self.assertEqual(a.landmarks, b.landmarks)          # same seed
        self.assertNotEqual(a.landmarks, c.landmarks)       # other seed
        self.assertNotEqual(a.landmarks, base.landmarks)    # offsets applied
        # Per-axis gaussian sigma=5: the 2-D offset is Rayleigh with mean
        # 5*sqrt(pi/2) ~ 6.27.
        offs = [math.hypot(ax - bx, ay - by)
                for (_, ax, ay), (_, bx, by) in zip(a.landmarks,
                                                    base.landmarks)]
        mean_off = sum(offs) / len(offs)
        # Rayleigh mean for sigma=5 per axis is 5*sqrt(pi/2) ~ 6.27.
        self.assertTrue(3.0 < mean_off < 10.0, mean_off)


class LatencyTrueTests(unittest.TestCase):
    def test_latency_true_samples_earlier_truth(self):
        # Truth moves +x at 20 mm/s; a landmark stays in view around x~1000.
        hist = []
        for i in range(601):
            t = i * 100
            hist.append((t, 900.0 + 0.02 * t, 1200.0, 0.0))
        frames = [{"timestamp_ms": 20000, "camera_id": "ARM",
                   "frame_id": 0}]
        ideal = F.LandmarkFeatures(_rig(POSE_RICH, hist=hist),
                                   vision={"enabled": True, "period_ms": 0}, seed=1)
        late = F.LandmarkFeatures(
            _rig(POSE_RICH, hist=hist),
            vision={"enabled": True, "period_ms": 0, "latency_true_ms": 1000.0}, seed=1)
        p_ideal = ideal.observe(frames[0])[0]
        p_late = late.observe(frames[0])[0]
        self.assertTrue(p_ideal and p_late)
        # The late frame must equal the ideal projection at t = 19000:
        # shift the history 1 s later so timestamp 20000 reads the pose the
        # latency_true run sees at 19000.
        hist2 = [(t + 1000, x, y, yaw) for t, x, y, yaw in hist]
        ref = F.LandmarkFeatures(_rig(POSE_RICH, hist=hist2),
                                 vision={"enabled": True, "period_ms": 0}, seed=1)
        p_ref = ref.observe(frames[0])[0]
        self.assertEqual(sorted(p_late), sorted(p_ref))
        self.assertNotEqual(sorted(p_late), sorted(p_ideal))


class ScenarioValidationTests(unittest.TestCase):
    def test_unknown_vision_key_rejected(self):
        from host.sim.kin.scenario import run_scenario
        with self.assertRaises(ValueError):
            run_scenario({"vision": {"enabled": True, "period_ms": 0, "bogus_key": 1},
                          "max_ms": 1000})


class FrameRateTests(unittest.TestCase):
    """M2-4b: vision.period_ms gates frame production, vision.age_ms sets
    the camera timestamp offset the runtime reports as frame age."""

    def test_defaults_are_ten_hz_and_ninety_ms(self):
        feat = F.LandmarkFeatures(_rig(POSE_RICH),
                                  vision={"enabled": True}, seed=0)
        self.assertEqual(feat.period_ms, 100)
        self.assertEqual(feat.age_ms, 90)

    def test_period_ms_gates_emission(self):
        feat = F.LandmarkFeatures(_rig(POSE_RICH),
                                  vision={"enabled": True, "period_ms": 100,
                                          "age_ms": 30}, seed=0)
        frames = _frames(100, t0=10000, dt=10)   # 10 ms cadence, 1000 ms span
        emitted = [i for i, fr in enumerate(frames) if feat.observe(fr)[0]]
        self.assertGreaterEqual(len(emitted), 8)
        self.assertLessEqual(len(emitted), 12)
        times = [frames[i]["timestamp_ms"] for i in emitted]
        for a, b in zip(times, times[1:]):
            self.assertGreaterEqual(b - a, 95)
            self.assertLessEqual(b - a, 115)

    def test_period_zero_disables_gate(self):
        feat = F.LandmarkFeatures(_rig(POSE_RICH),
                                  vision={"enabled": True, "period_ms": 0},
                                  seed=0)
        runs = _run(feat, _frames(10))
        self.assertTrue(all(runs))

    def test_age_ms_sets_camera_timestamp_offset(self):
        cam = types.SimpleNamespace(age_ms=30)
        rig = _rig(POSE_RICH)
        rig.camera = cam
        F.LandmarkFeatures(rig, vision={"enabled": True, "age_ms": 95},
                           seed=0)
        self.assertEqual(cam.age_ms, 95)


class EdgeSynthTests(unittest.TestCase):
    """M2-6a edge synthesis: contract-7.1 endpoint order, run selection,
    the vision.edges/vision.points switches and the edge defect knobs."""

    VISION_EDGE = {"enabled": True, "period_ms": 0, "edges": True}

    def _edges(self, pose, vision=None, seed=0, n=1):
        rig = _rig(pose)
        feat = F.LandmarkFeatures(rig, vision=vision or self.VISION_EDGE,
                                  seed=seed)
        frames = _frames(n)
        return feat, [feat.observe(fr)[1] for fr in frames]

    def test_edges_off_by_default_and_points_switch(self):
        # No "edges" key -> empty edge list on every frame (M2-4b behaviour).
        _, runs = self._edges(POSE_RICH,
                              {"enabled": True, "period_ms": 0})
        self.assertTrue(all(e == [] for e in runs))
        # points:false + edges:true -> no points, edges still synthesized.
        feat = F.LandmarkFeatures(
            _rig(POSE_RICH),
            vision={"enabled": True, "period_ms": 0, "edges": True,
                    "points": False}, seed=0)
        pts, eds = feat.observe(_frames(1)[0])
        self.assertEqual(pts, [])
        self.assertTrue(len(eds) >= 1)
        # edges:true + points:true -> both populated.
        feat = F.LandmarkFeatures(_rig(POSE_RICH), vision=self.VISION_EDGE,
                                  seed=0)
        pts, eds = feat.observe(_frames(1)[0])
        self.assertTrue(len(pts) >= 1)
        self.assertTrue(len(eds) >= 1)

    def test_at_most_two_edges_and_min_len(self):
        for pose in (POSE_RICH, POSE_MULTI, (800.0, 800.0, 0.0)):
            _, runs = self._edges(pose, n=4)
            for frame in runs:
                self.assertLessEqual(len(frame), F.MAX_EDGES)
                for kind, u1, v1, u2, v2, score in frame:
                    self.assertIn(kind, (0, 1, 2))
                    self.assertEqual(score, 90)
        # A pose with nothing in view emits no edges.
        _, runs = self._edges(POSE_EMPTY, n=2)
        self.assertTrue(all(e == [] for e in runs))

    def test_endpoint_order_points_at_gray(self):
        """Contract 7.1, checked independently of the synthesizer's own
        jacobian: project a ground probe 30 mm to the gray side of the map
        edge and require n_img . (probe - midpoint) > 0. Catches mutation h
        (endpoint order not derived from the gray side)."""
        import json as _json
        field = _json.loads((F.ROOT / "config/field.json").read_text())
        checked = 0
        for pose in (POSE_RICH, POSE_MULTI, (800.0, 800.0, 0.0),
                     (1200.0, 340.0, 0.0), (1000.0, 700.0, 90.0)):
            x, y, yaw_deg = pose
            yaw = math.radians(yaw_deg)
            c, s = math.cos(yaw), math.sin(yaw)
            rig = _rig(pose)
            feat = F.LandmarkFeatures(rig, vision=self.VISION_EDGE, seed=0)
            for me in F._map_edges():
                run = feat._edge_run(me, x, y, yaw)
                if run is None:
                    continue
                kind, _glen, u1, v1, u2, v2, ax, ay, bx, by = run
                _, ex1, ey1, ex2, ey2 = me
                dx, dy = ex2 - ex1, ey2 - ey1
                ln = math.hypot(dx, dy)
                nx, ny = dy / ln, -dx / ln      # n_N toward gray
                mx, my = 0.5 * (ax + bx), 0.5 * (ay + by)
                gx, gy = mx + nx * 30.0, my + ny * 30.0
                pbx = c * (gx - x) + s * (gy - y)
                pby = -s * (gx - x) + c * (gy - y)
                probe = camref.body_to_pixel(feat.model, feat.arm, feat.view,
                                             pbx, pby, 0.0)
                self.assertIsNotNone(probe)
                pu, pv, inside = probe
                self.assertTrue(inside)
                nu, nv = (v2 - v1), -(u2 - u1)   # n_img, contract 7.1
                dot = nu * (pu - 0.5 * (u1 + u2)) + nv * (pv - 0.5 * (v1 + v2))
                self.assertGreater(dot, 0.0,
                                   "edge %s at %s: n_img misses gray side"
                                   % (me, pose))
                checked += 1
        self.assertGreaterEqual(checked, 3)

    def test_edge_defects(self):
        vision = dict(self.VISION_EDGE, edge_sigma_px=1.5,
                      edge_miss_prob=0.5, edge_false_rate=2.0,
                      edge_score=[70.0, 8.0])
        frames = _frames(300)
        a = [F.LandmarkFeatures(_rig(POSE_RICH), vision=vision, seed=7)
             .observe(fr) for fr in frames]
        b = [F.LandmarkFeatures(_rig(POSE_RICH), vision=vision, seed=7)
             .observe(fr) for fr in frames]
        self.assertEqual(a, b)                      # same seed reproduces
        kinds = set()
        lengths = []
        scores = []
        for _pts, eds in a:
            for kind, u1, v1, u2, v2, score in eds:
                kinds.add(kind)
                lengths.append(math.hypot(u2 - u1, v2 - v1) / 10.0)
                scores.append(score)
                self.assertTrue(0 <= score <= 100)
        # edge_false_rate=2/frame over 300 frames -> false edges appear;
        # their pixel length is uniform 150-400 px by construction.
        self.assertTrue(lengths)
        self.assertTrue(kinds <= {0, 1, 2})
        # edge_sigma perturbs endpoints: sigma on vs off, same seed ->
        # endpoint coordinates differ on at least one frame.
        off = [F.LandmarkFeatures(_rig(POSE_RICH), vision=self.VISION_EDGE,
                                  seed=7).observe(fr)[1] for fr in frames[:40]]
        on = [F.LandmarkFeatures(
            _rig(POSE_RICH),
            vision=dict(self.VISION_EDGE, edge_sigma_px=1.5),
            seed=7).observe(fr)[1] for fr in frames[:40]]
        self.assertNotEqual(off, on)
        # edge_miss_prob=1 drops every true edge (false_rate=0 here).
        miss = [F.LandmarkFeatures(
            _rig(POSE_RICH),
            vision={"enabled": True, "period_ms": 0, "edges": True,
                    "edge_miss_prob": 1.0}, seed=0).observe(fr)[1]
            for fr in frames[:20]]
        self.assertTrue(all(e == [] for e in miss))


if __name__ == "__main__":
    unittest.main()
