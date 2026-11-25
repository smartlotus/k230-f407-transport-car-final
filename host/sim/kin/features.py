"""Ideal K-frame synthesizer for the kin rig (M2-3) with configurable
detection defects (M2-4a).

Projects every field landmark through the simulated arm camera
(host/sim/kin/profiles/camera_r37.json + config/vehicle.json arm geometry)
at the plant's TRUE pose interpolated to the frame timestamp, and emits
(kind, u, v, score) points in the K230 wire format (0.1 px units).

Timing: _Camera.get_frame stamps timestamp_ms = clock - age_ms (default 30,
scenario ``vision.age_ms`` overrides it, M2-4b) and the runtime sends
age_ms = now - timestamp_ms. The car consumes the frame on the first
10 ms tick after the write, so received_ms = T + 10 for a frame produced
at clock T and

    t_f = received_ms - age_ms - latency_ms
        = (T + 10) - age_ms - latency_ms
        = timestamp_ms + 10 - latency_ms.

SIM_LATENCY_MS = 10 makes t_f equal the capture instant (timestamp_ms), the
same truth the synthesizer projects. A timing regression test pins this.

``vision.period_ms`` (default 100, M2-4b) gates frame production inside
observe(): off-period calls return an empty table, matching the real
K230's ~10 Hz detection rate instead of the runtime's ~50 Hz loop rate.
``vision.age_ms`` (default 90) makes the reported frame age match the
real pipeline (~100 ms) instead of the nominal 30 ms.

latency_true_ms (M2-4a) shifts the truth sample earlier: the emitted pixels
correspond to the scene at timestamp_ms - latency_true_ms while the core
still computes t_f from vision.latency_ms. The zero-error configuration is
therefore locu.latency_ms = SIM_LATENCY_MS + latency_true_ms; the
calibration error is vision.latency_ms - (SIM_LATENCY_MS + latency_true_ms).

Detection defects are all driven by the scenario ``vision`` mapping and
default to the ideal M2-3 behaviour (same seed, frame-identical output):

- pixel_sigma: gaussian pixel noise 1-sigma (per axis).
- miss_prob: per-frame miss probability per visible landmark; scalar or
  per-kind [k0, k1, k2, k3] / {"0": p, ...}.
- false_rate: Poisson mean of false points per frame; pixel uniform in the
  image, kind uniform over the four classes.
- outlier_prob / outlier_px: a true point is displaced by a random
  direction and a distance uniform in [0.5, 1.5] * outlier_px.
- score_true / score_false: [mean, sigma] gaussian score distributions,
  clamped to 0-100 and rounded.
- drop_prob: per-frame probability of emitting an empty table.
- camera_error: perturbation of the TRUE camera relative to the configured
  one the core knows: fx_scale, fy_scale, cx_px, cy_px, tilt_deg +
  tilt_dir_deg (image-plane direction), roll_deg (about the optical axis),
  radius_mm, lateral_mm, height_mm. The mount error is
  R_tilt(axis(tilt_dir), tilt) @ R_z(roll) left-multiplied onto the nominal
  mount, so the result stays a rotation.
- map_sigma_mm: per-landmark true-position offset sigma, drawn once per
  synthesizer instance (per scenario round), independent gaussian x/y.
- latency_true_ms: see Timing above.
- edges (M2-6a, default false): synthesize contract-7.1 edge observations
  from field.json map_edges_mm - every 5 mm ground sample projected through
  the arm camera, longest contiguous in-image/unoccluded run of ground
  length >= edge_min_len_mm, endpoint order fixed so the image normal
  (v2-v1, -(u2-u1)) points at the gray side, at most MAX_EDGES per frame.
- points (default true): false disables point synthesis entirely, for the
  edges-only degraded mode.
- edge_sigma_px: gaussian endpoint offset along the image segment normal.
- edge_miss_prob: per-frame miss probability per edge kind (0..2).
- edge_false_rate: Poisson mean of false edges per frame; random position
  and direction, 150-400 px long, kind uniform over the three edge kinds.
- edge_score: [mean, sigma] gaussian score for every emitted edge.

Ordering: candidates are sorted by score descending (ties keep the
nearest-first order), capped at MAX_POINTS - matching the K-frame contract.
With all-ideal parameters the emitted sequence is identical to M2-3.

The synthesizer returns an empty table whenever the simulated arm is not in
the calibrated drive view, mirroring the core's view_pose_ok gate.
"""
import json
import math
import random
from pathlib import Path

from host.ref import camera as camref
from host.tools.gen_config import load as _load_config

ROOT = Path(__file__).resolve().parents[3]
_CONFIG = _load_config()


def _leaf(*path):
    node = _CONFIG
    for key in path:
        node = node[key]
    return node["value"]


SIM_LATENCY_MS = 10

_PROFILE = ROOT / "host/sim/kin/profiles/camera_r37.json"
_FIELD = ROOT / "config/field.json"
_VEHICLE = ROOT / "config/vehicle.json"

# Image is 640x360 (camera_arm.json); keep a 4 px border like the contract's
# usable-point rule of thumb for synthetic detections.
IMG_W_PX, IMG_H_PX = 640.0, 360.0
BORDER_PX = 4.0
MAX_POINTS = 12
MAX_EDGES = 2            # wire limit, protocol MAX_EDGES
N_EDGE_KINDS = 3
EDGE_STEP_MM = 5.0
SCORE = 90
N_KINDS = 4


def vision_configure(latency_ms=SIM_LATENCY_MS):
    """configure keys that give the host core the simulated camera and the
    pipeline latency used by the synthesizer (locu.latency_ms is UNKNOWN on
    the board profile, so the host must set it explicitly)."""
    prof = json.loads(_PROFILE.read_text(encoding="utf-8"))
    cfg = {"camera.fx": prof["fx"], "camera.fy": prof["fy"],
           "camera.cx": prof["cx"], "camera.cy": prof["cy"],
           "camera.k1": prof["k1"], "camera.k2": prof["k2"]}
    for i, v in enumerate(prof["mount"]):
        cfg["camera.mount%d" % i] = v
    cfg["locu.latency_ms"] = int(latency_ms)
    return cfg


def _arm_view():
    veh = json.loads(_VEHICLE.read_text(encoding="utf-8"))["arm"]
    arm = {"pivot_x_mm": veh["pivot_x_mm"]["value"],
           "pivot_y_mm": veh["pivot_y_mm"]["value"],
           "radius_mm": veh["camera_radius_mm"]["value"],
           "lateral_mm": veh["camera_lateral_mm"]["value"]}
    view = {"theta_rad": math.radians(veh["drive_theta_deg"]["value"]),
            "height_mm": veh["drive_height_mm"]["value"]}
    return arm, view


def _landmarks():
    """All field landmarks of every kind: the detector does not know which
    kinds the update enables (that gate lives in Loc_Update)."""
    field = json.loads(_FIELD.read_text(encoding="utf-8"))
    return [(int(k), float(x), float(y))
            for k, x, y in field["landmarks_mm"]["value"]]


def _rot_axis_angle(axis, angle_rad):
    """3x3 rotation matrix (row-major list) for axis-angle."""
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    C = 1.0 - c
    return [
        c + x * x * C, x * y * C - z * s, x * z * C + y * s,
        y * x * C + z * s, c + y * y * C, y * z * C - x * s,
        z * x * C - y * s, z * y * C + x * s, c + z * z * C,
    ]


def _mat_mul(a, b):
    """Row-major 3x3 product a @ b."""
    return [sum(a[3 * i + k] * b[3 * k + j] for k in range(3))
            for i in range(3) for j in range(3)]


def _score(rng, spec):
    mean, sigma = float(spec[0]), float(spec[1])
    if sigma <= 0.0:
        return max(0, min(100, int(round(mean))))
    return max(0, min(100, int(round(rng.gauss(mean, sigma)))))


def _poisson(rng, lam):
    """Knuth poisson draw; only used for small means (false_rate)."""
    if lam <= 0.0:
        return 0
    limit = math.exp(-lam)
    k, p = 0, 1.0
    while True:
        k += 1
        p *= rng.random()
        if p <= limit:
            return k - 1


def _edge_miss_table(value):
    """Normalise edge_miss_prob to [p0, p1, p2] over the three edge kinds."""
    if value is None:
        return [0.0] * N_EDGE_KINDS
    if isinstance(value, dict):
        return [float(value.get(str(k), value.get(k, 0.0)))
                for k in range(N_EDGE_KINDS)]
    if isinstance(value, (list, tuple)):
        if len(value) != N_EDGE_KINDS:
            raise ValueError("edge_miss_prob list needs three per-kind values")
        return [float(v) for v in value]
    return [float(value)] * N_EDGE_KINDS


def _map_edges():
    """All map edges (kind, x1, y1, x2, y2) from field.json; the detector
    reports every kind - the enabled-kind gate lives in Loc_UpdateEdges."""
    field = json.loads(_FIELD.read_text(encoding="utf-8"))
    return [(int(r[0]), float(r[1]), float(r[2]), float(r[3]), float(r[4]))
            for r in field["map_edges_mm"]["value"]]


def _miss_table(value):
    """Normalise miss_prob to [p0, p1, p2, p3]."""
    if value is None:
        return [0.0] * N_KINDS
    if isinstance(value, dict):
        return [float(value.get(str(k), value.get(k, 0.0))) for k in range(N_KINDS)]
    if isinstance(value, (list, tuple)):
        if len(value) != N_KINDS:
            raise ValueError("miss_prob list needs four per-kind values")
        return [float(v) for v in value]
    return [float(value)] * N_KINDS


def apply_camera_error(model, arm, view, ce):
    """Return (model, arm, view) copies perturbed by camera_error `ce`.

    The mount error E = R_tilt @ R_roll is left-multiplied onto the nominal
    mount: roll about the optical axis first, then a tilt whose axis lies in
    the image plane perpendicular to tilt_dir_deg (image direction
    (cos d, sin d) from +u toward +v). E stays a rotation.
    """
    ce = ce or {}
    m = dict(model)
    m["fx"] = float(m["fx"]) * float(ce.get("fx_scale", 1.0))
    m["fy"] = float(m["fy"]) * float(ce.get("fy_scale", 1.0))
    m["cx"] = float(m["cx"]) + float(ce.get("cx_px", 0.0))
    m["cy"] = float(m["cy"]) + float(ce.get("cy_px", 0.0))
    tilt = math.radians(float(ce.get("tilt_deg", 0.0)))
    roll = math.radians(float(ce.get("roll_deg", 0.0)))
    if tilt != 0.0 or roll != 0.0:
        d = math.radians(float(ce.get("tilt_dir_deg", 0.0)))
        axis = (-math.sin(d), math.cos(d), 0.0)
        e = _rot_axis_angle(axis, tilt)
        if roll != 0.0:
            e = _mat_mul(e, _rot_axis_angle((0.0, 0.0, 1.0), roll))
        mount = [float(v) for v in m["mount"]]
        m["mount"] = _mat_mul(e, mount)
    a = dict(arm)
    a["radius_mm"] = float(a["radius_mm"]) + float(ce.get("radius_mm", 0.0))
    a["lateral_mm"] = float(a["lateral_mm"]) + float(ce.get("lateral_mm", 0.0))
    v = dict(view)
    v["height_mm"] = float(v["height_mm"]) + float(ce.get("height_mm", 0.0))
    return m, a, v


class LandmarkFeatures:
    """features port for run_loop: observe(frame) -> (points, edges)."""

    camera_id = "ARM"

    def __init__(self, rig, vision=None, pixel_sigma=None, seed=0,
                 latency_ms=None):
        # `vision` is the scenario vision mapping; the legacy keyword
        # arguments still work for callers that pass them directly.
        vision = dict(vision or {})
        if pixel_sigma is not None:
            vision["pixel_sigma"] = pixel_sigma
        if latency_ms is not None:
            vision["latency_ms"] = latency_ms
        self.rig = rig
        self.pixel_sigma = float(vision.get("pixel_sigma", 0.0))
        self.latency_ms = int(vision.get("latency_ms") or SIM_LATENCY_MS)
        self.latency_true_ms = float(vision.get("latency_true_ms", 0.0))
        self.miss_prob = _miss_table(vision.get("miss_prob"))
        self.false_rate = float(vision.get("false_rate", 0.0))
        self.outlier_prob = float(vision.get("outlier_prob", 0.0))
        self.outlier_px = float(vision.get("outlier_px", 12.0))
        self.score_true = vision.get("score_true", [SCORE, 0.0])
        self.score_false = vision.get("score_false", [SCORE, 0.0])
        self.drop_prob = float(vision.get("drop_prob", 0.0))
        self.rng = random.Random(int(seed))
        self.period_ms = int(vision.get("period_ms", 100))
        self.age_ms = int(vision.get("age_ms", 90))
        cam = getattr(rig, "camera", None)
        if cam is not None:
            cam.age_ms = self.age_ms
        self._next_emit_ms = 0
        prof = json.loads(_PROFILE.read_text(encoding="utf-8"))
        arm, view = _arm_view()
        model = {k: prof[k] for k in ("fx", "fy", "cx", "cy", "k1", "k2", "mount")}
        self.model, self.arm, self.view = apply_camera_error(
            model, arm, view, vision.get("camera_error"))
        map_sigma = float(vision.get("map_sigma_mm", 0.0))
        self.landmarks = []
        for kind, lx, ly in _landmarks():
            if map_sigma > 0.0:
                lx += self.rng.gauss(0.0, map_sigma)
                ly += self.rng.gauss(0.0, map_sigma)
            self.landmarks.append((kind, lx, ly))
        self.occlude_x = float(_leaf("mission", "vision_update", "occlude_half_x_mm"))
        self.occlude_y = float(_leaf("mission", "vision_update", "occlude_half_y_mm"))
        self.view_yaw_tol = float(_leaf("mission", "vision_update", "view_yaw_tol_deg"))
        self.view_lift_tol = float(_leaf("mission", "vision_update", "view_lift_tol_mm"))
        self.drive_yaw_deg = float(_leaf("vehicle", "arm", "drive_theta_deg"))
        self.travel_mm = float(_leaf("vehicle", "arm", "drive_height_mm"))
        self.emit_points = bool(vision.get("points", True))
        self.emit_edges = bool(vision.get("edges", False))
        self.edge_sigma_px = float(vision.get("edge_sigma_px", 0.0))
        self.edge_miss_prob = _edge_miss_table(vision.get("edge_miss_prob"))
        self.edge_false_rate = float(vision.get("edge_false_rate", 0.0))
        self.edge_score = vision.get("edge_score", [SCORE, 0.0])
        self.edge_min_len_mm = float(
            _leaf("mission", "vision_update", "edge_min_len_mm"))
        self.trusted_radius = float(
            _leaf("mission", "vision_update", "trusted_radius_mm"))
        self.map_edges = _map_edges() if self.emit_edges else []
        self._lens = camref.lens_body(self.arm, self.view)
        self._hist = getattr(rig, "truth_hist", None)

    def _truth_at(self, t_ms):
        """True (x_mm, y_mm, yaw_deg) at virtual time t_ms by linear
        interpolation over the rig's truth history."""
        hist = self._hist
        if not hist:
            return self.rig.plant.truth()
        if t_ms <= hist[0][0]:
            return hist[0][1], hist[0][2], hist[0][3]
        if t_ms >= hist[-1][0]:
            return hist[-1][1], hist[-1][2], hist[-1][3]
        # hist is append-only and short; a linear scan from the end is fine.
        # Bracket: hist[i] is the latest sample at or before t_ms, hist[i+1]
        # the first after it (it exists because t_ms < hist[-1][0]).
        for i in range(len(hist) - 1, -1, -1):
            if hist[i][0] <= t_ms:
                t0, x0, y0, yaw0 = hist[i]
                t1, x1, y1, yaw1 = hist[i + 1]
                a = (t_ms - t0) / float(t1 - t0)
                yaw = yaw0 + (yaw1 - yaw0) * a
                # unwrap across the 360 deg plant wrap
                while yaw - yaw0 > 180.0:
                    yaw -= 360.0
                while yaw - yaw0 < -180.0:
                    yaw += 360.0
                return x0 + (x1 - x0) * a, y0 + (y1 - y0) * a, yaw
        return hist[0][1], hist[0][2], hist[0][3]

    def _view_ready(self):
        """Mirror of car.c view_pose_ok against the simulated arm feedback."""
        fb = self.rig.car.arm_feedback()
        if fb is None or not fb.get("valid") or fb.get("moving"):
            return False
        actual = fb["actual"]
        return (abs(actual["yaw_deg"] - self.drive_yaw_deg) <= self.view_yaw_tol and
                abs(actual["lift_mm"] - self.travel_mm) <= self.view_lift_tol)

    def _emit_true(self, frame):
        """Visible landmark candidates as (dist, kind, u, v) pixel tuples."""
        t_content = int(frame["timestamp_ms"]) - int(round(self.latency_true_ms))
        x, y, yaw_deg = self._truth_at(t_content)
        yaw = math.radians(yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        seen = []
        for kind, lx, ly in self.landmarks:
            dx, dy = lx - x, ly - y
            bx = c * dx + s * dy
            by = -s * dx + c * dy
            if abs(bx) <= self.occlude_x and abs(by) <= self.occlude_y:
                continue                      # inside the body occlusion rectangle
            out = camref.body_to_pixel(self.model, self.arm, self.view, bx, by, 0.0)
            if out is None:
                continue
            u, v, inside = out
            if not inside or u < BORDER_PX or u > IMG_W_PX - BORDER_PX \
                    or v < BORDER_PX or v > IMG_H_PX - BORDER_PX:
                continue
            if self.miss_prob[kind] > 0.0 \
                    and self.rng.random() < self.miss_prob[kind]:
                continue                      # per-landmark miss
            if self.outlier_prob > 0.0 and self.rng.random() < self.outlier_prob:
                ang = self.rng.uniform(0.0, 2.0 * math.pi)
                dist = self.rng.uniform(0.5, 1.5) * self.outlier_px
                u += dist * math.cos(ang)
                v += dist * math.sin(ang)
            if self.pixel_sigma > 0.0:
                u += self.rng.gauss(0.0, self.pixel_sigma)
                v += self.rng.gauss(0.0, self.pixel_sigma)
            seen.append((math.hypot(bx, by), kind, u, v))
        return seen

    def _edge_run(self, me, x, y, yaw_rad):
        """Longest contiguous visible run of map edge `me` seen from truth
        (x, y, yaw_rad). Returns (kind, ground_len_mm, u1, v1, u2, v2,
        ax, ay, bx, by): pixel endpoints in contract-7.1 order paired with
        their ground points, or None."""
        kind, ex1, ey1, ex2, ey2 = me
        dx, dy = ex2 - ex1, ey2 - ey1
        length = math.hypot(dx, dy)
        if length <= 0.0:
            return None
        ux, uy = dx / length, dy / length
        nx, ny = uy, -ux                     # n_N toward the gray side
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        # Cheap reject: when the lens is beyond the trusted radius from the
        # whole segment, no 5 mm sample can qualify - skip the projection.
        b1x = c * (ex1 - x) + s * (ey1 - y)
        b1y = -s * (ex1 - x) + c * (ey1 - y)
        b2x = c * (ex2 - x) + s * (ey2 - y)
        b2y = -s * (ex2 - x) + c * (ey2 - y)
        ex_, ey_ = b2x - b1x, b2y - b1y
        ll = ex_ * ex_ + ey_ * ey_
        tt = 0.0 if ll == 0.0 else max(
            0.0, min(1.0, ((self._lens[0] - b1x) * ex_
                           + (self._lens[1] - b1y) * ey_) / ll))
        if math.hypot(b1x + tt * ex_ - self._lens[0],
                      b1y + tt * ey_ - self._lens[1]) > self.trusted_radius:
            return None
        samples = []
        n = int(length / EDGE_STEP_MM) + 1
        for i in range(n + 1):
            t = min(i * EDGE_STEP_MM, length)
            gx, gy = ex1 + ux * t, ey1 + uy * t
            ddx, ddy = gx - x, gy - y
            bx = c * ddx + s * ddy
            by = -s * ddx + c * ddy
            if abs(bx) <= self.occlude_x and abs(by) <= self.occlude_y:
                samples.append(None)
                continue
            if math.hypot(bx - self._lens[0], by - self._lens[1]) \
                    > self.trusted_radius:
                samples.append(None)
                continue
            out = camref.body_to_pixel(self.model, self.arm, self.view,
                                       bx, by, 0.0)
            if out is None or not out[2] \
                    or out[0] < BORDER_PX or out[0] > IMG_W_PX - BORDER_PX \
                    or out[1] < BORDER_PX or out[1] > IMG_H_PX - BORDER_PX:
                samples.append(None)
                continue
            samples.append((t, out[0], out[1]))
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
        if ground_len < self.edge_min_len_mm:
            return None
        u1, v1 = best[0][1], best[0][2]
        u2, v2 = best[-1][1], best[-1][2]
        ax = ex1 + ux * best[0][0]
        ay = ey1 + uy * best[0][0]
        bx = ex1 + ux * best[-1][0]
        by = ey1 + uy * best[-1][0]
        # Contract 7.1: n_img = (v2-v1, -(u2-u1)) must point at the gray side.
        # Map the image normal into the body frame at the segment midpoint
        # and compare with n_N rotated into body coordinates.
        um, vm = 0.5 * (u1 + u2), 0.5 * (v1 + v2)
        j = camref.pixel_to_body_jac(self.model, self.arm, self.view,
                                     um, vm, 0.0)
        if j is None:
            return None
        _, _, jxu, jxv, jyu, jyv = j
        cn, sn = math.cos(-yaw_rad), math.sin(-yaw_rad)
        nbx = cn * nx - sn * ny
        nby = sn * nx + cn * ny
        nu_, nv_ = (v2 - v1), -(u2 - u1)
        if (jxu * nu_ + jxv * nv_) * nbx + (jyu * nu_ + jyv * nv_) * nby < 0.0:
            u1, v1, u2, v2 = u2, v2, u1, v1
            ax, ay, bx, by = bx, by, ax, ay
        return (kind, ground_len, u1, v1, u2, v2, ax, ay, bx, by)

    def _emit_edges(self, frame):
        """Edge candidates as wire rows (kind, u1, v1, u2, v2, score) in
        0.1 px units, at most MAX_EDGES per frame."""
        t_content = int(frame["timestamp_ms"]) - int(round(self.latency_true_ms))
        x, y, yaw_deg = self._truth_at(t_content)
        yaw = math.radians(yaw_deg)
        cands = []
        for me in self.map_edges:
            run = self._edge_run(me, x, y, yaw)
            if run is None:
                continue
            kind, ground_len, u1, v1, u2, v2 = run[:6]
            if self.edge_miss_prob[kind] > 0.0 \
                    and self.rng.random() < self.edge_miss_prob[kind]:
                continue
            cands.append((ground_len, kind, u1, v1, u2, v2))
        cands.sort(key=lambda t: -t[0])
        out = []
        for _glen, kind, u1, v1, u2, v2 in cands[:MAX_EDGES]:
            if self.edge_sigma_px > 0.0:
                # each endpoint offsets along the image segment normal
                dx, dy = u2 - u1, v2 - v1
                nl = math.hypot(dx, dy) or 1.0
                enx, eny = dy / nl, -dx / nl
                u1 += self.rng.gauss(0.0, self.edge_sigma_px) * enx
                v1 += self.rng.gauss(0.0, self.edge_sigma_px) * eny
                u2 += self.rng.gauss(0.0, self.edge_sigma_px) * enx
                v2 += self.rng.gauss(0.0, self.edge_sigma_px) * eny
            score = _score(self.rng, self.edge_score)
            out.append((kind,
                        int(round(u1 * 10.0)), int(round(v1 * 10.0)),
                        int(round(u2 * 10.0)), int(round(v2 * 10.0)),
                        score))
        # False edges fill the wire slots the true edges left free.
        for _ in range(_poisson(self.rng, self.edge_false_rate)):
            if len(out) >= MAX_EDGES:
                break
            kind = self.rng.randrange(N_EDGE_KINDS)
            cx = self.rng.uniform(0.0, IMG_W_PX)
            cy = self.rng.uniform(0.0, IMG_H_PX)
            ang = self.rng.uniform(0.0, 2.0 * math.pi)
            ln = self.rng.uniform(150.0, 400.0)
            dx, dy = ln * math.cos(ang), ln * math.sin(ang)
            score = _score(self.rng, self.edge_score)
            out.append((kind,
                        int(round((cx - dx * 0.5) * 10.0)),
                        int(round((cy - dy * 0.5) * 10.0)),
                        int(round((cx + dx * 0.5) * 10.0)),
                        int(round((cy + dy * 0.5) * 10.0)),
                        score))
        return out

    def _emit_false(self):
        """Poisson false detections: uniform pixel in the image, uniform
        kind over the four classes."""
        pts = []
        for _ in range(_poisson(self.rng, self.false_rate)):
            pts.append((self.rng.randrange(N_KINDS),
                        self.rng.uniform(0.0, IMG_W_PX),
                        self.rng.uniform(0.0, IMG_H_PX)))
        return pts

    def observe(self, frame):
        # Gate on the frame's own timestamp: the runtime asks every loop
        # iteration (~50 Hz) but the detector only produces ~period_ms.
        now = int(frame["timestamp_ms"])
        if self.period_ms > 0:
            if now < self._next_emit_ms:
                return ([], [])
            self._next_emit_ms = now + self.period_ms
        if not self._view_ready():
            return ([], [])
        if self.drop_prob > 0.0 and self.rng.random() < self.drop_prob:
            return ([], [])
        pts = []
        if self.emit_points:
            cand = []
            for dist, kind, u, v in self._emit_true(frame):
                cand.append((kind, u, v, dist))
            for kind, u, v in self._emit_false():
                cand.append((kind, u, v, math.inf))
            scored = []
            for kind, u, v, dist in cand:
                score = _score(self.rng,
                               self.score_true if math.isfinite(dist)
                               else self.score_false)
                scored.append((score, dist, kind, u, v))
            # Score descending, then nearest-first; the sort is stable so
            # equal (score, distance) pairs keep candidate order - landmark
            # file order for true points (identical to the M2-3
            # nearest-first output when every score ties), generation order
            # for false points (dist = inf, always last at equal score).
            scored.sort(key=lambda p: (-p[0], p[1]))
            for score, _dist, kind, u, v in scored[:MAX_POINTS]:
                pts.append((kind, int(round(u * 10.0)),
                            int(round(v * 10.0)), score))
        edges = self._emit_edges(frame) if self.emit_edges else []
        return (pts, edges)

    def probe(self, frame):
        """What a frame at this timestamp would contain, ignoring the
        production period gate. For tests that ask 'what is visible?'
        without consuming a detector slot."""
        period = self.period_ms
        self.period_ms = 0
        try:
            return self.observe(frame)
        finally:
            self.period_ms = period

    def close(self):
        pass
