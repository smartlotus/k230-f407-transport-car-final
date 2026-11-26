"""Closed-loop scenario runner: real Car_Step core + perturbed plant + judge.

One spec describes one run. Everything is deterministic for a given spec: the
only randomness source is random.Random(spec["seed"]), used by the IMU model.
"""
import copy
import hashlib
import math
import random
import struct

from .judge import Judge
from .mask import FieldMask
from .rig import Rig, TASK, _leaf
from .sensors import ImuModel

DEFAULT = {
    "zone": 1,
    "grids": [3],
    "task": "521+231+125+312",
    "seed": 0,
    "fault": "",
    "configure": {},
    "plant": {},
    "imu": {},
    "vision": {"enabled": False, "pixel_sigma": 0.0},
    "site": {},
    "radar": {},
    "wheel_bus": None,
    "start": [0.0, 0.0, 0.0],
    "start_delay_ms": 0,
    "stop_at_stage": None,
    "max_ms": 400000,
}


class TurnMeter:
    """Unwrapped-yaw bookkeeping fed once per tick once the round has started.

    total_deg sums |delta| per tick; net_deg is the signed running sum and
    net_peak_deg its max absolute value. Feed yaw in degrees.
    """

    def __init__(self):
        self.total_deg = 0.0
        self.net_deg = 0.0
        self.net_peak_deg = 0.0
        self._prev = None

    def feed(self, yaw_deg):
        yaw = float(yaw_deg)
        if self._prev is None:
            self._prev = yaw
            return
        d = (yaw - self._prev + 180.0) % 360.0 - 180.0
        self._prev = yaw
        self.total_deg += abs(d)
        self.net_deg += d
        if abs(self.net_deg) > self.net_peak_deg:
            self.net_peak_deg = abs(self.net_deg)

TOP_KEYS = frozenset(DEFAULT)
PLANT_SYNTH = frozenset({"radius_scale_common", "radius_scale_wheel"})
PLANT_PASSTHROUGH = frozenset({
    "radius_mm", "half_span_mm", "pulses_per_rev", "signs",
    "command_delay_ms", "rpm_slew_per_s", "move_rpm", "rpm_quantum",
    "radius_scale", "half_span_scale", "forward_eff", "lateral_eff", "yaw_eff",
})
IMU_KEYS = frozenset({"bias_dps", "residual_bias_dps", "scale", "noise_dps"})
VISION_KEYS = frozenset({
    "enabled", "pixel_sigma", "latency_ms", "miss_prob", "false_rate",
    "outlier_prob", "outlier_px", "score_true", "score_false", "drop_prob",
    "camera_error", "map_sigma_mm", "latency_true_ms",
    "period_ms", "age_ms",
    "edges", "points", "edge_sigma_px", "edge_miss_prob",
    "edge_false_rate", "edge_score"})
SITE_KEYS = frozenset({"qr_dy_mm", "qr_view_half_mm", "raw_dx_mm",
                       "qr_board_y_mm"})
RADAR_KEYS = frozenset({"scan_ms", "heartbeat_ack", "status_period_ms", "boot_zone"})
WHEEL_BUS_KEYS = frozenset({"ack", "accel", "sync", "period_ms", "silent_address"})

_MASK = None
_HALF_W = None
_HALF_L = None
_TIME_LIMIT_MS = None


def _field_mask():
    global _MASK
    if _MASK is None:
        _MASK = FieldMask.load()
    return _MASK


def _dims():
    global _HALF_W, _HALF_L, _TIME_LIMIT_MS
    if _HALF_W is None:
        _HALF_W = float(_leaf("vehicle", "chassis", "envelope_width_mm")) / 2.0
        _HALF_L = float(_leaf("vehicle", "chassis", "length_mm")) / 2.0
        node = _leaf("mission", "time_limit_s")
        _TIME_LIMIT_MS = float(node) * 1000.0
    return _HALF_W, _HALF_L, _TIME_LIMIT_MS


def _merge(base, over):
    """Deep-merge `over` onto `base`; the result shares no mutable state with
    either input, so callers may mutate it (set_path, spec edits) safely."""
    out = copy.deepcopy(base)
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = _merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


def _validate(spec):
    if not isinstance(spec, dict):
        raise ValueError("spec must be a mapping")
    for key in spec:
        if key not in TOP_KEYS:
            raise ValueError("unknown spec key " + str(key))
    for key in spec.get("plant", {}):
        if key not in PLANT_SYNTH and key not in PLANT_PASSTHROUGH:
            raise ValueError("unknown plant key " + str(key))
    for key in spec.get("imu", {}):
        if key not in IMU_KEYS:
            raise ValueError("unknown imu key " + str(key))
    vision_in = spec.get("vision")
    if vision_in is not None and not isinstance(vision_in, dict):
        raise ValueError("vision must be a mapping")
    for key in (vision_in or {}):
        if key not in VISION_KEYS:
            raise ValueError("unknown vision key " + str(key))
    start = spec.get("start")
    if start is not None and (
            not isinstance(start, (list, tuple)) or len(start) != 3):
        raise ValueError("start must be [dx_mm, dy_mm, dyaw_deg]")
    site_in = spec.get("site")
    if site_in is not None and not isinstance(site_in, dict):
        raise ValueError("site must be a mapping")
    for key in (site_in or {}):
        if key not in SITE_KEYS:
            raise ValueError("unknown site key " + str(key))
    radar_in = spec.get("radar")
    if radar_in is not None and not isinstance(radar_in, dict):
        raise ValueError("radar must be a mapping")
    for key in (radar_in or {}):
        if key not in RADAR_KEYS:
            raise ValueError("unknown radar key " + str(key))
    bus_in = spec.get("wheel_bus")
    if bus_in is not None and not isinstance(bus_in, dict):
        raise ValueError("wheel_bus must be a mapping")
    for key in (bus_in or {}):
        if key not in WHEEL_BUS_KEYS:
            raise ValueError("unknown wheel_bus key " + str(key))
    if spec.get("stop_at_stage") is not None and (
            not isinstance(spec["stop_at_stage"], int)
            or not 1 <= spec["stop_at_stage"] <= 7):
        raise ValueError("stop_at_stage must be an int in 1..7")


def _round_floats(value):
    if isinstance(value, float):
        return round(value, 3)
    if isinstance(value, dict):
        return {k: _round_floats(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_round_floats(v) for v in value]
    return value


def run_scenario(spec, record=None, *, feature_factory=None):
    """Run one closed-loop scenario; returns a JSON-serialisable result dict.

    ``record`` is an optional .tlm path: the run is forced to telemetry level 2
    and every step's frame block is appended to the file plus a ``<path>.json``
    sidecar that replay.py needs to reconstruct the run. A feature factory
    can replace the ideal camera while leaving the rest of the rig intact."""
    if not isinstance(spec, dict):
        raise ValueError("spec must be a mapping")
    full = _merge(DEFAULT, spec)
    _validate(full)
    seed = int(full["seed"])
    rng = random.Random(seed)

    configure = dict(full["configure"])
    bus_in = full["wheel_bus"]
    if bus_in is not None:
        # Apply through `configure` (before "wheel_bus" itself) so the record's
        # sidecar carries the pulse domain the core ran with; replay strips the
        # bus keys but needs the count domain for odometry.
        configure["wheels.pulses_per_rev"] = 65536.0
        configure["wheel_bus"] = 1
        for k, v in bus_in.items():
            configure["zdt." + k] = v
    vision_in = full["vision"]
    vision_on = bool(vision_in.get("enabled"))
    latency_ms = None
    if vision_on:
        from .features import LandmarkFeatures, SIM_LATENCY_MS, vision_configure
        latency_ms = int(vision_in.get("latency_ms") or SIM_LATENCY_MS)
        configure.update(vision_configure(latency_ms))
    recorder = None
    if record is not None:
        from host.tools.telemetry_recorder import TelemetryRecorder
        # Level 2 is required for replay; it overrides any spec configure.
        configure["telemetry_level"] = 2
        recorder = TelemetryRecorder(record, meta={
            "source": "host",
            "configure": dict(configure),
            "scenario": {k: v for k, v in full.items() if k != "configure"},
        })

    # --- plant kwargs -----------------------------------------------------
    plant_in = full["plant"]
    common = float(plant_in.get("radius_scale_common", 1.0))
    wheel = plant_in.get("radius_scale_wheel", [1.0, 1.0, 1.0, 1.0])
    if not isinstance(wheel, (list, tuple)) or len(wheel) != 4:
        raise ValueError("radius_scale_wheel needs four wheel factors")
    plant_kw = {}
    for key, value in plant_in.items():
        if key in PLANT_SYNTH:
            continue
        plant_kw[key] = value
    plant_kw["radius_scale"] = [common * float(w) for w in wheel]

    imu_in = full["imu"]
    unknown_imu = set(imu_in) - IMU_KEYS
    if unknown_imu:
        raise ValueError("unknown imu key " + sorted(unknown_imu)[0])
    imu = ImuModel(rng, **{k: float(v) for k, v in imu_in.items()}) \
        if imu_in else None

    grids = list(full["grids"])
    zone = int(full["zone"])
    half_w, half_l, time_limit_ms = _dims()
    rig = Rig(zone=zone, grids=grids, fault=str(full["fault"]),
              configure=configure, plant_kwargs=plant_kw,
              imu=imu, start_offset=tuple(float(v) for v in full["start"]),
              task=str(full["task"]), site=full["site"], radar=full["radar"],
              wheel_bus=full["wheel_bus"])
    if vision_on:
        factory = feature_factory or LandmarkFeatures
        rig.features = factory(rig, vision=vision_in, seed=seed)
    if recorder is not None:
        rig.telemetry_sink = recorder.feed
    judge = Judge(_field_mask(), half_w, half_l, zone)

    # --- per-tick collection ----------------------------------------------
    acc = {
        "ticks": 0, "path_mm": 0.0, "px": None, "py": None,
        "err_max_mm": 0.0, "err_max_deg": 0.0,
        "err_max_drive_mm": 0.0, "err_max_drive_deg": 0.0,
        "last_err_mm": 0.0, "last_err_deg": 0.0,
        "docks": {}, "stage_ms": [0] * 8, "drive_ms": 0,
        "follow_ms": {"TURN": 0, "MOVE": 0, "SETTLE": 0, "FINE": 0},
        "turn_count": 0, "prev_follow": "",
        "loc_ms": {"OK": 0, "DEGRADED": 0, "LOST": 0},
        "loc_lost_all": 0, "first_lost_any_ms": None,
        "loc_mode_ms": {0: 0, 1: 0, 2: 0},
        "loc_mode_entries": {1: 0, 2: 0},
        "prev_loc_mode": None, "stop_pose": None,
        "first_lost": None, "first_degraded": None,
        "loc_at_first_out": None,
        "first_out_seen": False, "relative_moves": 0,
        "ready_at": None, "start_ms": None,
        "qr_enter_ms": None, "qr_exit_ms": None,
        # M2-4a suspicious-accept detection: an accepted update whose next
        # tick shows the pose error worse than before the accept by more
        # than 25 mm or 2 deg.
        "prev_fix_total": None, "prev_fix_edge": None,
        "prev_err_mm": None, "prev_err_deg": None,
        "suspicious_count": 0, "suspicious": [],
    }
    turn_meter = TurnMeter()
    delay_ms = float(full["start_delay_ms"])
    trace = hashlib.sha256()
    _orig_start_move = rig.plant.start_move

    def counting_start_move(pulses, move_id):
        acc["relative_moves"] += 1
        return _orig_start_move(pulses, move_id)
    rig.plant.start_move = counting_start_move

    two_pi = 2.0 * math.pi

    def on_tick(r, st):
        now = int(st["now_ms"])
        if st["state"] == "READY":
            if acc["ready_at"] is None:
                acc["ready_at"] = now
            r.buttons["start"] = 1 if now - acc["ready_at"] >= delay_ms else 0
        tx, ty, tyaw = r.truth()
        if st["loc"] == "LOST":
            acc["loc_lost_all"] += 1
            if acc["first_lost_any_ms"] is None:
                acc["first_lost_any_ms"] = now
        judge.observe(now, int(st["stage"]), tx, ty, tyaw)
        if judge.first_out is not None and not acc["first_out_seen"] \
                and judge.first_out["ms"] == now:
            acc["loc_at_first_out"] = st["loc"]
            acc["first_out_seen"] = True
        # truth path length (for first_lost travelled_mm)
        if acc["px"] is not None:
            acc["path_mm"] += math.hypot(tx - acc["px"], ty - acc["py"])
        acc["px"], acc["py"] = tx, ty
        # estimate error: status pose is [x_mm, y_mm, yaw_rad]
        ep = st["pose"]
        err_mm = math.hypot(float(ep[0]) - tx, float(ep[1]) - ty)
        d = (float(ep[2]) - math.radians(tyaw) + math.pi) % two_pi - math.pi
        err_deg = abs(d) * 180.0 / math.pi
        if st["round_id"]:
            if acc["start_ms"] is None:
                acc["start_ms"] = now
            turn_meter.feed(tyaw)
            acc["err_max_mm"] = max(acc["err_max_mm"], err_mm)
            acc["err_max_deg"] = max(acc["err_max_deg"], err_deg)
        acc["last_err_mm"], acc["last_err_deg"] = err_mm, err_deg
        fix_total = int(st.get("fix_pose") or 0) + int(st.get("fix_point") or 0) \
            + int(st.get("fix_edge") or 0)
        fix_edge_now = int(st.get("fix_edge") or 0)
        edge_accepted = acc["prev_fix_edge"] is not None \
            and fix_edge_now > acc["prev_fix_edge"]
        if acc["prev_fix_total"] is not None and fix_total > acc["prev_fix_total"] \
                and acc["prev_err_mm"] is not None and (
                err_mm > acc["prev_err_mm"] + 25.0 or
                err_deg > acc["prev_err_deg"] + 2.0):
            acc["suspicious_count"] += 1
            if len(acc["suspicious"]) < 50:
                acc["suspicious"].append({
                    "ms": now, "stage": int(st["stage"]),
                    "err_before_mm": round(acc["prev_err_mm"], 3),
                    "err_after_mm": round(err_mm, 3),
                    "err_before_deg": round(acc["prev_err_deg"], 4),
                    "err_after_deg": round(err_deg, 4),
                    "edge_accept": 1 if edge_accepted else 0,
                    "pose": [round(tx, 2), round(ty, 2), round(tyaw, 3)]})
        acc["prev_fix_total"] = fix_total
        acc["prev_fix_edge"] = fix_edge_now
        acc["prev_err_mm"], acc["prev_err_deg"] = err_mm, err_deg
        stage = int(st["stage"])
        fs = st["follow_state"]
        if st["mission"] == "DRIVE":
            acc["err_max_drive_mm"] = max(acc["err_max_drive_mm"], err_mm)
            acc["err_max_drive_deg"] = max(acc["err_max_drive_deg"], err_deg)
        if st["mission"] == "QR":
            if acc["qr_enter_ms"] is None:
                acc["qr_enter_ms"] = now
            acc["qr_exit_ms"] = now
        if fs == "DONE" and stage not in acc["docks"]:
            acc["docks"][stage] = [stage, round(err_mm, 3), round(err_deg, 3)]
        if fs == "TURN" and acc["prev_follow"] != "TURN" \
                and st["mission"] == "DRIVE":
            acc["turn_count"] += 1
        acc["prev_follow"] = fs
        if st["mission"] == "DRIVE":
            acc["drive_ms"] += 10
            if 0 <= stage < 8:
                acc["stage_ms"][stage] += 10
            if fs in acc["follow_ms"]:
                acc["follow_ms"][fs] += 10
        if st["round_id"]:
            loc = st["loc"]
            if loc in acc["loc_ms"]:
                acc["loc_ms"][loc] += 10
            lm = int(st.get("loc_mode") or 0)
            if lm in acc["loc_mode_ms"]:
                acc["loc_mode_ms"][lm] += 10
            if acc["prev_loc_mode"] is not None and lm != acc["prev_loc_mode"] \
                    and lm in acc["loc_mode_entries"]:
                acc["loc_mode_entries"][lm] += 1
            acc["prev_loc_mode"] = lm
            if loc == "LOST" and acc["first_lost"] is None:
                acc["first_lost"] = {"ms": now, "stage": stage,
                                     "travelled_mm": round(acc["path_mm"], 3)}
            if loc == "DEGRADED" and acc["first_degraded"] is None:
                acc["first_degraded"] = {"ms": now, "stage": stage,
                                         "travelled_mm": round(acc["path_mm"], 3)}
        acc["ticks"] += 1
        if st["state"] in ("DONE", "FAULT") and acc["stop_pose"] is None:
            acc["stop_pose"] = [round(tx, 3), round(ty, 3), round(tyaw, 3)]
        trace.update(struct.pack("<Iddd4f", now, tx, ty, tyaw,
                                 *[float(v) for v in r.rpm]))
    rig.on_tick = on_tick
    stop_stage = full.get("stop_at_stage")
    rig.stop_when = lambda st: int(st["now_ms"]) > int(full["max_ms"]) or (
        stop_stage is not None and int(st["stage"]) >= int(stop_stage)
        and st["mission"] == "DRIVE")
    rig.run(max_iterations=int(full["max_ms"]) // 5 + 20000)

    st = rig.status()
    outcome = "DONE" if st["state"] == "DONE" else \
        ("FAULT" if st["state"] == "FAULT" else "TIMEOUT")
    picks, places = rig.counts()
    if recorder is not None:
        sidecar = recorder.finish()
    else:
        sidecar = None
    judge_sum = judge.summary()
    elapsed = int(st["elapsed_ms"])
    result = {
        "spec": full,
        "outcome": outcome,
        "state": st["state"],
        "stage": int(st["stage"]),
        "cycles": acc["ticks"],
        "mission_fault": st["mission_fault"],
        "loc_final": st["loc"],
        "elapsed_ms": elapsed,
        "picks": int(picks),
        "places": int(places),
        "scored_picks": int(st["picks"]),
        "scored_places": int(st["places"]),
        "waypoints": int(rig.waypoints),
        "within_time_limit": bool(elapsed <= time_limit_ms),
        "judge": judge_sum,
        "clean": bool(outcome == "DONE" and not judge_sum["violation"]),
        "error": {
            "max_mm": round(acc["err_max_mm"], 3),
            "max_deg": round(acc["err_max_deg"], 3),
            "drive_max_mm": round(acc["err_max_drive_mm"], 3),
            "drive_max_deg": round(acc["err_max_drive_deg"], 3),
            "final_mm": round(acc["last_err_mm"], 3),
            "final_deg": round(acc["last_err_deg"], 3),
            "docks": [acc["docks"][s] for s in sorted(acc["docks"])],
        },
        "timing": {
            "stage_ms": list(acc["stage_ms"]),
            "follow_ms": dict(acc["follow_ms"]),
            "drive_ms": acc["drive_ms"],
            "qr_ms": (None if acc["qr_enter_ms"] is None else
                      acc["qr_exit_ms"] - acc["qr_enter_ms"]),
            "turn_total_deg": round(turn_meter.total_deg, 3),
            "turn_net_peak_deg": round(turn_meter.net_peak_deg, 3),
        },
        "loc_ms": dict(acc["loc_ms"]),
        "loc_mode": {
            "track_ms": acc["loc_mode_ms"][0],
            "hold_ms": acc["loc_mode_ms"][1],
            "reloc_ms": acc["loc_mode_ms"][2],
            "hold_entries": acc["loc_mode_entries"][1],
            "reloc_entries": acc["loc_mode_entries"][2],
        },
        "stop_pose": acc["stop_pose"],
        "bus": (rig.car.bus_stats() if full["wheel_bus"] is not None else None),
        "loc_mode_final": int(st.get("loc_mode") or 0),
        "pose_fault_via": (
            None if st["mission_fault"] != "POSE" else
            ("HOLD_TIMEOUT" if int(st.get("loc_mode") or 0) == 1 else
             "RELOC_TIMEOUT" if int(st.get("loc_mode") or 0) == 2 else
             "POSE_DIRECT")),
        "fix": {
            "pose": int(st.get("fix_pose") or 0),
            "point": int(st.get("fix_point") or 0),
            "accepts": int(st.get("fix_pose") or 0) +
                       int(st.get("fix_point") or 0),
            "rejected": int(st.get("fix_rejected") or 0),
            "dropped": int(st.get("fix_dropped") or 0),
            "edge": int(st.get("fix_edge") or 0),
            "shift_mm": round(float(st.get("fix_shift_mm") or 0.0), 3),
        },
        "suspicious_accepts": {
            "count": acc["suspicious_count"],
            "events": acc["suspicious"],
        },
        "loc_lost_all": acc["loc_lost_all"],
        "first_lost_any_ms": acc["first_lost_any_ms"],
        "first_lost": acc["first_lost"],
        "first_degraded": acc["first_degraded"],
        "loc_at_first_out": acc["loc_at_first_out"],
        "relative_moves": acc["relative_moves"],
        "ready_at": acc["ready_at"],
        "start_ms": acc["start_ms"],
        "trace_sha256": trace.hexdigest(),
        "record": ({"path": str(record), "bytes": sidecar["bytes"],
                    "sha256": sidecar["sha256"],
                    "sidecar": str(record) + ".json"}
                   if sidecar else None),
    }
    return _round_floats(result)
