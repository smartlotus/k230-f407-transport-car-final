"""Monte Carlo driver and single-factor sweeps over scenario specs.

Distributions: ["const", v], ["uniform", lo, hi], ["normal", mean, sigma],
["choice", [...]]. A profile is {"base": <partial spec>, "vary": {path: dist}}.
Round i uses seed int(sha256(f"{seed}:{i}").hexdigest()[:8], 16) and draws the
vary parameters in sorted-path order, so results are independent of chunking
and parallelism.
"""
import hashlib
import json
import math
import multiprocessing
import random
from copy import deepcopy
from pathlib import Path

from .scenario import DEFAULT, _merge, run_scenario

PROFILES_DIR = Path(__file__).resolve().parent / "profiles"

_START_INDEX = {"dx_mm": 0, "dy_mm": 1, "dyaw_deg": 2}


def _draw(dist, rng):
    kind = dist[0]
    if kind == "const":
        return dist[1]
    if kind == "uniform":
        return rng.uniform(float(dist[1]), float(dist[2]))
    if kind == "normal":
        return rng.gauss(float(dist[1]), float(dist[2]))
    if kind == "choice":
        return rng.choice(dist[1])
    raise ValueError("unknown distribution " + str(kind))


def set_path(spec, path, value):
    """Set a dotted path inside a scenario spec (mutates spec).

    ``configure.*`` keys are literal Host_Configure names and may themselves
    contain dots (e.g. ``follower.cruise_mm_s``), so everything after the
    ``configure.`` prefix is kept as one key.
    """
    parts = str(path).split(".")
    if parts[0] == "configure" and len(parts) > 1:
        spec.setdefault("configure", {})[".".join(parts[1:])] = value
        return
    if parts[0] == "start" and len(parts) == 2 and parts[1] in _START_INDEX:
        start = list(spec.get("start") or [0.0, 0.0, 0.0])
        while len(start) < 3:
            start.append(0.0)
        start[_START_INDEX[parts[1]]] = value
        spec["start"] = start
        return
    if len(parts) == 1:
        spec[parts[0]] = value
        return
    node = spec
    for key in parts[:-1]:
        node = node.setdefault(key, {})
        if not isinstance(node, dict):
            raise ValueError("path " + path + " crosses a non-mapping")
    node[parts[-1]] = value


def get_path(spec, path):
    parts = str(path).split(".")
    if parts[0] == "configure" and len(parts) > 1:
        return spec["configure"][".".join(parts[1:])]
    if parts[0] == "start" and len(parts) == 2 and parts[1] in _START_INDEX:
        return spec["start"][_START_INDEX[parts[1]]]
    node = spec
    for key in parts:
        node = node[key]
    return node


def _round_seed(seed, i):
    return int(hashlib.sha256(("%s:%d" % (seed, i)).encode()).hexdigest()[:8], 16)


def sample_spec(profile, i, seed):
    """Build the spec for round i of a profile."""
    spec = _merge(DEFAULT, deepcopy(profile.get("base") or {}))
    round_seed = _round_seed(seed, i)
    spec["seed"] = round_seed
    vary = profile.get("vary") or {}
    rng = random.Random(round_seed)
    drawn = {}
    for path in sorted(vary):
        dist = vary[path]
        if path == "plant.radius_scale_wheel":
            value = [_draw(dist, rng) for _ in range(4)]
        else:
            value = _draw(dist, rng)
        set_path(spec, path, value)
        drawn[path] = value
    return spec, drawn


def _result_record(spec, drawn, result):
    judge = result["judge"]
    first = judge.get("first_out")
    error = result["error"]
    return {
        "params": drawn,
        "outcome": result["outcome"],
        "clean": result["clean"],
        "mission_fault": result["mission_fault"],
        "stage": result.get("stage"),
        "qr_ms": (result.get("timing") or {}).get("qr_ms"),
        "lane_min_clearance_mm": judge.get("lane_min_clearance_mm"),
        "first_out": None if first is None else {
            "stage": first["stage"], "group": first["group"],
            "ms": first["ms"]},
        "loc_at_first_out": result["loc_at_first_out"],
        "zone_edge_ticks": judge.get("zone_edge_ticks"),
        "park_margin_mm": judge.get("park_margin_mm"),
        "error": {"max_mm": error["max_mm"], "max_deg": error["max_deg"],
                  "drive_max_mm": error["drive_max_mm"],
                  "drive_max_deg": error["drive_max_deg"],
                  "final_mm": error["final_mm"]},
        "docks": error.get("docks") or [],
        "loc_mode": result.get("loc_mode"),
        "loc_mode_final": result.get("loc_mode_final"),
        "pose_fault_via": result.get("pose_fault_via"),
        "fix": result.get("fix"),
        "suspicious_count": (result.get("suspicious_accepts") or {}).get("count", 0),
        "suspicious_events": (result.get("suspicious_accepts") or {}).get("events", []),
        "elapsed_ms": result["elapsed_ms"],
        "trace_sha256": result["trace_sha256"],
    }


def _run_one(spec):
    return run_scenario(spec)


def _percentile(sorted_vals, q):
    n = len(sorted_vals)
    if n == 0:
        return None
    pos = q * (n - 1)
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    if lo == hi:
        return sorted_vals[lo]
    frac = pos - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def _stats(values):
    vals = sorted(v for v in values if v is not None)
    if not vals:
        return {"min": None, "p5": None, "p50": None, "p95": None, "max": None,
                "n": 0}
    return {"min": round(vals[0], 3),
            "p5": round(_percentile(vals, 0.05), 3),
            "p50": round(_percentile(vals, 0.50), 3),
            "p95": round(_percentile(vals, 0.95), 3),
            "max": round(vals[-1], 3),
            "n": len(vals)}


def _aggregate(records, results):
    n = len(records)
    counts = {"clean": 0, "violation": 0, "stopped": 0}
    split = {"undetected": 0, "after_stop": 0}
    faults = {}
    pose_faults = {"HOLD_TIMEOUT": 0, "RELOC_TIMEOUT": 0, "POSE_DIRECT": 0}
    stage_hist = {}
    group_hist = {}
    zone_edge_runs = 0
    susp_total = 0
    susp_runs = 0
    fix_accepts_total = 0
    fix_rejected_total = 0
    for rec, res in zip(records, results):
        if (res["judge"].get("zone_edge_ticks") or 0) > 0:
            zone_edge_runs += 1
        violation = bool(res["judge"]["violation"])
        if violation:
            counts["violation"] += 1
            loc = rec["loc_at_first_out"]
            key = "after_stop" if loc == "LOST" else "undetected"
            split[key] += 1
            first = res["judge"].get("first_out")
            if first is not None:
                stage_hist[first["stage"]] = stage_hist.get(first["stage"], 0) + 1
                group_hist[first["group"]] = group_hist.get(first["group"], 0) + 1
        elif res["outcome"] == "DONE":
            counts["clean"] += 1
        else:
            counts["stopped"] += 1
        fault = res["mission_fault"] or "-"
        faults[fault] = faults.get(fault, 0) + 1
        via = rec.get("pose_fault_via")
        if via in pose_faults:
            pose_faults[via] += 1
        lm = res.get("loc_mode") or {}
        susp = rec.get("suspicious_count") or 0
        susp_total += susp
        if susp:
            susp_runs += 1
        fix = rec.get("fix") or {}
        fix_accepts_total += fix.get("accepts") or 0
        fix_rejected_total += fix.get("rejected") or 0
    hold_entries = sum((r.get("loc_mode") or {}).get("hold_entries") or 0
                       for r in results)
    reloc_entries = sum((r.get("loc_mode") or {}).get("reloc_entries") or 0
                        for r in results)
    pose_fault_total = sum(1 for r in results
                           if (r.get("mission_fault") or "") == "POSE")
    return {
        "runs": n,
        "counts": counts,
        "fractions": {k: (round(v / n, 4) if n else 0.0) for k, v in counts.items()},
        "violation_split": split,
        "violation_fraction": round(counts["violation"] / n, 4) if n else 0.0,
        "zone_edge_runs": zone_edge_runs,
        "mission_faults": faults,
        "pose_fault_via": dict(pose_faults),
        "pose_fault_fraction": (round(pose_fault_total / n, 4) if n else 0.0),
        "hold_reloc": {
            "hold_entries_total": hold_entries,
            "reloc_entries_total": reloc_entries,
            "runs_with_hold": sum(1 for r in results
                                  if ((r.get("loc_mode") or {}).get("hold_entries") or 0) > 0),
            "runs_with_reloc": sum(1 for r in results
                                   if ((r.get("loc_mode") or {}).get("reloc_entries") or 0) > 0),
            "hold_ms": _stats([(r.get("loc_mode") or {}).get("hold_ms") for r in results]),
            "reloc_ms": _stats([(r.get("loc_mode") or {}).get("reloc_ms") for r in results]),
        },
        "fix_frames": {
            "accepts_total": fix_accepts_total,
            "rejected_total": fix_rejected_total,
            "accepts_per_run": _stats([(r.get("fix") or {}).get("accepts") for r in results]),
            "rejected_per_run": _stats([(r.get("fix") or {}).get("rejected") for r in results]),
        },
        "suspicious_accepts": {
            "total": susp_total,
            "runs_affected": susp_runs,
            "per_accept_ratio": (round(susp_total / fix_accepts_total, 6)
                                 if fix_accepts_total else None),
        },
        "lane_min_clearance_mm": _stats(
            [r["judge"].get("lane_min_clearance_mm") for r in results]),
        "error_max_mm": _stats([r["error"]["max_mm"] for r in results]),
        "error_max_deg": _stats([r["error"]["max_deg"] for r in results]),
        "error_final_mm": _stats([r["error"]["final_mm"] for r in results]),
        "drive_error_mm": _stats([r["error"]["drive_max_mm"] for r in results]),
        "drive_error_deg": _stats([r["error"]["drive_max_deg"] for r in results]),
        "dock_error_mm": _stats(
            [d[1] for r in results for d in (r.get("docks") or [])]),
        "dock_error_deg": _stats(
            [d[2] for r in results for d in (r.get("docks") or [])]),
        "elapsed_ms": _stats([r["elapsed_ms"] for r in results]),
        "park_margin_mm": _stats(
            [r["judge"].get("park_margin_mm") for r in results]),
        "first_out_stage_hist": {str(k): v for k, v in sorted(stage_hist.items())},
        "first_out_group_hist": {k: v for k, v in sorted(group_hist.items())},
    }


def run_mc(profile, runs, seed, jobs=1):
    """Run `runs` sampled scenarios; returns the mc result document."""
    profile_name = "inline"
    if isinstance(profile, (str, Path)):
        path = Path(profile)
        profile = json.loads(path.read_text())
        profile_name = path.stem
    profile_name = profile.get("name") or profile_name
    specs = []
    for i in range(int(runs)):
        spec, drawn = sample_spec(profile, i, int(seed))
        specs.append((spec, drawn))
    if int(jobs) > 1:
        ctx = multiprocessing.get_context("spawn")
        with ctx.Pool(processes=int(jobs)) as pool:
            results = pool.map(_run_one, [s for s, _ in specs])
    else:
        results = [_run_one(s) for s, _ in specs]
    records = [_result_record(spec, drawn, res)
               for (spec, drawn), res in zip(specs, results)]
    canonical = json.dumps(records, sort_keys=True, separators=(",", ":"))
    return {
        "profile": profile_name,
        "seed": int(seed),
        "runs": int(runs),
        "jobs": int(jobs),
        "results": records,
        "aggregate": _aggregate(records, results),
        "digest": hashlib.sha256(canonical.encode()).hexdigest(),
    }


def sweep(base_spec, path, values):
    """Single-factor sweep: one result per value of `path`."""
    out = []
    for value in values:
        spec = deepcopy(base_spec)
        set_path(spec, path, value)
        out.append(run_scenario(spec))
    return out
