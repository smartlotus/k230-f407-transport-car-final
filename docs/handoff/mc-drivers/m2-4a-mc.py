#!/usr/bin/env python3
"""M2-4a Monte Carlo driver: six vision variants x200 + three sweeps x30.

Writes evidence/m2/m2-4a/mc-*.json. Same seed across all variants so round
i is comparable. Variant table per the m2-4a brief:

  A gate off, 2-kind, vision OFF (baseline)
  B gate off, 2-kind, vision ON
  C gate off, 4-kind, vision ON
  D gate on,  2-kind, vision ON
  E gate on,  4-kind, vision ON
  F gate on,  4-kind, vision ON, localizer.k_cross=0.01
"""
import json
import os
import sys
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "k230"))

from host.sim.kin.montecarlo import PROFILES_DIR, run_mc   # noqa: E402

SEED = 20261124
RUNS = 200
SWEEP_RUNS = 30
OUT = ROOT / "evidence/m2/m2-4a"
JOBS = int(os.environ.get("MC_JOBS", "8"))

# Vision-defect medians of the vision.json uniform ranges (sweep baselines).
VISION_MEDIAN = {
    "pixel_sigma": 1.25, "miss_prob": 0.3, "false_rate": 0.1,
    "outlier_prob": 0.025, "drop_prob": 0.05,
    "camera_error": {"fx_scale": 1.0, "fy_scale": 1.0, "cx_px": 0.0,
                     "cy_px": 0.0, "tilt_deg": 0.25, "tilt_dir_deg": 180.0,
                     "roll_deg": 0.0, "radius_mm": 0.0, "lateral_mm": 0.0,
                     "height_mm": 0.0},
    "map_sigma_mm": 1.5, "latency_true_ms": 0.0,
}
ODOMETRY_PATHS = [
    "plant.radius_scale_common", "plant.radius_scale_wheel",
    "plant.half_span_scale", "plant.lateral_eff", "plant.forward_eff",
    "imu.bias_dps", "imu.residual_bias_dps", "imu.scale", "imu.noise_dps",
    "start.dx_mm", "start.dy_mm", "start.dyaw_deg",
    "plant.command_delay_ms", "zone", "grids",
]
VISION_PATHS = [p for p in
                json.loads((PROFILES_DIR / "vision.json").read_text())["vary"]
                if p.startswith("vision.")]


def variant_profile(name, vision_on, gate_on, all_kinds, k_cross=None):
    prof = json.loads((PROFILES_DIR / "vision.json").read_text())
    base = prof["base"]
    base.setdefault("vision", {})["enabled"] = bool(vision_on)
    cfg = base.setdefault("configure", {})
    if gate_on:
        cfg["ignore_lane_clearance"] = 0
    else:
        cfg["ignore_lane_clearance"] = 1
    if all_kinds:
        cfg["locu.all_kinds"] = 1
    if k_cross is not None:
        cfg["localizer.k_cross"] = k_cross
    prof["name"] = "vision-" + name
    return prof


def sweep_profile(swept_path):
    """Gate off + 4-kind; odometry vary kept; every vision defect at its
    median except swept_path, which becomes the per-value const."""
    prof = json.loads((PROFILES_DIR / "vision.json").read_text())
    base = prof["base"]
    vis = base.setdefault("vision", {})
    vis.update(deepcopy(VISION_MEDIAN))
    vis["enabled"] = True
    base["configure"] = {"ignore_lane_clearance": 1, "locu.all_kinds": 1}
    vary = {p: d for p, d in prof["vary"].items() if p in ODOMETRY_PATHS}
    # The swept path stays out of `vary` here; each value run re-adds it as
    # a const below.
    prof["name"] = "vision-sweep-" + swept_path.split(".")[-1]
    prof["vary"] = vary
    prof["_swept"] = swept_path
    return prof


def run_sweep(swept_path, values):
    prof = sweep_profile(swept_path)
    out = []
    for v in values:
        p = deepcopy(prof)
        p["vary"][prof["_swept"]] = ["const", v]
        p["name"] = "%s=%s" % (prof["name"], v)
        res = run_mc(p, SWEEP_RUNS, SEED, jobs=JOBS)
        res["swept"] = {"path": swept_path, "value": v}
        out.append(res)
        print("  sweep %s=%s done digest=%s" % (swept_path, v,
                                               res["digest"][:12]), flush=True)
    return {"path": swept_path, "values": values, "runs": out}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    variants = [
        ("A", variant_profile("A", False, False, False)),
        ("B", variant_profile("B", True, False, False)),
        ("C", variant_profile("C", True, False, True)),
        ("D", variant_profile("D", True, True, False)),
        ("E", variant_profile("E", True, True, True)),
        ("F", variant_profile("F", True, True, True, 0.01)),
    ]
    summary = {"seed": SEED, "runs": RUNS, "jobs": JOBS,
               "profile": "vision", "variants": {}, "sweeps": {}}
    for name, prof in variants:
        print("variant %s: %d runs jobs=%d" % (name, RUNS, JOBS), flush=True)
        res = run_mc(prof, RUNS, SEED, jobs=JOBS)
        (OUT / ("mc-%s.json" % name)).write_text(
            json.dumps(res, indent=1, sort_keys=True))
        agg = res["aggregate"]
        summary["variants"][name] = {
            "digest": res["digest"],
            "counts": agg["counts"],
            "fractions": agg["fractions"],
            "pose_fault_via": agg["pose_fault_via"],
            "pose_fault_fraction": agg["pose_fault_fraction"],
            "hold_reloc": {k: v for k, v in agg["hold_reloc"].items()
                           if not k.endswith("_ms")},
            "hold_ms": agg["hold_reloc"]["hold_ms"],
            "reloc_ms": agg["hold_reloc"]["reloc_ms"],
            "fix_frames": agg["fix_frames"],
            "suspicious_accepts": agg["suspicious_accepts"],
            "drive_error_mm": agg["drive_error_mm"],
            "drive_error_deg": agg["drive_error_deg"],
            "dock_error_mm": agg["dock_error_mm"],
            "dock_error_deg": agg["dock_error_deg"],
            "mission_faults": agg["mission_faults"],
        }
        print("  %s done digest=%s" % (name, res["digest"][:12]), flush=True)

    sweeps = [
        ("miss_prob", [0.0, 0.3, 0.5, 0.7]),
        ("false_rate", [0.0, 0.1, 0.3, 0.6]),
        # latency_true_ms - vision.latency_ms (=10) in {0,20,40,80}.
        ("latency_true_ms", [10.0, 30.0, 50.0, 90.0]),
    ]
    for path, values in sweeps:
        full = "vision." + path
        print("sweep %s values=%s" % (full, values), flush=True)
        res = run_sweep(full, values)
        (OUT / ("sweep-%s.json" % path)).write_text(
            json.dumps(res, indent=1, sort_keys=True))
        summary["sweeps"][path] = [
            {"value": r["swept"]["value"], "digest": r["digest"],
             "counts": r["aggregate"]["counts"],
             "drive_error_mm": r["aggregate"]["drive_error_mm"],
             "suspicious_accepts": r["aggregate"]["suspicious_accepts"],
             "pose_fault_via": r["aggregate"]["pose_fault_via"]}
            for r in res["runs"]]
    (OUT / "mc-summary.json").write_text(
        json.dumps(summary, indent=1, sort_keys=True))
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
