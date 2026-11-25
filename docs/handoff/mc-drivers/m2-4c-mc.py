#!/usr/bin/env python3
"""M2-4c Monte Carlo driver: six variants x200, same seed as m2-4b/m2-6a.

  B gate off, 2-kind points, no edges, uncalibrated   (m2-4b profile)
  C gate off, 4-kind points, no edges, uncalibrated   (m2-4b profile)
  G gate off, 2-kind points, edges ON,  uncalibrated  (m2-6a profile)
  J gate on,  4-kind points, edges ON,  calibrated   (m2-6a profile)
  K gate off, points OFF,   edges ON,  uncalibrated  (m2-6a profile)
  M gate on,  4-kind points, edges OFF, calibrated   (m2-6a profile)

"Calibrated" = odometry-tight.json vary ranges + k_cross=0.01, k_strafe=0.03.
Writes evidence/m2/m2-4c/mc-*.json.
"""
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "k230"))

from host.sim.kin.montecarlo import PROFILES_DIR, run_mc   # noqa: E402

SEED = 20261124
RUNS = 200
OUT = ROOT / "evidence/m2/m2-4c"
JOBS = int(os.environ.get("MC_JOBS", "8"))

ODOMETRY_PATHS = [
    "plant.radius_scale_common", "plant.radius_scale_wheel",
    "plant.half_span_scale", "plant.lateral_eff", "plant.forward_eff",
    "imu.bias_dps", "imu.residual_bias_dps", "imu.scale", "imu.noise_dps",
    "start.dx_mm", "start.dy_mm", "start.dyaw_deg",
    "plant.command_delay_ms", "zone", "grids",
]


def _base(name):
    prof = json.loads((PROFILES_DIR / "vision.json").read_text())
    prof["base"].setdefault("vision", {})["enabled"] = True
    prof["name"] = "vision-" + name
    return prof


def prof_bc(name, all_kinds):
    """m2-4b B/C: points only (edges/points keys default off/on)."""
    prof = _base(name)
    cfg = {"ignore_lane_clearance": 1}
    if all_kinds:
        cfg["locu.all_kinds"] = 1
    prof["base"]["configure"] = cfg
    return prof


def prof_gjkm(name, gate_on, points_on, edges_on, all_kinds, calibrated):
    """m2-6a G/J/K/M profiles."""
    prof = _base(name)
    vis = prof["base"]["vision"]
    vis["edges"] = bool(edges_on)
    vis["points"] = bool(points_on)
    cfg = prof["base"].setdefault("configure", {})
    cfg["ignore_lane_clearance"] = 0 if gate_on else 1
    if all_kinds:
        cfg["locu.all_kinds"] = 1
    if calibrated:
        tight = json.loads(
            (PROFILES_DIR / "odometry-tight.json").read_text())
        for path in ODOMETRY_PATHS:
            if path in tight["vary"]:
                prof["vary"][path] = tight["vary"][path]
        cfg["localizer.k_cross"] = 0.01
        cfg["localizer.k_strafe"] = 0.03
    return prof


def _variant_stats(res):
    agg = res["aggregate"]
    recs = res["results"]
    edge_accepts = sum((r.get("fix") or {}).get("edge") or 0 for r in recs)
    point_accepts = sum((r.get("fix") or {}).get("accepts") or 0
                        for r in recs) - edge_accepts
    susp_events = [e for r in recs
                   for e in (r.get("suspicious_events") or [])]
    return {
        "digest": res["digest"],
        "counts": agg["counts"],
        "fractions": agg["fractions"],
        "pose_fault_via": agg["pose_fault_via"],
        "pose_fault_fraction": agg["pose_fault_fraction"],
        "hold_reloc": {k: v for k, v in agg["hold_reloc"].items()
                       if not k.endswith("_ms")},
        "hold_ms": agg["hold_reloc"]["hold_ms"],
        "reloc_ms": agg["hold_reloc"]["reloc_ms"],
        "point_accepts_total": point_accepts,
        "edge_accepts_total": edge_accepts,
        "point_accepts_per_run": agg["fix_frames"]["accepts_per_run"],
        "suspicious_accepts": agg["suspicious_accepts"],
        "suspicious_edge_events": sum(
            1 for e in susp_events if e.get("edge_accept")),
        "drive_error_mm": agg["drive_error_mm"],
        "drive_error_deg": agg["drive_error_deg"],
        "dock_error_mm": agg["dock_error_mm"],
        "dock_error_deg": agg["dock_error_deg"],
        "mission_faults": agg["mission_faults"],
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    variants = [
        ("B", prof_bc("B", False)),
        ("C", prof_bc("C", True)),
        ("G", prof_gjkm("G", False, True, True, False, False)),
        ("J", prof_gjkm("J", True, True, True, True, True)),
        ("K", prof_gjkm("K", False, False, True, False, False)),
        ("M", prof_gjkm("M", True, True, False, True, True)),
    ]
    summary = {"seed": SEED, "runs": RUNS, "jobs": JOBS,
               "profile": "vision (m2-4c rerun of B,C,G,J,K,M)",
               "variants": {}}
    for name, prof in variants:
        print("variant %s: %d runs jobs=%d" % (name, RUNS, JOBS), flush=True)
        res = run_mc(prof, RUNS, SEED, jobs=JOBS)
        (OUT / ("mc-%s.json" % name)).write_text(
            json.dumps(res, indent=1, sort_keys=True))
        summary["variants"][name] = _variant_stats(res)
        print("  %s done digest=%s" % (name, res["digest"][:12]), flush=True)
    (OUT / "mc-summary.json").write_text(
        json.dumps(summary, indent=1, sort_keys=True))
    print("ALL DONE", flush=True)


if __name__ == "__main__":
    main()
