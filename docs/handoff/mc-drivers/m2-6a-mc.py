#!/usr/bin/env python3
"""M2-6a Monte Carlo driver: eight edge-observation variants x200.

Writes evidence/m2/m2-6a/mc-*.json. Same seed as m2-4b so round i is
comparable with variants A-F. Variant table per the m2-6a brief:

  G gate off, 2-kind points, edges ON,  uncalibrated
  H gate on,  2-kind points, edges ON,  uncalibrated
  I gate on,  2-kind points, edges ON,  calibrated
  J gate on,  4-kind points, edges ON,  calibrated
  K gate off, points OFF,   edges ON,  uncalibrated
  L gate on,  points OFF,   edges ON,  calibrated
  M gate on,  4-kind points, edges OFF, calibrated
  N gate on,  2-kind points, edges OFF, calibrated

"Calibrated" = odometry-tight.json vary ranges for the odometry/imu/start
paths (vision defect ranges unchanged) plus localizer.k_cross=0.01 and
localizer.k_strafe=0.03.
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
OUT = ROOT / "evidence/m2/m2-6a"
JOBS = int(os.environ.get("MC_JOBS", "8"))

ODOMETRY_PATHS = [
    "plant.radius_scale_common", "plant.radius_scale_wheel",
    "plant.half_span_scale", "plant.lateral_eff", "plant.forward_eff",
    "imu.bias_dps", "imu.residual_bias_dps", "imu.scale", "imu.noise_dps",
    "start.dx_mm", "start.dy_mm", "start.dyaw_deg",
    "plant.command_delay_ms", "zone", "grids",
]


def variant_profile(name, gate_on, points_on, edges_on, all_kinds,
                    calibrated):
    prof = json.loads((PROFILES_DIR / "vision.json").read_text())
    base = prof["base"]
    vis = base.setdefault("vision", {})
    vis["enabled"] = True
    vis["edges"] = bool(edges_on)
    vis["points"] = bool(points_on)
    cfg = base.setdefault("configure", {})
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
    prof["name"] = "vision-" + name
    return prof


def _variant_stats(res):
    agg = res["aggregate"]
    recs = res["results"]
    point_accepts = sum((r.get("fix") or {}).get("accepts") or 0
                        for r in recs) - \
        sum((r.get("fix") or {}).get("edge") or 0 for r in recs)
    # fix.accepts = pose + point; edge accepts tracked separately.
    edge_accepts = sum((r.get("fix") or {}).get("edge") or 0 for r in recs)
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
        ("G", variant_profile("G", False, True, True, False, False)),
        ("H", variant_profile("H", True, True, True, False, False)),
        ("I", variant_profile("I", True, True, True, False, True)),
        ("J", variant_profile("J", True, True, True, True, True)),
        ("K", variant_profile("K", False, False, True, False, False)),
        ("L", variant_profile("L", True, False, True, False, True)),
        ("M", variant_profile("M", True, True, False, True, True)),
        ("N", variant_profile("N", True, True, False, False, True)),
    ]
    summary = {"seed": SEED, "runs": RUNS, "jobs": JOBS,
               "profile": "vision+odometry-tight", "variants": {}}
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
