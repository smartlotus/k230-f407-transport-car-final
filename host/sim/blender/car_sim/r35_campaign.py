"""Run paired local CNN1/TCN4 and radar joint experiments on the R34 scene."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import statistics
import sys

from campaign_worker import SIM, blender_case, write_qr_texture
from campaign_ledger import digest, read_json, write_json
from competition_cases import competition_cases
from mission_judge import judge_round
from r35_camera_xy import ARCHIVE_SHA256, WEIGHTS


BLOCKER = {"center_m": [0., .55], "radius_m": .030, "active_from_tick": 8}


def percentile(values, fraction):
    a = sorted(values)
    return a[min(len(a) - 1, math.ceil(fraction * len(a)) - 1)] if a else None


def summarize(report, metrics):
    nav = report["navigation_sensors"]
    rows = nav["vision_observations"]
    raw_errors = [1000 * math.dist(row["raw_camera_xy_m"], row["observed_truth_camera_m"]) for row in rows]
    used = [row for row in rows if row["used"]]
    conditioned = [1000 * math.dist(row["conditioned_camera_xy_m"], row["observed_truth_camera_m"])
                   for row in rows if row["conditioned_camera_xy_m"] is not None]
    result = report["result"]
    return {
        "result": result["status"], "reason": result.get("reason"), "step": result.get("step"),
        "gate_pass": metrics["gate_pass"], "registered_vision_frames": len(rows), "vision_used": len(used),
        "raw_error_median_mm": statistics.median(raw_errors) if raw_errors else None,
        "raw_error_p95_mm": percentile(raw_errors, .95),
        "conditioned_error_median_mm": statistics.median(conditioned) if conditioned else None,
        "max_applied_xy_correction_mm": max((math.hypot(*row["body_correction_m"]) * 1000 for row in used), default=0),
        "changed_motion_ticks": nav["motion_effect_ticks"],
        "radar_scans": len(nav["radar_scans"]),
        "range_returns": sum(len(s["returns"]) for s in nav["radar_scans"]),
        "reroutes": [{"tick": entry["tick"], "to": entry["to"], "lane": entry["lane"]} for entry in nav["reroutes"]],
        "stops": nav["stops"],
        "picks_places": metrics["material_counts"], "return_error_mm": metrics["return_error_mm"],
        "safe_route": metrics["checks"]["base_route_safe"],
        "first_nav_violation": metrics["first_nav_violation"], "checks": metrics["checks"],
    }


def run_case(args, fixture, model, policy):
    name = f"{fixture['key']}-{policy}-{model}"
    folder = args.out / name
    folder.mkdir()
    write_json(folder / "case.json", fixture)
    write_qr_texture(folder, fixture["task"])
    print(f"RUN {name}", flush=True)
    try:
        blender_case(args.blender, "mission_round.py", args.hub, folder,
                     ("--python", sys.executable, "--case", str(folder / "case.json"),
                      "--xy-model", model, "--xy-policy", policy, "--xy-archive", str(args.models)))
        run_path = folder / "round-run.json"
        report = read_json(run_path)
        metrics = judge_round(args.hub, report)
        write_json(folder / "round-metrics.json", metrics)
        result = summarize(report, metrics)
        result["run_sha256"] = digest(run_path)
        result["metrics_sha256"] = digest(folder / "round-metrics.json")
    except (RuntimeError, OSError, ValueError) as exc:
        result = {"result": "INFRA_ERROR", "reason": str(exc), "gate_pass": False}
    write_json(folder / "summary.json", result)
    print(f"DONE {name} {result['result']} {result.get('reason') or ''}", flush=True)
    return name, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, default=SIM.parents[1])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--blender", type=Path, required=True)
    parser.add_argument("--seed", type=int, action="append")
    parser.add_argument("--policy", action="append", choices=("strict", "fused"))
    parser.add_argument("--models-to-run", nargs="+", choices=tuple(WEIGHTS), default=list(WEIGHTS))
    parser.add_argument("--release", choices=("geometric", "rigid"), default="geometric")
    parser.add_argument("--obstacle", choices=("north", "blocked", "clear"), default="north")
    parser.add_argument("--jobs", type=int, choices=(1, 2), default=1)
    args = parser.parse_args()
    args.hub, args.out, args.models = (path.resolve() for path in (args.hub, args.out, args.models))
    if digest(args.models) != ARCHIVE_SHA256:
        parser.error("Use the archived a08 model delivery")
    args.out.mkdir(parents=True)
    fixture_map = {c["seed"]: c for c in competition_cases("development") if c["variant"] == args.release}
    blocker = {"north": BLOCKER, "blocked": {**BLOCKER, "center_m": [.74, .86]}, "clear": None}[args.obstacle]
    cases = [{**fixture_map[seed], "collect_data": False, "radar_blocker": blocker} for seed in (args.seed or [5000])]
    policies = args.policy or ["strict", "fused"]
    code = {name: digest(SIM / name) for name in (
        "mission_round.py", "mission_judge.py", "r35_campaign.py", "r35_camera_xy.py",
        "r35_nav.py", "r35_radar.py", "workcell/flat_placement_trial.py",
    )}
    plan = {"model_zip_sha256": ARCHIVE_SHA256, "onnx_sha256": {k: x[1] for k, x in WEIGHTS.items()},
            "code_sha256": code, "cases": cases, "policies": policies, "models": args.models_to_run,
            "conditions": {"camera": "R34 downward side camera, 640x360, AI2D-compatible preprocessing",
                           "radar": "360-degree 2D planar cylinder ranging, 240 beams, max range 1.6 m",
                           "controls": "0.12 s virtual tick; known start, incremental encoder, gyro yaw"},
            }
    write_json(args.out / "manifest.json", plan)
    assessment = {"cases": {}, "paired_models": len(set(args.models_to_run)) == 2}
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        work = [pool.submit(run_case, args, case, model, policy)
                for case in cases for policy in policies for model in args.models_to_run]
        for future in work:
            name, summary = future.result()
            assessment["cases"][name] = summary
            write_json(args.out / "comparison.json", assessment)
    return int(any(result["result"] == "INFRA_ERROR" for result in assessment["cases"].values()))


if __name__ == "__main__":
    sys.exit(main())
