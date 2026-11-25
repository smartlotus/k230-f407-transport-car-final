"""Summarize rule components and compare two completed simulation attempts."""

import argparse
import math
from pathlib import Path
import sys

from campaign_ledger import digest, read_json, write_json


TRANSPORT = Path(__file__).resolve().parents[2] / "k230_transport_mvp"
sys.path.insert(0, str(TRANSPORT))
from core.task_parser import parse_task
from core.task_planner import build_execution_steps
from vision.placement_score import RING_POINTS


def planar_scores(report):
    plan = build_execution_steps(parse_task(report["case"]["task"]), 3)
    events = {row["index"]: row for row in report["events"]}
    rows = []
    for index, step in enumerate(plan, 1):
        if step.action != "PLACE" or (step.dest_station == "BUFFER" and step.layer == 2):
            continue
        event = events.get(index)
        result = event["result"] if event else {}
        measured = result.get("score", {})
        points = measured.get("official_points")
        if measured and result.get("color") != step.target_color:
            points = 0
        if points is not None and not (
                type(points) is int and (points == 0 or RING_POINTS.get(measured.get("scoring_zone")) == points)):
            raise ValueError(f"Planar ring score disagrees with table at step {index}")
        rows.append({"step": index, "station": step.dest_station, "batch": step.batch,
                     "color": step.target_color, "commanded_slot": step.target_slot,
                     "observed_slot": measured.get("observed_slot"), "ring": measured.get("scoring_zone"),
                     "points": points, "evidence": measured.get("reason") or ("NOT_ATTEMPTED" if not event
                                                                             else "NO_PLACEMENT_MEASUREMENT")})
    return rows


def estimated_clock(report):
    """Keep the declared simulated timing model separate from measured host time."""
    navigation = report.get("simulated_navigation_s")
    motion = report["motion"]
    if navigation is None or not motion or not motion[-1]["samples"]:
        return {"simulated_navigation_s": navigation, "modelled_round_s": None}
    last_nav_tick = motion[-1]["samples"][-1]["tick"]
    if last_nav_tick <= 0:
        return {"simulated_navigation_s": navigation, "modelled_round_s": None}
    raw_arrivals = iter(round(row["samples"][-1]["tick"] * navigation * 1000 / last_nav_tick)
                        for row in motion if row["to"][0] == "RAW" and row["from"][0] != "RAW"
                        and row["arrival_verified"])
    raw_wait_and_work_ms = 0
    tray_ready_ms = 0
    last_batch = None
    for row in report["events"]:
        scans = row["result"].get("scans")
        if not scans:
            continue
        batch = row["intent"]["batch"]
        if batch != last_batch:
            last_batch = batch
            arrival = next(raw_arrivals, None)
            if arrival is None:
                return {"simulated_navigation_s": navigation, "modelled_round_s": None}
        baseline = max(tray_ready_ms, arrival)
        tray_ready_ms = scans[-1]["ended_ms"] + (1200 if "carrier" in row["result"] else 0)
        if tray_ready_ms < baseline:
            raise ValueError(f"Turntable clock preceded the admission baseline at step {row['index']}")
        raw_wait_and_work_ms += tray_ready_ms - baseline
    sizes = [row["receipts"][-1]["sequence"] for row in report["actuation"] if row.get("wire")]
    workcell_events = max(sizes, default=0) - last_nav_tick
    if workcell_events < 0:
        raise ValueError("Workcell sequence shorter than integrated navigation")
    workcell_s = workcell_events * .1
    return {"simulated_navigation_s": navigation, "turntable_wait_and_transfer_s": raw_wait_and_work_ms / 1000,
            "other_workcell_control_slots_s": round(workcell_s, 6),
            "modelled_round_s": round(navigation + workcell_s + raw_wait_and_work_ms / 1000, 6),
            "model": "Navigation integration + tray windows/transfers from cross-site arrival + 0.1 s per other controller slot"}


def summarize(path, limit_s=None):
    trace = read_json(path / "round-run.json")
    metrics = read_json(path / "round-metrics.json")
    wall = read_json(path / "execution.json")["wall_seconds"]
    clock = estimated_clock(trace)
    rows = planar_scores(trace)
    scored = [row["points"] for row in rows if row["points"] is not None]
    complete = metrics["gate_pass"]
    safe = all(metrics["checks"].get(gate, False) for gate in (
        "base_route_safe", "no_repeated_action_ids", "no_wrong_color_or_slot_release",
        "cargo_not_gripped_during_cross_site_motion", "travel_gripper_clears_fixed_obstacle_tops"))
    elapsed = clock["modelled_round_s"]
    return {
        "case": trace["case"], "trace_sha256": digest(path / "round-run.json"),
        "complete": complete, "safe": safe, "correct_transfers": metrics["material_counts"],
        "same_color_stacks": sum(row["observed"] for row in metrics["stacks"].values()),
        "original_start_confirmed": metrics["checks"]["return_to_original_start"],
        "qr_confirmed": trace["result"].get("decoded") == trace["case"]["task"],
        "planar": {"known_points": sum(scored), "scored_placements": len(scored),
                   "planned_placements": len(rows), "maximum_points": len(rows) * RING_POINTS[1], "rows": rows},
        "official_total_points": None, "wall_seconds": wall, **clock,
        "assumed_limit_s": limit_s, "within_assumed_limit": elapsed <= limit_s
        if elapsed is not None and limit_s is not None else None,
    }


def rank(row):
    handled = sum(row["correct_transfers"].values())
    elapsed = row["modelled_round_s"]
    return (row["safe"], row["complete"] and row["within_assumed_limit"] is not False, handled,
            row["same_color_stacks"], row["planar"]["known_points"],
            -elapsed if row["complete"] and elapsed is not None else -math.inf)


def compare(first, second, limit_s=None):
    attempts = [summarize(path, limit_s) for path in (first, second)]
    ignored = {"seed", "key", "collect_data"}
    fixtures = [{key: value for key, value in row["case"].items() if key not in ignored} for row in attempts]
    if fixtures[0] != fixtures[1] or attempts[0]["case"]["seed"] == attempts[1]["case"]["seed"]:
        raise ValueError("Use the same scene, controller and release variant with different attempt seeds")
    ranks = [rank(row) for row in attempts]
    preferred = None if ranks[0] == ranks[1] or not any(row["safe"] for row in attempts) else 1 + int(ranks[1] > ranks[0])
    return {
        "comparison": "Simulated two-attempt ranking; official overall score remains unknown",
        "ranking_order": ["safe", "complete within assumed limit", "correct transfers",
                          "same-color stacks", "planar ring points", "shorter modelled completed time"],
        "preferred_attempt": preferred,
        "attempts": attempts,
    }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--first", type=Path, required=True)
    cli.add_argument("--second", type=Path, required=True)
    cli.add_argument("--out", type=Path, required=True)
    cli.add_argument("--assumed-limit-s", type=float)
    args = cli.parse_args()
    if args.out.exists():
        cli.error("Select a new report path")
    if args.assumed_limit_s is not None and (not math.isfinite(args.assumed_limit_s) or args.assumed_limit_s <= 0):
        cli.error("Use a finite positive simulation limit")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    write_json(args.out, compare(args.first, args.second, args.assumed_limit_s))
