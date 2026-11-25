"""Independently verify R35 sensor traces and score paired and shared-frame evidence."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct

from actuator_loop import decode
from campaign_ledger import digest, read_json, write_json
from r35_camera_xy import CameraXY, WEIGHTS
from route_control import workcell_dock


def pose_before_ticks(report):
    initial = struct.unpack("fff", struct.pack("fff", *workcell_dock(report["case"]["start_id"])))
    by_tick = {0: initial}
    for leg in report["motion"]:
        previous = leg["integrated_start"]
        for row in leg["samples"]:
            by_tick[row["tick"]] = previous
            previous = row["integrated_pose"]
        by_tick[leg["samples"][-1]["tick"] + 1] = previous
    return by_tick


def circle_distance(body, angle, fixture):
    x, y, heading = body
    cx, cy = fixture["center_m"]
    dx, dy = cx - x, cy - y
    r = fixture["radius_m"]
    c, s = math.cos(angle + heading), math.sin(angle + heading)
    projection = dx * c + dy * s
    squared = projection * projection - (dx * dx + dy * dy - r * r)
    if squared < -1e-12 or projection < 0:
        return math.inf
    return max(0., projection - math.sqrt(max(0., squared)))


def audit_radar(report):
    nav = report["navigation_sensors"]
    pose_by_tick = pose_before_ticks(report)
    fixtures = report["field_fixture_geometry"]
    ranges, blocker_ranges, traces = 0, {}, {}
    for frame in nav["radar_scans"]:
        tick = frame["tick"]
        active = [f for f in fixtures if f.get("active_from_tick", 0) <= tick]
        body = pose_by_tick[tick]
        modeled_returns = {}
        for i in range(frame["beams"]):
            angle = math.tau * i / frame["beams"]
            hits = [(circle_distance(body, angle, f), f) for f in active]
            nearest, target = min(hits, key=lambda x: x[0], default=(math.inf, None))
            if nearest < 1.60:
                modeled_returns[i] = nearest
                if "active_from_tick" in target:
                    blocker_ranges[tick] = min(nearest, blocker_ranges.get(tick, math.inf))
        actual = {round(angle * frame["beams"] / math.tau): distance for angle, distance in frame["returns"]}
        if set(modeled_returns) != set(actual) or any(
            abs(expected - actual[i]) > 1e-7 for i, expected in modeled_returns.items()
        ):
            raise ValueError(f"Radar ray mismatch at tick {tick}")
        ranges += len(actual)
        traces[tick] = frame
    valid_reroutes = []
    for event in nav["reroutes"]:
        tick = event["tick"]
        scan = traces[tick]
        estimate = scan["estimated_body_pose"]
        x, y, yaw = (estimate[k] for k in ("x_m", "y_m", "yaw_rad"))
        expected = [(x + distance * math.cos(angle + yaw), y + distance * math.sin(angle + yaw))
                    for angle, distance in scan["returns"]]
        measured = event["ray_hit_points_m"]
        if (len(expected) != len(measured) or any(math.dist(a, b) > 1e-7 for a, b in zip(expected, measured))
                or tick not in blocker_ranges):
            raise ValueError(f"Reroute was not supported by fresh blocker measurements at tick {tick}")
        valid_reroutes.append(tick)
    zero_terminal_command = None
    if nav["stops"]:
        last = next(row for row in reversed(report["actuation"]) if row.get("event") == "BASE_VELOCITY")
        command = decode(last["wire"].encode("ascii") + b"\n", "COMMAND")
        zero_terminal_command = (all(value == 0. for value in command["values"].values())
                                 and last["receipts"][-1]["feedback"]["moving"] is False)
        if not zero_terminal_command:
            raise ValueError("HOLD has no terminal zero-velocity receipt")
    return {
        "scans": len(traces), "returns": ranges, "blocker_observed_ticks": sorted(blocker_ranges),
        "reroute_ticks_with_direct_blocker_returns": valid_reroutes,
        "nearest_blocker_at_reroute_m": {str(tick): blocker_ranges[tick] for tick in valid_reroutes},
        "zero_terminal_command": zero_terminal_command,
    }


def audit_physics(case, report):
    settled = []
    for event in report["events"]:
        result = event["result"]
        receipt = result.get("receipt", {})
        if result["status"] != "STACKED" or receipt.get("variant") != "rigid":
            continue
        file = case / event["artifacts"] / receipt["physics_report"]
        physics = read_json(file)
        trace = physics["release"]
        if (not receipt["stable"] or not trace["stable"] or len(trace["trace"]) < 2 or
                trace["contact_fraction_final"] != receipt["contact_fraction_final"]):
            raise ValueError(f"Rigid release proof differs at {file}")
        settled.append({"step": event["index"], "mujoco_version": physics["mujoco_version"],
                        "sample_count": len(trace["trace"]), "sha256": digest(file)})
    if report["case"]["variant"] == "rigid" and report["result"]["status"] == "FINISHED" and len(settled) != 3:
        raise ValueError("Finished rigid round has fewer than 3 physically settled stacks")
    return settled


def quantify(data):
    if not data:
        return {"n": 0, "median_mm": None, "p95_mm": None}
    return {"n": len(data), "median_mm": statistics.median(data),
            "p95_mm": sorted(data)[math.ceil(.95 * len(data)) - 1]}


def navigation_error(report):
    actual = pose_before_ticks(report)
    estimated = {row["tick"]: row["estimated_pose"][:2] for leg in report["motion"] for row in leg["samples"]}
    rows = [row for row in report["navigation_sensors"]["vision_observations"] if row["tick"] in estimated]
    encoder = quantify([1000 * row["body_encoder_error_m"] for row in rows])
    controller = quantify([1000 * math.dist(estimated[row["tick"]], actual[row["tick"]][:2]) for row in rows])
    return {"matched_capture_ticks": len(rows), "encoder_only_on_same_ticks": encoder,
            "actual_controller_pose_on_same_ticks": controller}


def equal_frame_comparison(report, archive, case):
    rows = report["navigation_sensors"]["vision_observations"]
    found = {}
    for name in WEIGHTS:
        model = CameraXY(archive, name)
        errors, local_errors = [], []
        for row in rows:
            leaf = row["image"].replace(chr(92), "/").rsplit("/", 1)[-1]
            image = case / "frames" / leaf
            if not image.is_file():
                image = Path(row["image"])
            if digest(image) != row["image_sha256"]:
                raise ValueError(f"Frame identity differs at {row['tick']}")
            result = model.observe(image, row["tick"], row["encoder_prior_camera_m"])
            truth = row["observed_truth_camera_m"]
            errors.append(1000 * math.dist(result["raw_camera_xy_m"], truth))
            if result["conditioned_camera_xy_m"] is not None:
                local_errors.append(1000 * math.dist(result["conditioned_camera_xy_m"], truth))
        found[name] = {"global": quantify(errors), "prior_conditioned": quantify(local_errors),
                       "inside_85mm_global": sum(error <= 85 for error in errors)}
    return found


def audit(roots, archive):
    combined = {"runs": {}, "same_image_sequence": {}, "comparisons": []}
    for base in roots:
        campaign = read_json(base / "comparison.json")["cases"]
        manifest = read_json(base / "manifest.json")
        for key, summary in campaign.items():
            case = base / key
            ident = f"{base.name}/{key}"
            if "run_sha256" not in summary:
                combined["runs"][ident] = summary
                continue
            run_file = case / "round-run.json"
            if digest(run_file) != summary["run_sha256"] or digest(case / "round-metrics.json") != summary["metrics_sha256"]:
                raise ValueError(f"Receipt hash differs for {ident}")
            report = read_json(run_file)
            audit_result = audit_radar(report)
            if audit_result["scans"] != summary["radar_scans"] or audit_result["returns"] != summary["range_returns"]:
                raise ValueError(f"Radar tally differs for {ident}")
            case_bytes = json.dumps(report["case"], sort_keys=True).encode()
            combined["runs"][ident] = {"summary": summary, "case_sha256": hashlib.sha256(case_bytes).hexdigest(),
                                         "model_zip_sha256": manifest["model_zip_sha256"], "radar_audit": audit_result,
                                         "rigid_release_evidence": audit_physics(case, report),
                                         "navigation_position_error": navigation_error(report)}
            if (report["navigation_sensors"]["policy"] == "fused" and report["result"]["status"] == "FINISHED"
                    and report["navigation_sensors"]["model"] == "cnn1"):
                combined["same_image_sequence"][ident] = equal_frame_comparison(report, archive, case)
    for base in roots:
        campaign = read_json(base / "comparison.json")["cases"]
        for key in [k for k in campaign if k.endswith("-cnn1") and k[:-4] + "tcn4" in campaign]:
            left = combined["runs"][f"{base.name}/{key}"]
            right = combined["runs"][f"{base.name}/{key[:-4]}tcn4"]
            if "case_sha256" not in left or "case_sha256" not in right:
                continue
            if left["case_sha256"] != right["case_sha256"]:
                raise ValueError(f"Pair differs in scenario identity for {key}")
            combined["comparisons"].append({
                "campaign": base.name, "case": key[:-5], "shared_scene_sha256": left["case_sha256"],
                "both_returned_with_all_checks": all(r["summary"]["gate_pass"] for r in (left, right)),
                "both_safe_stops": all(r["summary"]["result"] == "HOLD" and
                                       r["summary"]["first_nav_violation"] is None and
                                       r["radar_audit"]["zero_terminal_command"] is True for r in (left, right)),
            })
    return combined


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("campaigns", nargs="+", type=Path)
    args = parser.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    write_json(args.out, audit(args.campaigns, args.models))
