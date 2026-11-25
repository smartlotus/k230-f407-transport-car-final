"""Score the observed outputs of a complete round without controlling the plant."""

import math

from core.task_parser import parse_task
from core.task_planner import build_execution_steps
from road_metrics import RoadJudge
from round_plan import _sweep
from route_control import angle_delta, workcell_dock


def path_samples(motion, events):
    for leg in motion:
        previous = leg["integrated_start"]
        for sample in leg["samples"]:
            point = sample["integrated_pose"]
            corrected = (*point[:2], previous[2] + angle_delta(point[2], previous[2]))
            for pose in _sweep([(previous, corrected)], .280, .295):
                yield sample["tick"], pose
            previous = corrected
    for event in events:
        for scan in event["result"].get("scans", []):
            for row in scan["trace"]:
                if row["event"] != "BASE_VELOCITY":
                    continue
                receipt = row["receipts"][-1]
                for pose in _sweep([receipt["feedback"]["base_sweep_m_rad"]], .280, .295):
                    yield f"workcell:{receipt['action_id']}", pose


def material_checks(report, task):
    expected_steps = [{**step.as_dict(), "preconditions": list(step.preconditions)}
                      for step in build_execution_steps(task, 3)]
    execution = report["events"]
    ordered = [row["intent"] for row in execution] == expected_steps
    expected_slot = task.color_to_buffer_slot
    state = report["last_material_state"]
    colors = {}
    for color, slot in expected_slot.items():
        lower, upper = (state[f"{batch}-{color}"] for batch in (1, 2))
        center = (-1.125, (slot - 2) * .15)
        errors = [1000 * math.dist(item["xyz_m"][:2], center) for item in (lower, upper)]
        separation = 1000 * (upper["xyz_m"][2] - lower["xyz_m"][2])
        valid = (all(item["present_in_scene"] for item in (lower, upper))
                 and max(errors) <= 12 and abs(separation - 60) <= 2)
        colors[color] = {"slot": slot, "error_xy_mm": errors, "layer_height_mm": separation, "observed": valid}
    return ordered, colors


def misplaced_releases(events):
    unsafe = []
    for row in events:
        step, result = row["intent"], row["result"]
        if step["action"] != "PLACE":
            continue
        if "release" in result:
            if result["color"] != step["target_color"] or result["score"]["observed_slot"] != step["target_slot"]:
                unsafe.append(row["index"])
        elif result.get("jaw_released") and (
                not result.get("same_color") or result.get("lower_slot_error_mm", float("inf")) > 8):
            unsafe.append(row["index"])
    return unsafe


def judge_round(hub, report):
    task = parse_task(report["case"]["task"])
    route = report["motion"]
    fixtures = report.get("field_fixture_geometry")
    # Dynamic fixtures enter the independent judge at their recorded simulation tick.
    dynamic = bool(fixtures and any("active_from_tick" in item for item in fixtures))
    judges = {} if dynamic else {None: RoadJudge(hub, fixtures)}
    last_tick = 0
    sample_count = 0
    first_violation = None
    wrong_start_zone = None
    start_side = 1 if report["case"]["start_id"] == "START_1" else -1
    for tick, pose in path_samples(route, report["events"]):
        key = None
        if dynamic:
            if isinstance(tick, int):
                last_tick = tick
            key = tuple(i for i, item in enumerate(fixtures) if item.get("active_from_tick", 0) <= last_tick)
            if key not in judges:
                judges[key] = RoadJudge(hub, [fixtures[i] for i in key])
        check = judges[key].footprint(pose, allow_blue=True)
        sample_count += 1
        if first_violation is None and (check["collision"] or check["out_of_mask"] or check["forbidden_pixels"]):
            first_violation = {"tick": tick, "pose": pose, **check}
        if wrong_start_zone is None and check.get("blue_pixels") and pose[1] * start_side < 0:
            wrong_start_zone = {"tick": tick, "pose": pose}
    origin = workcell_dock(report["case"]["start_id"])
    end = route[-1]["samples"][-1]["integrated_pose"] if route else None
    return_mm = 1000 * math.dist(end[:2], origin[:2]) if end else None
    started_stowed = bool(route) and not route[0]["samples"][0]["arm_deployed"]
    result, events = report["result"], report["events"]
    ordered, stacks = material_checks(report, task)
    issued = [row for row in report["actuation"] if row.get("wire")]
    for event in events:
        result_step = event["result"]
        issued.extend(row for scan in result_step.get("scans", []) for row in scan["trace"] if row.get("wire"))
        issued.extend(row for row in result_step.get("carrier", {}).get("events", []) if row.get("wire"))
    used_ids = [row["receipts"][-1]["action_id"] for row in issued]
    base_receipts = [row["receipts"][-1] for row in report["actuation"] if row.get("event") == "BASE_VELOCITY"]
    count_by_receipt = {
        "picks": sum(row["accepted"] and row["intent"]["action"] == "PICK" for row in events),
        "places": sum(row["accepted"] and row["intent"]["action"] == "PLACE" for row in events),
    }
    observed = result.get("display", {})
    stowed = report.get("stowed_extent", {}).get("span_mm")
    clearance = report.get("travel_clearance")
    tops = [fixture["top_m"] for fixture in fixtures] if fixtures else report.get("field_fixture_top_m", {}).values()
    tallest = max(tops, default=float("inf"))
    vision_frames = report.get("road_frames", [])
    unsafe = misplaced_releases(events)
    checks = {
        "finished": result["status"] == "FINISHED" and result.get("decoded") == task.payload,
        "full_task_order": ordered,
        "all_material_moves_confirmed": count_by_receipt == {"picks": 12, "places": 12},
        "display_matches_confirmed_receipts": observed == {"task_code": task.payload, **count_by_receipt},
        "three_color_matching_stacks": all(row["observed"] for row in stacks.values()),
        "empty_carrier": not report["held_at_exit"] and not report["bay_state_at_exit"],
        "base_route_safe": sample_count > 0 and first_violation is None and wrong_start_zone is None,
        "travel_gripper_clears_fixed_obstacle_tops": clearance is not None and clearance["gripper_lowest_m"] > tallest,
        "route_had_fresh_camera_correction": any(
            row["observation"]["status"] != "UNKNOWN" and abs(row["lateral_correction_mps"]) > 1e-8
            for row in vision_frames
        ),
        "return_to_original_start": return_mm is not None and return_mm <= 8
                                    and route[-1]["to"][0] == report["case"]["start_id"],
        "stowed_departure": (started_stowed and (report["departure_deploy_distance_m"] or 0) >= .040
                             and stowed is not None and all(x <= bound for x, bound in zip(stowed, (300, 300, 400)))),
        "no_repeated_action_ids": len(used_ids) == len(set(used_ids)),
        "no_wrong_color_or_slot_release": not unsafe,
        "cargo_not_gripped_during_cross_site_motion": bool(base_receipts) and all(
            receipt["feedback"].get("held") is False for receipt in base_receipts
        ),
    }
    joint = report.get("navigation_sensors")
    scope = "Gray-map waypoints with RGB feedback on the north straight; scene-derived fixtures checked separately"
    if joint:
        checks.pop("route_had_fresh_camera_correction")
        checks["vision_xy_changed_motion"] = joint["motion_effect_ticks"] > 0
        checks["radar_supplied_range_returns"] = any(row["returns"] for row in joint["radar_scans"])
        checks["radar_detected_blocked_route"] = bool(joint["reroutes"]) if dynamic else True
        scope = "CameraXY position feedback, range-based routing, independent timed footprint and cargo judge"
    return {"gate_pass": all(checks.values()), "checks": checks, "first_nav_violation": first_violation,
            "wrong_start_zone": wrong_start_zone,
            "swept_body_samples": sample_count, "return_error_mm": return_mm, "stacks": stacks,
            "material_counts": count_by_receipt, "wrong_release_steps": unsafe,
            "road_frames": len(vision_frames),
            "scope": scope}
