"""Local subprocess entry point for one R3 campaign case."""

import argparse
from pathlib import Path
import subprocess
import sys

from assets import asset_path, replay_dir
from campaign_ledger import digest, read_json, write_json


SIM = Path(__file__).resolve().parent
TRANSPORT = SIM.parents[1] / "k230_transport_mvp"
sys.path.insert(0, str(TRANSPORT))


def run_command(command, out, name, cwd=None):
    with (out / f"{name}.log").open("w", encoding="utf-8") as log:
        result = subprocess.run(command, cwd=cwd, stdout=log, stderr=subprocess.STDOUT, check=False)
    return result.returncode


def baseline(_case, hub, out, _blender):
    from mission_vision import run
    from perception import load_session, ROAD_SHA, TOP_SHA

    folder = replay_dir(hub)
    load_session(asset_path(hub, "road_onnx"), ROAD_SHA)
    model = asset_path(hub, "topface_onnx")
    if digest(model) != TOP_SHA:
        raise ValueError("TopFace ONNX identity mismatch")
    result = run(hub, folder)
    tests = run_command(
        [sys.executable, "-B", "-m", "unittest", "discover", "-s", "tests",
         "-p", "test_workflow_session.py", "-v"],
        out, "workflow-tests", TRANSPORT,
    )
    old = read_json(folder / "mission_vision.json")
    write_json(out / "baseline.json", {
        "scores": result["scores"], "reference_scores": old["scores"],
        "equal_scores": result["scores"] == old["scores"], "unit_test_exit_code": tests,
        "source_frames": {p.name: digest(p) for p in sorted((folder / "mission_camera").glob("*.png"))},
        "road_onnx_sha256": ROAD_SHA, "topface_onnx_sha256": TOP_SHA,
        "scope": "Frozen R2 rendered workcell observations and existing workflow tests",
    })
    return verdict(result["scores"] == old["scores"] == {"ON_TARGET": 24, "OFF_TARGET": 0, "HOLD": 0}
                   and tests == 0, "Baseline observations or workflow tests regressed")


def verdict(passed, reason):
    return {"status": "PASS" if passed else "FAIL", "reason": None if passed else reason}


def blender_case(blender, script, hub, out, extra=()):
    command = [str(blender), "-b", "--factory-startup", "--python-exit-code", "1",
               "--python", str(SIM / script), "--", "--hub", str(hub), "--out", str(out), *extra]
    if run_command(command, out, "blender"):
        raise RuntimeError(f"Blender {script} failed. Read the case's blender.log.")


def write_qr_texture(out, payload):
    import cv2
    import numpy as np

    if payload:
        modules = cv2.QRCodeEncoder_create().encode(payload)
        modules = np.pad(modules, 4, constant_values=255)
        image = cv2.resize(modules, (512, 512), interpolation=cv2.INTER_NEAREST)
    else:
        image = np.full((512, 512), 255, dtype=np.uint8)
    (out / "texture.png").write_bytes(cv2.imencode(".png", image)[1].tobytes())


def scenario(case, hub, out, blender):
    import cv2
    import numpy as np
    from core.task_parser import parse_task
    from core.types import ValidationError
    from sim.run_workflow import run_workflow

    payload = case["payload"]
    write_qr_texture(out, payload)
    blender_case(blender, "render_scenario_qr.py", hub, out, ("--case", str(out / "case.json")))
    pixels = cv2.imdecode(np.fromfile(out / "qr.png", dtype=np.uint8), cv2.IMREAD_COLOR)
    if pixels is None:
        raise ValueError("QR render did not decode as a PNG")
    decoded = cv2.QRCodeDetector().detectAndDecode(pixels)[0]
    state = "HOLD_NO_QR"
    observations = {"expected_payload": payload, "decoded": decoded, "submissions": 0,
                    "camera": "front Blender pinhole", "world_model": "R2 fixed gray field"}
    if decoded:
        try:
            parse_task(decoded)
        except ValidationError as exc:
            state = "HOLD_INVALID_TASK"
            observations["rejection"] = str(exc)
        else:
            result = run_workflow(decoded, start_id=case["start_id"])
            write_json(out / "workflow.json", result)
            summary = result["summary"]
            groups = case["layout_task"].split("+")
            expected_slots = dict(zip(map(int, groups[0]), map(int, groups[1])))
            actual_slots = {
                row["color"]: row["slot"] for row in result["transitions"]
                if row["dest"] == "BUFFER" and row["batch"] == 2
            }
            passed = (result["field_complete"] and summary["status"] == "DONE"
                      and summary["station"] == case["start_id"] and expected_slots == actual_slots
                      and summary["counters"] == {"picks": 12, "placements": 12})
            state = "COMPLETE" if passed else "WORKFLOW_FAILED"
            observations.update(submissions=result["controller_submissions"],
                                expected_stack_slots=expected_slots, actual_stack_slots=actual_slots,
                                counters=summary["counters"], end=summary["station"])
    observations.update(state=state, expected_state=case["expected"])
    if not (out / "workflow.json").exists():
        write_json(out / "workflow.json", {"status": state, "controller_submissions": 0})
    write_json(out / "observations.json", observations)
    return verdict(state == case["expected"] and decoded == payload, "Unexpected QR or task result")


def physics_sweep(case, hub, out, _blender):
    cad = asset_path(hub, "cad_receipt")
    if case.get("probe") == "moving_fingers":
        command = [sys.executable, "-B", str(SIM / "workcell" / "physical_release.py"),
                   "--cad-receipt", str(cad), "--out", str(out / "stack_contact.json")]
        if run_command(command, out, "mujoco"):
            raise RuntimeError("Moving-finger contact trial failed to run")
        actual = read_json(out / "stack_contact.json")
        return verdict(actual["gate_pass"], "Moving-finger stability controls missed their expected outcomes")
    command = [sys.executable, "-B", str(SIM / "stack_contact.py"), "--cad-receipt", str(cad),
               "--output", str(out / "stack_contact.json")]
    if run_command(command, out, "mujoco"):
        raise RuntimeError("Independent MuJoCo trial failed to run")
    actual = read_json(out / "stack_contact.json")
    reference = read_json(replay_dir(hub) / "stack_contact.json")
    return verdict(actual == reference, "MuJoCo sweep diverges from frozen R2 reference")


def recovery_probe(_case, _hub, out, _blender):
    command = [sys.executable, "-B", "-m", "unittest", "-v", "test_campaign_recovery"]
    code = run_command(command, out, "recovery-tests", SIM)
    return verdict(code == 0, "Recovery probe failed")


def rig_trial(_case, hub, out, blender):
    blender_case(blender, "rig_trial.py", hub, out)
    result = read_json(out / "rig.json")
    return verdict(result["gate_pass"], "Gripper transform, clearance, or occlusion check failed")


def road_observe(_case, hub, out, blender):
    from road_metrics import observation_report

    blender_case(blender, "road_trial.py", hub, out, ("--python", sys.executable, "--mode", "observe"))
    result = observation_report(hub, out / "road_observations.json")
    write_json(out / "metrics.json", result)
    return verdict(result["gate_pass"], "A right-boundary observation missed its expected result")


def drive_trial(_case, hub, out, blender, road_adapter=None):
    from road_metrics import drive_report

    options = ("--python", sys.executable, "--mode", "drive", "--case", str(out / "case.json"))
    if road_adapter:
        options += ("--road-adapter", str(road_adapter))
    blender_case(blender, "road_trial.py", hub, out, options)
    result = drive_report(hub, out / "road_drive.json")
    write_json(out / "metrics.json", result)
    return verdict(result["gate_pass"], "The paired road-control case missed a development gate")


def alignment_trial(_case, hub, out, blender):
    blender_case(blender, "workcell/blender_align.py", hub, out, ("--python", sys.executable))
    result = read_json(out / "alignment.json")
    return verdict(result["gate_pass"], "An alignment case missed its workcell gate")


def grasp_trial(_case, hub, out, blender):
    blender_case(blender, "workcell/grasp_trial.py", hub, out, ("--python", sys.executable))
    result = read_json(out / "grasp.json")
    return verdict(result["gate_pass"], "A fresh-observation grip or trial-lift case missed its gate")


def carrier_trial(case, hub, out, blender):
    args = ("--python", sys.executable)
    if "timed" in case:
        args += ("--timed", case["timed"])
    blender_case(blender, "workcell/carrier_trial.py", hub, out, args)
    result = read_json(out / "carrier.json")
    count = result["picked_after_storage"]
    images = all((out / f"bay-{slot}.png").is_file() for slot in range(1, count + 1))
    return verdict(result["gate_pass"] and images, "Tray or carrier trial missed a motion, timing, or receipt gate")


def flat_trial(case, hub, out, blender):
    args = ("--python", sys.executable, *case["flags"])
    blender_case(blender, "workcell/flat_placement_trial.py", hub, out, args)
    evidence = read_json(out / "flat_placement.json")
    result = evidence["result"]
    status, expected = result["status"], case["expected"]
    evidence_confirmed = False
    if expected == "HOLD":
        evidence_confirmed = result.get("reason") == case["reason"] and not any(
            row["event"] == "JAW_MOVE" for row in evidence["trace"]
        )
        if case["key"] == "flat-wrong-digit":
            observed = [ring["read_slot"] for row in evidence["trace"] if row["event"] == "RING_RGB"
                        for ring in row["observation"]["rings_in_window"]]
            evidence_confirmed = evidence_confirmed and observed == [1]
    elif expected == "REFUSED_SCORE":
        score = result.get("score", {})
        evidence_confirmed = score.get("official_points") == 0 and score.get("reason") == case["reason"]
    elif expected == "PLACED":
        score = result.get("score", {})
        evidence_confirmed = (score.get("official_points", 0) > 0 and score["center_error_mm"] <= 8
                              and (out / result["witness"]).is_file())
    else:
        steps = result.get("results", [])
        evidence_confirmed = (
            len(steps) == 6 and result["final_bays"] == [1, 2, 3]
            and [step["status"] for step in steps] == ["PLACED"] * 3 + ["RETRIEVED"] * 3
            and [step["color"] for step in steps] == [1, 5, 6] * 2
            and all(step["score"]["center_error_mm"] <= 8 and (out / step["witness"]).is_file()
                    for step in steps[:3])
        )
    return verdict(status == expected and evidence_confirmed, "Flat placement or retrieval missed its independent gate")


def stack_trial(case, hub, out, blender):
    variant, fault, expected = (case[key] for key in ("variant", "fault", "expected"))
    args = ("--python", sys.executable, "--variant", variant, "--fault", fault)
    blender_case(blender, "workcell/stack_trial.py", hub, out, args)
    data = read_json(out / "stack_trial.json")
    geometry = (data["first_layer"]["status"] == "PLACED" and data["variant"] == variant
                and data["status"] == expected)
    if expected == "HOLD":
        geometry = geometry and not data["jaw_released"] and data["reason"] is not None
        if fault == "wrong-color":
            geometry = geometry and data["reason"] == "OBSERVED_COLOR_MISMATCH"
    else:
        geometry = geometry and data["jaw_released"] and (out / data["post_withdrawal_rgb"]).is_file()
        if expected == "STACKED":
            geometry = geometry and data["same_color"] and abs(data["final_height_difference_mm"] - 60) <= 2
        if variant == "rigid":
            simulation = read_json(out / data["receipt"]["physics_report"])["release"]
            geometry = geometry and simulation["stable"] == (expected == "STACKED") and bool(simulation["trace"])
    return verdict(geometry, "Stack release missed its color, slot, or settling gate")


def development_round(case, hub, out, blender, road_adapter=None):
    from mission_judge import judge_round

    write_qr_texture(out, case["task"])
    options = ("--python", sys.executable, "--case", str(out / "case.json"))
    if road_adapter:
        options += ("--road-adapter", str(road_adapter))
    blender_case(blender, "mission_round.py", hub, out, options)
    result = read_json(out / "round-run.json")
    metrics = judge_round(hub, result)
    write_json(out / "round-metrics.json", metrics)
    if case.get("frame_faults"):
        rows = result["road_frames"]
        ids = [row["frame_id"] for row in rows]
        checks = {"increasing_frame_ids": ids == sorted(set(ids)),
                  "fault_is_not_used": all(row["observation"]["status"] == "UNKNOWN"
                                           and row["lateral_correction_mps"] == 0.
                                           for row in rows if row["injected_fault"]),
                  "receipt_cache_bounded": result["receipt_cache_entries"] <= 15000}
        write_json(out / "soak-metrics.json", {
            "checks": checks, "navigation_seconds": result["simulated_navigation_s"],
            "latest_tray_clock_ms": result["latest_tray_clock_ms"],
            "receipt_cache_entries": result["receipt_cache_entries"],
            "frames": len(rows), "dropped": sum(row["injected_fault"] == "DROP" for row in rows),
            "delayed": sum(row["injected_fault"] == "DELAY" for row in rows),
        })
        if not all(checks.values()):
            metrics["gate_pass"] = False
            metrics["checks"].update(checks)
            write_json(out / "round-metrics.json", metrics)
    if case.get("compact_frames"):
        from frame_retention import retain

        retain(out, case)
    reason = result["result"].get("reason") or ", ".join(name for name, ok in metrics["checks"].items() if not ok)
    return verdict(metrics["gate_pass"], reason)


def qualify_road_candidate(hub, episodes, out, blender, report):
    """Advance a frame-eligible road head through actual rendered controller rollouts."""
    from scenario_catalog import drive_cases

    candidate = out / "adapter" / "candidate.npz"
    trials = out / "candidate-validation"
    trials.mkdir()
    checks = {}
    for case in drive_cases():
        reference = episodes / case["key"] / "metrics.json"
        if not reference.is_file():
            continue
        dest = trials / case["key"]
        dest.mkdir()
        write_json(dest / "case.json", case)
        result = drive_trial(case, hub, dest, blender, candidate)
        before, after = (read_json(path) for path in (reference, dest / "metrics.json"))
        before_mm, after_mm = (row["matched_p95_mm"]["closed"] for row in (before, after))
        checks[case["key"]] = {"frozen_p95_mm": before_mm, "candidate_p95_mm": after_mm,
                                "pass": result["status"] == "PASS" and after_mm <= before_mm + .5}
    track_safe = len(checks) == len(drive_cases()) and all(row["pass"] for row in checks.values())
    rounds = {}
    if track_safe:
        for episode in sorted(episodes.glob("validation-*-geometric")):
            case = read_json(episode / "case.json")
            case["collect_data"] = False
            dest = trials / episode.name
            dest.mkdir()
            write_json(dest / "case.json", case)
            result = development_round(case, hub, dest, blender, candidate)
            baseline, tested = (read_json(folder / "round-metrics.json") for folder in (episode, dest))
            safer = all(tested["checks"][key] for key in ("base_route_safe",
                        "no_wrong_color_or_slot_release", "no_repeated_action_ids",
                        "cargo_not_gripped_during_cross_site_motion"))
            rounds[episode.name] = {"frozen_complete": baseline["gate_pass"],
                                    "candidate_complete": result["status"] == "PASS", "safe": safer}
    keeps_success = len(rounds) == 12 and all(row["safe"] and (not row["frozen_complete"] or
                         row["candidate_complete"]) for row in rounds.values())
    report["road"] = "PROMOTE_CANDIDATE" if track_safe and keeps_success else "KEEP_BASELINE"
    report["closed_loop"] = {"straight_cases": checks, "validation_rounds": rounds,
                             "straight_gate": track_safe, "validation_gate": keeps_success}
    write_json(out / "model-comparison.json", report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", type=Path, required=True)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--blender", type=Path)
    parser.add_argument("--episodes", type=Path)
    args = parser.parse_args()
    spec = read_json(args.spec)
    worker = spec["worker"]
    if worker == "protocol":
        from sim_protocol_replay import replay

        result = replay(args.out, TRANSPORT, run_command)
    elif worker == "model_comparison":
        from model_comparison import compare

        if args.episodes is None:
            parser.error("Model comparison requires completed episode artifacts")
        report = compare(args.hub, [path for path in args.episodes.iterdir() if path.is_dir()], args.out)
        if report["road"] == "REQUIRES_PAIRED_DRIVE" and args.blender and not spec["case"].get("witness_only"):
            qualify_road_candidate(args.hub, args.episodes, args.out, args.blender, report)
        result = verdict(bool(report["counts"]["included_road_frames"]),
                         "No valid labeled frames for the comparison")
    elif worker in {"locked_rounds", "soak_recovery"}:
        from sealed_stage import selected_road

        case = spec["case"]
        adapter = selected_road(args.episodes / "model_comparison") if case.get("weight_role") == "selected" else None
        write_json(args.out / "case.json", case)
        result = development_round(case, args.hub, args.out, args.blender, adapter)
    else:
        handler = {"baseline": baseline, "scenarios": scenario, "physics_sweep": physics_sweep,
                   "recovery_probe": recovery_probe, "rig": rig_trial, "road_observe": road_observe,
                   "drive": drive_trial, "align": alignment_trial, "grasp": grasp_trial,
                   "carrier": carrier_trial, "flat_place": flat_trial, "stack": stack_trial,
                   "development_rounds": development_round}[worker]
        case = spec["case"]
        write_json(args.out / "case.json", case)
        result = handler(case, args.hub, args.out, args.blender)
    write_json(args.out / "result.json", result)


if __name__ == "__main__":
    main()
