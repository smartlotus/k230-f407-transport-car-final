"""Feed a live camera-guided placement into the geometric or rigid release model."""

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess
import sys

import bpy
from mathutils import Quaternion, Vector

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))
from assets import asset_path
from build_scene import prepare_round, shoot, target_slot, write_json
from gripper_rig import JointPose, ToolDimensions, tool_contract
from workcell.carrier_kinematics import tool_target
from workcell.carrier_trial import TEST_YAW_RANGE_DEG
from workcell.flat_placement_trial import PLANE_MM, TRAVEL_HEIGHT_MM, Workcell


BLOCK_HEIGHT_MM = 60.
UPPER_INITIAL_GAP_MM = 1.


def execute_physics(case_path, report_path, python, hub, setup):
    write_json(case_path, setup)
    command = [str(python), "-B", str(SIM / "workcell" / "physical_release.py"),
               "--cad-receipt", str(asset_path(hub, "cad_receipt")), "--case", str(case_path),
               "--out", str(report_path)]
    with report_path.with_suffix(".log").open("wb") as log:
        subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=45)
    return json.loads(report_path.read_text(encoding="utf-8"))["release"]


def support_observation(cell, slot, color, tag):
    result, identity = cell.capture("BUFFER", color, f"buffer-{slot}-{tag}", kind="support_top")
    if result["status"] != "ACQUIRED" and result["reason"] != "OBSERVED_COLOR_MISMATCH":
        result, identity = cell.capture("BUFFER", color, f"buffer-{slot}-{tag}-high", kind="support_top",
                                        exposure_delta=.65)
    return result, identity


def release_pair(cell, slot, color, lower, upper, variant, fault, python, hub):
    status, frame = support_observation(cell, slot, color, "support-held")
    if status["status"] != "ACQUIRED":
        return {"status": "HOLD", "reason": status["reason"], "jaw_released": False}
    pose = cell.pose
    support_xy = cell.calibration.unproject(pose, status["center_xy"], PLANE_MM + BLOCK_HEIGHT_MM)
    angles = tool_target(support_xy, cell.calibration, cell.tool, *TEST_YAW_RANGE_DEG)
    if angles is None:
        return {"status": "HOLD", "reason": "SUPPORT_OUTSIDE_TOOL_RANGE", "jaw_released": False}
    release_z = (PLANE_MM + BLOCK_HEIGHT_MM + UPPER_INITIAL_GAP_MM +
                 cell.tool.tcp_below_lens_mm - cell.hold_offset.z * 1000)
    cell.move_tool(JointPose(angles[0], release_z, angles[1], pose.gap_mm), observation=frame)
    ref = Vector((lower.location.x, lower.location.y, PLANE_MM / 1000))
    yaw = cell.base.rotation_euler.z + math.radians(cell.pose.theta_deg)
    shift = Vector((.025, 0., 0.)) if fault == "release-slip" else Vector((0., 0., 0.))
    upper_location = upper.location + shift
    setup = {"lower_bottom_xyz_m": list(lower.location - ref), "held_bottom_xyz_m": list(upper_location - ref),
             "tcp_xyz_m": list(cell.tcp.matrix_world.translation - ref),
             "closed_gap_mm": cell.pose.gap_mm, "tool_yaw_rad": yaw}
    physics_file = cell.out / "stack-release-physics.json"
    offset = math.dist(tuple(upper_location)[:2], tuple(lower.location)[:2])

    def open_jaw(values):
        if variant == "rigid":
            simulated = execute_physics(cell.out / "stack-release-input.json", physics_file, python, hub, setup)
        else:
            supported = offset <= .008
            lower_xyz = list(lower.location - ref)
            upper_xyz = [upper_location.x - ref.x, upper_location.y - ref.y,
                         BLOCK_HEIGHT_MM / 1000 if supported else 0.]
            simulated = {"stable": supported, "lower_pose_xyz_quat": [*lower_xyz, 1, 0, 0, 0],
                         "upper_pose_xyz_quat": [*upper_xyz, 1, 0, 0, 0]}
        cell.held = None
        cell._apply_pose(replace(cell.pose, **values))
        for item, name in ((lower, "lower"), (upper, "upper")):
            xyz_quat = simulated[f"{name}_pose_xyz_quat"]
            item.location = Vector(xyz_quat[:3]) + ref
            item.rotation_euler = Quaternion(xyz_quat[3:]).to_euler()
        bpy.context.view_layer.update()
        return {"empty": True, "stable": simulated["stable"], "variant": variant,
                "world_frame_lower_xyz_m": list(lower.location), "world_frame_upper_xyz_m": list(upper.location),
                "contact_fraction_final": simulated.get("contact_fraction_final"),
                "physics_report": physics_file.name if variant == "rigid" else None}

    receipt = cell.action("JAW", cell.tool.open_gap_mm, open_jaw)
    cell.action("LIFT", TRAVEL_HEIGHT_MM)
    cell.action("SLIDE", cell.tool.slide_max_mm)
    path = cell.out / "stack-post-withdrawal.png"
    shoot(cell.scene, cell.camera, path)
    fresh_after, _ = cell.capture("BUFFER", color, f"buffer-{slot}-after-withdrawal", kind="support_top")
    z_difference = 1000 * (upper.location.z - lower.location.z)
    slot_center = target_slot("BUFFER", slot)
    lower_slot_error = 1000 * math.dist(tuple(lower.location)[:2], tuple(slot_center)[:2])
    aligned = abs(z_difference - BLOCK_HEIGHT_MM) <= 2 and lower_slot_error <= 8
    accepted = receipt["stable"] and aligned and lower["color_id"] == upper["color_id"]
    return {"status": "STACKED" if accepted else "UNSTABLE", "jaw_released": True, "receipt": receipt,
            "same_color": lower["color_id"] == upper["color_id"],
            "observed_support_frame": frame, "support_xy_body_mm": list(support_xy),
            "initial_offset_mm": 1000 * offset, "final_height_difference_mm": z_difference,
            "lower_slot_error_mm": lower_slot_error, "post_withdrawal_rgb": path.name,
            "post_withdrawal_observation": fresh_after}


def case_report(args, scene, rig, blocks, cad, tool, vision):
    slot = 2
    cell = Workcell(scene, rig, blocks, cad, tool, vision, args.out)
    first = cell.release_flat("BUFFER", slot, 1)
    if first["status"] != "PLACED":
        return {"status": "FIRST_LAYER_INCOMPLETE", "first_layer": first, "trace": cell.trace}
    lower = cell.rings["BUFFER", slot]
    requested = 6 if args.fault == "wrong-color" else 1
    upper = blocks[2, requested]
    upper.hide_viewport = upper.hide_render = False
    cell.bays[1] = upper
    if args.fault == "support-removed":
        lower.hide_render = lower.hide_viewport = True
    dock_slot = slot + 1 if args.fault == "wrong-slot" else slot
    cell.dock("BUFFER", dock_slot)
    cell.present()
    first_observation, _ = support_observation(cell, slot, requested, "support-before-pick")
    if requested != first["color"] or first_observation["status"] != "ACQUIRED":
        result = {"status": "HOLD", "reason": first_observation["reason"], "jaw_released": False}
    elif not cell.take_bay(1):
        result = {"status": "HOLD", "reason": "SECOND_LAYER_BAY_PICK_UNCONFIRMED", "jaw_released": False}
    else:
        cell.present()
        result = release_pair(cell, slot, requested, lower, upper, args.variant, args.fault, args.python, args.hub)
    return {**result, "first_layer": first, "variant": args.variant, "fault": args.fault, "trace": cell.trace,
            "scope": "Bench docking, first layer from vision loop, second layer using selected settling model"}


def run(args):
    tool = ToolDimensions(**tool_contract()["nominal"])
    scene, rig, _, _, blocks, _, _, _, _ = prepare_round(args.hub, gripper=tool)
    scene.frame_set(1)
    for item in (rig["root"], rig["turret"], rig["lift"], *blocks.values()):
        item.animation_data_clear()
    for block in blocks.values():
        block.hide_render = block.hide_viewport = True
    rig["working_yaw_range"] = TEST_YAW_RANGE_DEG
    cad = json.loads(asset_path(args.hub, "cad_receipt").read_text(encoding="utf-8"))
    command = [str(args.python), "-B", "-u", str(SIM / "servo_trial.py"), "--worker", "--hub", str(args.hub)]
    with (args.out / "vision.log").open("wb") as log:
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=log, text=True, encoding="utf-8") as proc:
            def vision(request):
                proc.stdin.write(json.dumps(request) + "\n")
                proc.stdin.flush()
                if not (reply := proc.stdout.readline()):
                    raise RuntimeError("Frozen perception subprocess stopped")
                return json.loads(reply)

            try:
                report = case_report(args, scene, rig, blocks, cad, tool, vision)
                write_json(args.out / "stack_trial.json", report)
            finally:
                proc.stdin.close()
            if proc.wait(timeout=15) != 0:
                raise RuntimeError("Frozen perception subprocess failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--python", type=Path, required=True)
    parser.add_argument("--variant", choices=("geometric", "rigid"), required=True)
    parser.add_argument("--fault", choices=("none", "wrong-color", "wrong-slot", "support-removed", "release-slip"),
                        default="none")
    run(parser.parse_args(sys.argv[sys.argv.index("--") + 1:]))
