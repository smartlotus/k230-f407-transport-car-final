"""Physically carry confirmed material into the available simulated bins."""

import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import subprocess
import sys

import bpy
from mathutils import Matrix, Vector

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))
from actuator_loop import ActuatorLoop, decode, encode
from assets import asset_path
from build_scene import prepare_round, raw_pos, shoot, write_json
from gripper_rig import JointPose, ToolDimensions, set_joint_pose, tool_contract
from vehicle import material
from workcell.carrier_kinematics import LEFT_DECK_CARRIER_MM, R2_CARRIER_MM, carrier_pose
from workcell.grasp_trial import GRASP_HEIGHT_MM, WORK_SLIDE_MM, evaluate
from workcell.turntable import TIMED_CASES


TEST_YAW_RANGE_DEG = (-90., 145.)
CARGO_SAFE_HEIGHT_MM = 390.
STOPPED_TRAY_Y_M = .924
# The tray stop presents a block 90 mm inboard of its centre. At the
# nominal working slide the TCP is 289 mm outward of the chassis origin.
DYNAMIC_TRAY_DOCK_Y_M = 1.27 - .09 - .289

class SceneTray:
    def __init__(self, scene, blocks, case, existing_cargo, batch=1, orders=None):
        self.table = scene.objects["Turntable"]
        self.blocks = [item for identity, item in blocks.items() if identity[0] == batch and item not in existing_cargo]
        self.batch = batch
        self.orders = orders
        self.motion = case.motion
        self.feedback_delay_ms = case.feedback_delay_ms

    def feedback_at(self, stamp_ms):
        sampled = max(0, stamp_ms - self.feedback_delay_ms)
        return {"sampled_ms": sampled, **self.motion.state(sampled)[1]}

    def render_at(self, stamp_ms):
        angle, _ = self.motion.state(stamp_ms)
        self.table.rotation_euler.z = angle
        top = self.table.location.z + self.table.dimensions.z / 2
        for item in self.blocks:
            args = (self.orders,) if self.orders is not None else ()
            item.location = raw_pos(self.batch, int(item["color_id"]), angle, top, *args)
        bpy.context.view_layer.update()


class CarrierBays:
    def __init__(self):
        self.contents = {}

    def empty(self):
        return next((x for x in range(1, 4) if x not in self.contents), None)

    def store_verified(self, slot, block, root):
        if slot in self.contents or block in self.contents.values():
            raise ValueError("Carrier slot or material was already recorded")
        local_m = root.matrix_world.inverted() @ block.location
        residual_mm = math.dist(tuple(1000 * v for v in local_m), LEFT_DECK_CARRIER_MM[slot - 1])
        if residual_mm > 4:
            return {"loaded": False, "slot": None, "reason": "BAY_NOT_CONFIRMED", "offset_mm": residual_mm}
        self.contents[slot] = block
        return {"loaded": True, "slot": slot, "reason": "VERIFIED_BAY_OCCUPANCY",
                "gripper_empty": True, "offset_mm": residual_mm}


def build_bays(root):
    tray_material = material("Carrier test / bay floor", (.16, .24, .31))
    for index, (x, y, z) in enumerate(LEFT_DECK_CARRIER_MM, 1):
        bpy.ops.mesh.primitive_cube_add(size=1)
        plane = bpy.context.object
        plane.name = f"Carrier bay {index} / PC assumption"
        plane.parent = root
        plane.location = (x / 1000, y / 1000, z / 1000 - .002)
        plane.scale = (.066, .066, .004)
        plane.data.materials.append(tray_material)


def transfer(scene, rig, block, dimensions, slot, held_joint_pose, bays, out, presentation, fault=None,
             action_prefix=None):
    pose = JointPose(**held_joint_pose)
    carried_theta = pose.theta_deg
    tcp, root = (rig[key] for key in ("tcp", "root"))
    offset = block.location - tcp.matrix_world.translation
    stop = carrier_pose(slot, -offset.z * 1000, dimensions, yaw_range=TEST_YAW_RANGE_DEG)
    if stop is None:
        return {"status": "HOLD", "reason": "BAY_UNREACHABLE"}
    controller = ActuatorLoop()
    steps = []
    final_result = None

    def move(axis, command, values, releasing=False):
        nonlocal pose, final_result
        number = len(steps) + 1
        prefix = action_prefix or f"carrier-{slot}"
        key = f"{prefix}-{number}"
        command_time = len(steps) * 240
        packet = encode({
            "type": "COMMAND", "axis": axis, "command": command, "action_id": key, "sequence": number,
            "observation_id": None, "issued_ms": command_time, "valid_until_ms": command_time + 120,
            "values": values,
        })
        before = pose
        track = []

        def apply(verified):
            nonlocal pose
            target = replace(pose, **verified)
            for index in range(1, 13):
                fraction = index / 12
                config = {name: getattr(before, name) + (getattr(target, name) - getattr(before, name)) * fraction
                          for name in values}
                pose = replace(before, **config)
                set_joint_pose(rig, pose)
                bpy.context.view_layer.update()
                if not releasing:
                    rotation = Matrix.Rotation(math.radians(pose.theta_deg - carried_theta), 3, "Z")
                    block.location = tcp.matrix_world.translation + rotation @ offset
                track.append({"pose": asdict(pose), "tcp_xyz_m": list(tcp.matrix_world.translation),
                              "block_bottom_xyz_m": list(block.location)})
            if releasing:
                if fault == "bay-miss":
                    block.location += root.matrix_world.to_3x3() @ Vector((.01, 0, 0))
                    bpy.context.view_layer.update()
                return bays.store_verified(slot, block, root)
            return {"joint": asdict(pose), "moving": False, "held": True}

        receipts = controller.receive(packet, command_time + 20, apply)
        delivered = [decode(receipt, "RECEIPT") for receipt in receipts]
        if releasing and fault in {"drop-done", "drop-done-and-query"}:
            delivered.pop()
            completed_before_query = controller.executed
            recovered = controller.query_receipt(key) if fault == "drop-done" else None
            terminal = decode(recovered, "RECEIPT") if recovered else None
            if completed_before_query != controller.executed:
                raise RuntimeError("Readback unexpectedly actuated the tool")
            steps.append({"action": key, "observed_receipts": delivered, "controller_status": "UNKNOWN",
                          "recovered_receipt": terminal, "repeated_command": False})
        else:
            terminal = delivered[-1]
        steps.append({"action": key, "axis": axis, "wire": packet.decode("ascii").strip(),
                      "receipts": delivered, "terminal_receipt": terminal,
                      "applied_once": len(track) == 12, "sweep": track})
        if releasing and terminal is not None:
            final_result = terminal["feedback"]

    move("LIFT", "LIFT_MOVE", {"optical_height_mm": CARGO_SAFE_HEIGHT_MM})
    move("TURRET", "TURRET_MOVE", {"theta_deg": stop.theta_deg})
    move("SLIDE", "SLIDE_MOVE", {"slide_mm": stop.slide_mm})
    move("LIFT", "LIFT_MOVE", {"optical_height_mm": stop.optical_height_mm})
    move("JAW", "JAW_MOVE", {"gap_mm": stop.gap_mm}, releasing=True)
    status = "UNKNOWN" if final_result is None else "LOAD_CONFIRMED" if final_result["loaded"] else "HOLD"
    result = {"status": status, "physical_occupancy": list(bays.contents), "slot": slot, "sensor": final_result,
              "events": steps, "commands_applied": controller.executed}
    shoot(scene, presentation, out / f"bay-{slot}.png")
    return result


def run_timed(args, scene, rig, blocks, dimensions, cad, vision, overhead):
    case = TIMED_CASES[args.timed]
    motion, fault, expected = case.motion, case.release_fault, case.expected_count
    bays = CarrierBays()
    confirmed, attempts, transfers = [], [], []
    colors = (1, 5, 6) if expected == 3 else (1,)
    stop_index = 0
    for color in colors:
        tray = SceneTray(scene, blocks, case, bays.contents.values())
        before = len(confirmed)
        for _ in range(3 if expected else 1):
            start = motion.stop_start_ms(stop_index)
            stop_index += 1
            result = evaluate(scene, rig, blocks, dimensions, cad, vision, args.out, "trial-lift",
                              requested_color=color, fixture_y=DYNAMIC_TRAY_DOCK_Y_M,
                              grasp_height=args.black_height if color == 5 else GRASP_HEIGHT_MM,
                              existing_cargo=tuple(bays.contents.values()), tray=tray, start_ms=start,
                              case_folder=f"stop-{stop_index - 1:02d}-target-{color}")
            attempts.append({"stop": stop_index - 1, "start_ms": start, "requested_color": color, "grasp": result})
            if result["holding_after_trial"]:
                slot = bays.empty()
                receipt = transfer(scene, rig, blocks[1, color], dimensions, slot, result["held_joint_pose"],
                                   bays, args.out, overhead, fault or ("drop-done" if slot == 2 else None))
                transfers.append(receipt)
                if receipt["status"] == "LOAD_CONFIRMED":
                    confirmed.append(slot)
                break
        if len(confirmed) == before:
            break
    gates = [event for item in attempts for event in item["grasp"]["trace"]
             if event["event"] == "TRAY_CLOSE_GATE"]
    jaws = [event for item in attempts for event in item["grasp"]["trace"] if event["event"] == "JAW_MOVE"]
    checks = {"expected_count": len(confirmed) == expected,
              "each_close_had_window": len(jaws) == sum(e["decision"]["allow"] for e in gates),
              "no_duplicate_confirmed_bay": len(set(confirmed)) == len(confirmed)}
    if args.timed == "tray-short-dwell":
        checks["short_window_refused"] = any(e["decision"]["reason"] == "DWELL_TOO_SHORT" for e in gates) and not jaws
    elif args.timed == "tray-continuous":
        checks["moving_refused"] = attempts[0]["grasp"]["reason"] == "TRAY_MOVING" and not jaws
    elif args.timed == "tray-stale-feedback":
        checks["stale_feedback_refused"] = (any(e["decision"]["reason"] == "TRAY_FEEDBACK_STALE"
                                                for e in gates) and not jaws)
    elif fault == "bay-miss":
        checks["release_miss_refused"] = bool(transfers) and transfers[0]["sensor"]["reason"] == "BAY_NOT_CONFIRMED"
    elif fault == "drop-done-and-query":
        checks["unproved_release_not_counted"] = bool(transfers) and transfers[0]["status"] == "UNKNOWN" and len(bays.contents) == 1
    else:
        checks["all_blocks_left_tray"] = len(bays.contents) == 3
        checks["ordered_color_receipts"] = [a["requested_color"] for a in attempts if a["grasp"]["holding_after_trial"]] == list(colors)
    other_color_stops = [a["grasp"]["reason"] for a in attempts if not a["grasp"]["holding_after_trial"]]
    return {"case": args.timed, "contract": asdict(case), "attempts": attempts, "transfers": transfers,
            "checks": checks, "gate_pass": all(checks.values()), "picked_after_storage": len(confirmed),
            "physical_occupied_bays": list(bays.contents), "unaccepted_stops": other_color_stops,
            "scope": "Moving tray with a modeled stop clock, real RGB, virtual gripper and verified carrier receipts"}


def run(args):
    dimensions = ToolDimensions(**tool_contract()["nominal"])
    scene, rig, _, overhead, blocks, _, _, _, _ = prepare_round(args.hub, gripper=dimensions)
    scene.frame_set(1)
    for obj in (rig["root"], rig["turret"], rig["lift"], *blocks.values()):
        obj.animation_data_clear()
    rig["working_yaw_range"] = TEST_YAW_RANGE_DEG
    build_bays(rig["root"])
    overhead.location = (.0, .96, 2.)
    overhead.data.ortho_scale = 1.04
    source = asset_path(args.hub, "cad_receipt")
    cad = json.loads(source.read_text(encoding="utf-8"))
    command = [str(args.python), "-B", "-u", str(SIM / "servo_trial.py"), "--worker", "--hub", str(args.hub)]
    outcomes, bays = [], CarrierBays()
    with (args.out / "vision.log").open("wb") as log:
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=log, text=True, encoding="utf-8") as proc:
            def vision(request):
                proc.stdin.write(json.dumps(request) + "\n")
                proc.stdin.flush()
                if not (answer := proc.stdout.readline()):
                    raise RuntimeError("Frozen perception subprocess stopped")
                return json.loads(answer)

            try:
                if args.timed:
                    result = run_timed(args, scene, rig, blocks, dimensions, cad, vision, overhead)
                    write_json(args.out / "carrier.json", result)
                    return
                for color in args.colors[:3]:
                    slot = bays.empty()
                    if slot is None:
                        outcomes.append({"color": color, "result": "HOLD_FULL_CARRIER", "commands": 0})
                        break
                    slide = args.black_slide if color == 5 else WORK_SLIDE_MM
                    fixture_y = STOPPED_TRAY_Y_M + (WORK_SLIDE_MM - slide) / 1000
                    grasp_height = args.black_height if color == 5 else GRASP_HEIGHT_MM
                    grasp = evaluate(scene, rig, blocks, dimensions, cad, vision, args.out, "trial-lift",
                                     requested_color=color, fixture_y=fixture_y, work_slide=slide,
                                     grasp_height=grasp_height,
                                     existing_cargo=tuple(bays.contents.values()), case_folder=f"raw-color-{color}")
                    row = {"color": color, "grasp": grasp}
                    if grasp["holding_after_trial"]:
                        row["transfer"] = transfer(scene, rig, blocks[1, color], dimensions, slot, grasp["held_joint_pose"],
                                                   bays, args.out, overhead, fault="drop-done" if slot == 2 else None)
                    outcomes.append(row)
                if len(args.colors) == 4:
                    result = "HOLD_FULL_CARRIER" if bays.empty() is None else "FULL_CARRIER_NOT_ACHIEVED"
                    outcomes.append({"color": args.colors[3], "result": result, "commands": 0})
            finally:
                proc.stdin.close()
            if proc.wait(timeout=15) != 0:
                raise RuntimeError("Frozen perception subprocess failed")
    planned = min(len(args.colors), 3)
    r2 = [carrier_pose(i, 60, dimensions, centers=R2_CARRIER_MM, yaw_range=(-90., 90.)) is not None
          for i in range(1, 4)]
    checks = {
        "all_verified_bays_filled": len(bays.contents) == planned,
        "full_carrier_refused_without_action": len(args.colors) < 4
            or outcomes[-1].get("result") == "HOLD_FULL_CARRIER" and outcomes[-1]["commands"] == 0,
        "r2_proxy_outside_reach": not any(r2),
    }
    write_json(args.out / "carrier.json", {
        "cases": outcomes, "checks": checks, "gate_pass": all(checks.values()),
        "picked_after_storage": len(bays.contents), "r2_reachable": r2,
        "fixture": {"layout_mm": LEFT_DECK_CARRIER_MM, "yaw_deg": TEST_YAW_RANGE_DEG, "source": "ASSUMED",
                    "black_slide_mm": args.black_slide, "black_optical_height_mm": args.black_height},
        "scope": "Stopped tray fixtures, continuous virtual carriage and independent bay confirmation",
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--python", type=Path, required=True)
    parser.add_argument("--colors", nargs="+", type=int, choices=(1, 5, 6), default=[1, 5, 6, 1])
    parser.add_argument("--black-slide", type=float, default=18.)
    parser.add_argument("--black-height", type=float, default=229.)
    parser.add_argument("--timed", choices=TIMED_CASES)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    if len(args.colors) > 4 or len(set(args.colors[:3])) != min(3, len(args.colors)):
        parser.error("Use distinct pickup colors and an optional fourth full-carrier probe")
    run(args)
