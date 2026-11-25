"""Run two physical-scene material batches in one virtual mission."""

import argparse
from contextlib import ExitStack
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys

import bpy

SIM = Path(__file__).resolve().parent
TRANSPORT = SIM.parents[1] / "k230_transport_mvp"
sys.path[:0] = [str(SIM), str(TRANSPORT)]
from assets import asset_path
from build_scene import prepare_round, shoot, write_json
from core.task_parser import parse_task
from core.task_planner import build_execution_steps
from field_layout import apply_layout, fixture_geometry
from gripper_rig import JointPose, ToolDimensions, tool_contract
from mission_dataset import MissionDataset
from mission_nav import Navigator, TICK_S
from route_control import workcell_dock
from workcell.carrier_trial import CarrierBays, SceneTray, TEST_YAW_RANGE_DEG, transfer
from workcell.flat_placement_trial import Workcell
from workcell.grasp_trial import GRASP_HEIGHT_MM, evaluate
from workcell.stack_trial import release_pair, support_observation
from workcell.turntable import TrayCase, Turntable


BLACK_RAW_GRASP_HEIGHT_MM = 229.
BLACK_RAW_VERIFY_HEIGHT_MM = 239.
RAW_RETRY_VERIFY_HEIGHT_MM = 247.


class Mission:
    def __init__(self, scene, rig, overhead, blocks, cad, tool, vision, args, case,
                 fixtures, blocker, xy=None):
        self.scene, self.rig, self.blocks, self.cad, self.tool = scene, rig, blocks, cad, tool
        self.overhead, self.vision, self.args, self.case = overhead, vision, args, case
        self.cell = Workcell(scene, rig, blocks, cad, tool, vision, args.out, bench_cargo=False)
        if xy is None:
            self.nav = Navigator(self.cell, case["start_id"], case["seed"], case.get("frame_faults", False))
        elif args.xy_model == "keypoint":
            from r38_nav import FullFusionNavigator
            self.nav = FullFusionNavigator(self.cell, case, fixtures, blocker, xy)
            self.cell.repark = self.nav.nudge
        else:
            from r35_nav import SensorNavigator
            self.nav = SensorNavigator(self.cell, case, fixtures, blocker, xy, args.xy_policy)
            self.cell.repark = self.nav.nudge
        self.cell.navigate = self.nav.to
        self.tray = TrayCase(Turntable(
            case["tray_direction"], case["period_ms"], case.get("tray_dwell_ms", 3100), case["tray_phase"],
            tuple(case.get("tray_stop_error_deg", (0., 0., 0.))),
        ))
        self.last_tray_stop = -1
        self.tray_ready_ms = 0
        self.round_events = []
        self.stack_results = {}
        self.picks = self.places = 0

    def cargo(self):
        return {slot: [int(block["batch"]), int(block["color_id"])] for slot, block in self.cell.bays.items()}

    def positions(self):
        return {f"{batch}-{color}": {"xyz_m": list(block.location),
                                      "rotation_xyz_rad": list(block.rotation_euler),
                                      "present_in_scene": not block.hide_render}
                for (batch, color), block in self.blocks.items()}

    def find_bay(self, batch, color):
        return next((slot for slot, identity in self.cargo().items() if identity == [batch, color]), None)

    def empty_bay(self):
        return next((slot for slot in (1, 2, 3) if slot not in self.cell.bays), None)

    def raw_pick(self, batch, color, bay):
        self.nav.to("RAW")
        fixture = SceneTray(self.scene, self.blocks, self.tray, self.cell.bays.values(),
                            batch=batch, orders=self.case["raw_orders"])
        scans = []
        tray_motion = self.tray.motion
        now_ms = max(self.tray_ready_ms, round(self.nav.tick * TICK_S * 1000))
        _, feedback = tray_motion.state(now_ms)
        next_stop = feedback["stop_id"]
        if next_stop is None:
            next_stop = int(now_ms / (tray_motion.dwell_ms + tray_motion.revolution_ms / 3)) + 1
        stop = max(next_stop, self.last_tray_stop + 1)
        if tray_motion.stop_start_ms(stop) < now_ms:
            stop += 1
        for stop in range(stop, stop + 6):
            self.last_tray_stop = stop
            start = tray_motion.stop_start_ms(stop)
            verify_height = BLACK_RAW_VERIFY_HEIGHT_MM if color == 5 else None
            if any(scan["reason"] == "REJECT_LOW_OBSERVATION" for scan in scans):
                verify_height = RAW_RETRY_VERIFY_HEIGHT_MM
            found = evaluate(self.scene, self.rig, self.blocks, self.tool, self.cad, self.vision,
                             self.cell.out, "trial-lift", requested_color=color, fixture_y=None,
                             grasp_height=BLACK_RAW_GRASP_HEIGHT_MM if color == 5 else GRASP_HEIGHT_MM,
                             verify_height=verify_height,
                             existing_cargo=tuple(self.cell.bays.values()),
                             external_scene=tuple(self.cell.rings.values()), tray=fixture, start_ms=start,
                             batch=batch, case_folder=f"raw-{batch}-{color}-stop-{stop}")
            scans.append(found)
            self.tray_ready_ms = found["ended_ms"]
            if not found["holding_after_trial"]:
                continue
            inventory = CarrierBays()
            inventory.contents = self.cell.bays
            report = transfer(self.scene, self.rig, self.blocks[batch, color], self.tool, bay,
                              found["held_joint_pose"], inventory, self.cell.out, self.overhead,
                              action_prefix=f"raw-transfer-{batch}-{color}")
            self.tray_ready_ms += 1200
            if not report.get("events"):
                return {"status": "HOLD", "reason": report["reason"], "carrier": report, "scans": scans}
            final_pose = report["events"][-1]["sweep"][-1]["pose"]
            self.cell.pose = JointPose(**final_pose)
            return {"status": "PICKED" if report["status"] == "LOAD_CONFIRMED" else "HOLD",
                    "carrier": report, "scans": scans}
        return {"status": "HOLD", "reason": "RAW_STOPS_EXHAUSTED", "scans": scans}

    def stack(self, slot, color, batch, bay):
        bottom_color = self.first_layer.get(slot)
        support = self.cell.rings.get(("BUFFER", slot))
        if bottom_color != color or support is None:
            return {"status": "HOLD", "reason": "FIRST_LAYER_LEDGER_MISMATCH"}
        self.cell.dock("BUFFER", slot)
        self.cell.present()
        obs, _ = support_observation(self.cell, slot, color, "pre-upper-pick")
        if obs["status"] != "ACQUIRED":
            return {"status": "HOLD", "reason": obs["reason"]}
        if not self.cell.take_bay(bay):
            return {"status": "HOLD", "reason": "UPPER_BAY_PICK_UNCONFIRMED"}
        self.cell.present()
        top = self.blocks[batch, color]
        result = release_pair(self.cell, slot, color, support, top, self.case["variant"], "none",
                              self.args.python, self.args.hub)
        if result["status"] == "STACKED":
            self.stack_results[slot] = color
        return result

    def run(self, front):
        self.first_layer = {}
        try:
            self.nav.to("QR")
        except RuntimeError as exc:
            if self.args.xy_model is None:
                raise
            return {"status": "HOLD", "reason": str(exc), "decoded": None, "step": 0}
        image = self.args.out / "qr-at-arrival.png"
        shoot(self.scene, front, image)
        payload = self.vision({"image": str(image), "kind": "qr"})["qr"]
        if payload != self.case["task"]:
            return {"status": "HOLD", "reason": "QR_NOT_CONFIRMED", "decoded": payload, "step": 0}
        steps = build_execution_steps(parse_task(payload), 3)
        for index, step in enumerate(steps, 1):
            self.cell.out = self.args.out / "actions" / f"{index:02d}"
            self.cell.out.mkdir(parents=True)
            action, batch, color, slot = step.action, step.batch, step.target_color, step.target_slot
            source, dest = step.source_station, step.dest_station
            prev = self.cargo()
            try:
                if action == "MOVE":
                    self.nav.to(dest)
                    report, expected = {"status": "ARRIVED"}, "ARRIVED"
                elif action == "RETURN":
                    self.nav.to(self.case["start_id"])
                    report, expected = {"status": "RETURNED"}, "RETURNED"
                elif action == "PICK":
                    bay = self.empty_bay()
                    if bay is None:
                        report, expected = {"status": "HOLD", "reason": "CARRIER_FULL"}, "PICKED"
                    elif source == "RAW":
                        report, expected = self.raw_pick(batch, color, bay), "PICKED"
                    else:
                        report, expected = self.cell.retrieve(source, slot, color, bay), "RETRIEVED"
                else:
                    bay = self.find_bay(batch, color)
                    expected = "STACKED" if step.layer == 2 else "PLACED"
                    if bay is None:
                        report = {"status": "HOLD", "reason": "EXPECTED_CARGO_NOT_LOADED"}
                    elif step.layer == 2:
                        report = self.stack(slot, color, batch, bay)
                    else:
                        report = self.cell.release_flat(dest, slot, bay)
            except RuntimeError as exc:
                report, expected = {"status": "HOLD", "reason": str(exc)}, "EXECUTED"
            cargo = self.cargo()
            accepted = report["status"] == expected
            if action == "PICK":
                accepted = accepted and cargo.get(bay) == [batch, color] and len(cargo) == len(prev) + 1
                self.picks += int(accepted)
            elif action == "PLACE":
                accepted = accepted and bay not in cargo and len(cargo) == len(prev) - 1
                self.places += int(accepted)
                if accepted and dest == "BUFFER" and step.layer == 1:
                    self.first_layer[slot] = color
            else:
                accepted = accepted and prev == cargo and self.cell.held is None
            self.round_events.append({
                "index": index, "intent": step.as_dict(), "result": report, "before": prev, "after": cargo,
                "picks": self.picks, "places": self.places, "accepted": accepted,
                "artifacts": self.cell.out.relative_to(self.args.out).as_posix(),
            })
            if not accepted:
                return {"status": "HOLD", "reason": report.get("reason", report["status"]), "step": index,
                        "decoded": payload}
        expected_stacks = dict(parse_task(payload).color_to_buffer_slot)
        complete = (self.picks == self.places == 12 and not self.cell.bays
                    and {color: slot for slot, color in self.stack_results.items()} == expected_stacks
                    and self.nav.site == (self.case["start_id"], None))
        return {"status": "FINISHED" if complete else "INCOMPLETE", "decoded": payload,
                "display": {"task_code": payload, "picks": self.picks, "places": self.places},
                "first_layer": self.first_layer, "same_color_stacks": self.stack_results}


def run(args):
    case = json.loads(args.case.read_text(encoding="utf-8"))
    tool = ToolDimensions(**tool_contract()["nominal"])
    scene, rig, front, overhead, blocks, _, _, _, _ = prepare_round(
        args.hub, case["task"], case["start_id"], case["raw_orders"], args.out / "texture.png", tool,
    )
    for item in (rig["root"], rig["turret"], rig["lift"], *blocks.values()):
        item.animation_data_clear()
    for block in blocks.values():
        block.hide_render = block.hide_viewport = True
    scene.view_settings.exposure += case["exposure_ev"]
    apply_layout(scene, case.get("layout"))
    bpy.context.view_layer.update()
    fixtures = fixture_geometry(scene)
    blocker = None
    if args.xy_model:
        from r35_nav import add_blocker
        blocker = add_blocker(fixtures, case.get("radar_blocker"))
        scene.render.threads = 4
    dataset = MissionDataset(scene, rig, blocks, args.out, case) if case.get("collect_data") else None
    rig["working_yaw_range"] = TEST_YAW_RANGE_DEG
    cad = json.loads(asset_path(args.hub, "cad_receipt").read_text(encoding="utf-8"))
    command = [str(args.python), "-B", "-u", str(SIM / "servo_trial.py"), "--worker", "--hub", str(args.hub)]
    if args.road_adapter:
        command.extend(["--road-adapter", str(args.road_adapter)])
    with ExitStack() as stack:
        def start_worker(argv, logname):
            log = stack.enter_context((args.out / logname).open("wb"))
            return stack.enter_context(subprocess.Popen(
                argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=log, text=True, encoding="utf-8"))

        def query(proc, request):
            proc.stdin.write(json.dumps(request) + "\n")
            proc.stdin.flush()
            if not (result := proc.stdout.readline()):
                raise RuntimeError("Perception subprocess stopped")
            return json.loads(result)

        proc = start_worker(command, "vision.log")
        xy = None
        workers = [proc]
        try:
            if args.xy_model:
                model_command = ([str(SIM / "r38_worker.py"), "--hub", str(args.hub), "--model",
                                  str(args.xy_archive)] if args.xy_model == "keypoint"
                                 else [str(SIM / "r35_camera_xy.py"), str(args.xy_archive), args.xy_model])
                worker = start_worker([str(args.python), "-B", *model_command], "camera-xy.log")
                workers.append(worker)

                def xy(request):
                    return query(worker, request)

            def vision(request):
                if dataset is not None:
                    dataset.sample(request)
                return query(proc, request)

            mission = Mission(scene, rig, overhead, blocks, cad, tool, vision, args, case, fixtures, blocker, xy)
            result = mission.run(front)
            shoot(scene, overhead, args.out / "finish-overhead.png")
            if dataset is not None:
                dataset.write(result)
            report = {
                "case": case, "result": result, "events": mission.round_events,
                "motion": mission.nav.rows, "departure_deploy_distance_m": mission.nav.deployed_at_m,
                "road_frames": mission.nav.road_frames,
                "stowed_extent": mission.nav.stowed_extent, "travel_clearance": mission.nav.travel_clearance,
                "field_fixture_geometry": fixtures,
                "actuation": mission.cell.trace, "last_material_state": mission.positions(),
                "held_at_exit": mission.cell.held is not None, "bay_state_at_exit": mission.cargo(),
                "receipt_cache_entries": len(mission.cell.actuator.completed),
                "simulated_navigation_s": round(mission.nav.tick * TICK_S, 6),
                "latest_tray_clock_ms": mission.tray_ready_ms,
            }
            if xy:
                report["navigation_sensors"] = {"model": args.xy_model, **mission.nav.sensor_report()}
            write_json(args.out / "round-run.json", report)
        finally:
            for child in workers:
                child.stdin.close()
        if any(child.wait(timeout=15) != 0 for child in workers):
            raise RuntimeError("Perception subprocess failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--case", type=Path, required=True)
    parser.add_argument("--python", type=Path, required=True)
    parser.add_argument("--road-adapter", type=Path)
    parser.add_argument("--xy-model", choices=("cnn1", "tcn4", "keypoint"))
    parser.add_argument("--xy-archive", type=Path)
    parser.add_argument("--xy-policy", choices=("strict", "fused"), default="fused")
    options = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    if options.xy_model and not options.xy_archive:
        parser.error("--xy-model requires --xy-archive")
    run(options)
