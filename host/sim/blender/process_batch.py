"""Render both PROCESS visits with persistent blocks and verify each retrieval."""

import argparse
import json
import math
from pathlib import Path
from types import SimpleNamespace

from host.sim.blender.car_sim.workcell.kinematic_grasp import MaterialBody, opposed_contact, test_lift
from host.sim.blender.buffer_batch import BUFFER_RINGS, BufferFixture, configure_buffer
from host.sim.blender.carrier_batch import (
    PROCESS_PICK_GRIP_MM, CarrierFixture, body_center_after_grasp, configure_carrier,
)
from host.sim.blender.closed_loop import BlenderCamera, MODEL, OnnxDetector, RenderedFeatures
from host.sim.blender.process_closed_loop import (
    BLOCK, BLOCK_DIAMETER_MM, BLOCK_GRIP_MM, FRAMES, PANEL_MM, RING_WORLD, TCP_BELOW_MM,
    ProcessCamera, arm_tcp_world, configure,
)
from host.sim.blender.qr_board import RenderedQR
from host.sim.blender.raw_batch import RawTurntable, configure_raw
from host.sim.kin.features import LandmarkFeatures
from host.sim.kin.rig import Rig
from host.tools.lane_audit import _judge, load_config
from host.tools.replay import replay
from host.tools.telemetry import frame_dict, parse_stream

PICK_LIFT_MM = PANEL_MM + PROCESS_PICK_GRIP_MM + TCP_BELOW_MM
CAD = json.loads(BLOCK.with_name("model_validation.json").read_bytes())
TOOL = SimpleNamespace(open_gap_mm=60., finger_height_mm=24., finger_depth_mm=34.)


class ProcessBatchCamera(ProcessCamera):
    def __init__(self, *args, render_drive=False, raw_task=None, raw_dwell_ms=3100, track_carrier=False, render_buffer=False):
        super().__init__(*args)
        self.inventory = {}
        self.placements = {}
        self.contacts = {}
        self.retrievals = {}
        self.removed = None
        self.repeated_aim = None
        self.judge = _judge(load_config())
        self.judge.zone = self.rig.buttons["zone"]
        self.render_drive = render_drive
        self.qr_renderer = None
        self.raw = RawTurntable(self.rig, self.camera, self.model, self.out, self.adapter,
                                self.block_path, raw_task, CAD, TOOL, raw_dwell_ms) if raw_task else None
        self.carrier = CarrierFixture(TOOL, CAD) if track_carrier else None
        self.buffer = BufferFixture(self.case) if render_buffer else None
        if self.buffer is not None:
            self.config["MODE_CAMERA"]["TOP"] = "ARM"
            self.config["RING_CONFIG"]["BUFFER"] = dict(self.config["RING_CONFIG"]["PROCESS"])

    def station_for(self, status):
        return "BUFFER" if self.buffer is not None and status["stage"] in (3, 6) else "PROCESS"

    def ring_centers(self, station):
        return BUFFER_RINGS if station == "BUFFER" else RING_WORLD

    def observes(self, status, mode):
        if status["transfer"][7]:
            return False
        if self.station_for(status) == "BUFFER":
            return mode in ("RING", "COLOR", "TOP")
        return status["stage"] in (2, 5) and mode in ("RING", "COLOR")

    def detect(self, mode, frame, target_id=None, station=None):
        if mode == "QR" and self.qr_renderer is not None:
            return self.qr_renderer.detect(frame)
        if self.raw is not None and (mode, station) == ("COLOR", "RAW"):
            return self.raw.detect(frame, target_id)
        sample = super().detect(mode, frame, target_id=target_id, station=station)
        if self.case != "repeated-aim" or (mode, station) != ("COLOR", "PROCESS"):
            return sample
        status = self.rig.status()
        if status["grip_stage"] != "AIM_VIEW" or not sample.get("frame_id"):
            return sample
        if self.repeated_aim is None:
            self.repeated_aim = dict(frame_id=sample["frame_id"], transfer=status["transfer"][0],
                                     ms=status["now_ms"])
        sample["frame_id"] = self.repeated_aim["frame_id"]
        self.trace[-1]["frame_id"] = sample["frame_id"]
        return sample

    def scene_materials(self, status, feedback, truth):
        specs = [dict(glb=self.block_path, color=body.color, bottom_mm=body.bottom_xyz_mm)
                 for body in self.inventory.values()]
        if self.carrier is not None:
            specs.extend(self.carrier.scene_materials(truth, self.block_path))
        if self.buffer is not None:
            specs.extend(self.buffer.scene_materials(self.block_path))
        if feedback["holding"]:
            arm = feedback["actual"]
            xy = self.held_center(truth, arm, status)
            grasp_z = PROCESS_PICK_GRIP_MM if status["transfer"][6] else BLOCK_GRIP_MM
            z = arm["lift_mm"] - TCP_BELOW_MM - grasp_z
            specs.append(dict(glb=self.block_path, color=status["transfer"][3], bottom_mm=(*xy, z)))
        return specs

    def held_center(self, truth, arm, status):
        xy = arm_tcp_world(truth, arm)
        token, _, _, _, _, _, pickup, _ = status["transfer"]
        if self.carrier is None:
            return xy
        recorded = self.contacts.get(token) if pickup else self.carrier.contacts.get(token - 1)
        if recorded is None:
            return xy
        yaw = math.radians(truth[2] + arm["yaw_deg"])
        return body_center_after_grasp(xy, yaw, recorded[0])

    def frame_phase(self, status, mode):
        name = "PICK" if status["transfer"][6] else mode
        return f'{status["transfer"][0]:02d}-{name}-{status["grip_stage"]}'

    def on_tick(self, rig, status):
        if status["state"] == "READY":
            rig.press_start()
        if self.raw is not None:
            self.raw.on_tick(status)
        if self.carrier is not None:
            contacts = self.raw.contacts if status["stage"] in (1, 4) else self.contacts
            self.carrier.observe(rig, status, contacts)
        pose = rig.truth()
        if self.render_drive:
            self.judge.observe(status["now_ms"], status["stage"], *pose)
        if status["mission"] == "DOCK":
            if not self.dock_poses or pose != self.dock_poses[-1]:
                self.dock_poses.append(pose)
                margin = self.judge.clearance(*pose)[0]
                self.sweep_min_mm = margin if self.sweep_min_mm is None else min(margin, self.sweep_min_mm)
        if self.buffer is not None and status["stage"] in (3, 6):
            self.buffer.observe_target(status)
            token, _, _, _, _, _, _, carrier = status["transfer"]
            if not carrier and status["grip_stage"] == "VERIFY" and token not in self.buffer.deposits:
                fb = rig.car.arm_feedback()
                arm = fb["actual"]
                if not fb["holding"] and not fb["contact"] and arm["gap_mm"] >= 59.:
                    self.buffer.deposit(status, arm, self.held_center(pose, arm, status))
            return
        if status["stage"] not in (2, 5):
            return
        token, _, batch, color, slot, _, pick, carrier = status["transfer"]
        if carrier or not token:
            return
        if self.case == "missing-retrieval" and self.removed is None and pick and status["mission"] == "TARGET":
            self.removed = {"id": token, "slot": slot, "color": color, "ms": status["now_ms"]}
            self.inventory.pop(slot)
        phase = status["grip_stage"]
        if phase not in ("VERIFY", "CLAMP", "PROOF"):
            return
        feedback = rig.car.arm_feedback()
        arm = feedback["actual"]
        truth = rig.truth()
        tip = (*arm_tcp_world(truth, arm), arm["lift_mm"] - TCP_BELOW_MM)
        if phase == "VERIFY" and not pick and token not in self.placements:
            if feedback["holding"] or feedback["contact"] or arm["gap_mm"] < 59:
                return
            clearance = tip[2] - BLOCK_GRIP_MM - PANEL_MM
            if slot in self.inventory or not 0 <= clearance <= 3.:
                raise RuntimeError(f"Invalid PROCESS placement {token}: slot {slot}, clearance={clearance}")
            landed = self.held_center(truth, arm, status)
            self.inventory[slot] = MaterialBody(batch, color, (*landed, PANEL_MM))
            self.placements[token] = dict(slot=slot, batch=batch, color=color, landed=landed, clearance_mm=clearance)
        elif phase == "CLAMP" and pick and token not in self.contacts and feedback["contact"]:
            angle = math.radians(truth[2] + arm["yaw_deg"])
            contact, why = opposed_contact(tip, angle, 60., 0., TOOL, CAD, self.inventory.values())
            if contact is None or contact.identity != (batch, color):
                raise RuntimeError(f"Fixture reported a contact that geometry rejects for {token}: {why} {tip}")
            self.contacts[token] = (contact, tip)
        elif phase == "PROOF" and pick and token not in self.retrievals and feedback["holding"]:
            contact, initial = self.contacts[token]
            check = test_lift(contact, initial, tip)
            if not check["holding"]:
                raise RuntimeError(f'Independent proof lift rejected {token}: {check}')
            self.inventory.pop(slot)
            self.retrievals[token] = dict(check, slot=slot, batch=batch, color=color,
                                         contact_error_mm=math.hypot(contact.cross_center_offset_mm,
                                                                    contact.along_center_offset_mm))


def vote_summary(path, placements, retrievals, fault_at):
    frames, errors = parse_stream(path.read_bytes())
    if errors:
        raise RuntimeError(errors[:3])
    rows = [frame_dict(frame) for frame in frames if frame.type == "E"]
    placed = {r["checked_transfer"] for r in rows if (r["flags"] & 2) and r["target_frame_id"]}
    pick_votes = sorted({r["checked_transfer"] for r in rows
                         if (r["flags"] & 1) and r["alignment_frame_id"] and r["checked_transfer"] in retrievals})
    clamps_after_fault = []
    commands_after_fault = []
    lift_only_after_fault = True
    if fault_at is not None:
        start = next((f.step for f in frames if f.type == "I" and frame_dict(f)["now_ms"] >= fault_at), None)
        if start is not None:
            commands = [frame_dict(f) for f in frames if f.type == "C" and f.step >= start]
            clamps_after_fault = sorted({cmd["id"] for cmd in commands if cmd["close"]})
            commands_after_fault = sorted({cmd["id"] for cmd in commands})
            lift_only_after_fault = all(cmd["axes"] == 2 and not cmd["close"] for cmd in commands)
    return dict(placement=sorted(placed.intersection(placements)), retrieval=pick_votes,
                clamps_after_fault=clamps_after_fault, commands_after_fault=commands_after_fault,
                lift_only_after_fault=lift_only_after_fault)


def main(argv=None):
    from host.sim.blender.car_sim.workcell.placement_judge import score_flat

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--blender", required=True)
    cli.add_argument("--out", type=Path, required=True)
    cli.add_argument("--zone", type=int, choices=(1, 2), default=2)
    cli.add_argument("--task", default="152+312+215+123")
    cli.add_argument("--exposure", type=float, default=-1.4)
    cli.add_argument("--render-buffer", action="store_true",
                     help="verify flat and stacked BUFFER placements using Blender images")
    cli.add_argument("--physical-carrier", action="store_true",
                     help="use the calibrated three-bay model and render RAW")
    cli.add_argument("--render-raw", action="store_true",
                     help="feed TopFace observations of the moving RAW turntable")
    cli.add_argument("--render-drive", action="store_true",
                     help="feed rendered R37 and RGB lane edges through the same round")
    cli.add_argument("--render-qr", action="store_true",
                     help="read the simulated board through the K230 QR tracker")
    cli.add_argument("--case", choices=("nominal", "missing-retrieval", "repeated-aim",
                                        "drive-blackout", "raw-short-dwell", "missing-support"),
                     default="nominal")
    cli.add_argument("--seed", type=int, default=None,
                     help="Cycles render seed (default: the scene's own seed)")
    cli.add_argument("--radar-scan-ms", type=int, default=0,
                     help="device-model radar scan duration, 0 = instant")
    cli.add_argument("--ladder", default="350,185,235",
                     help="extra process-pick acquisition heights in mm, comma separated; empty disables")
    cli.add_argument("--set", dest="overrides", action="append", default=[], metavar="KEY=VALUE",
                     help="override one Host_Configure key after all built-in configuration")
    args = cli.parse_args(argv)
    blackout_at = 6300 if args.case == "drive-blackout" else None
    render_drive = args.render_drive or blackout_at is not None
    config, model = configure(redock=True)
    config.update({"process_place.pick_lift_mm": PICK_LIFT_MM, "process_place.pick_clamp_mm": 2.4,
                   "process_place.pick_aim_mm": 3., "process_place.pick_reaim_mm": 4.,
                   "process_place.inspect_lift_mm": 235., "process_place.inspect_alt_mm": 215.,
                   "process_place.slot1_survey_mm": 290., "process_place.slot2_survey_mm": 210.,
                   "process_place.slot3_survey_mm": 290., "process_place.view_retry_ms": 900,
                   "process_place.slot2_aim_view_mm": 235., "process_place.slot3_aim_view_mm": 185.,
                   "process_place.pick_aim_prefer_travel": 0b010,
                   "process_dock.slot1_dx_mm": -20., "process_dock.slot1_dy_mm": 20.,
                   "process_dock.slot1_sweep_mm": 34.})
    if args.ladder:
        config.update({f"process_place.ladder{i + 1}_mm": float(v)
                       for i, v in enumerate(args.ladder.split(","))})
    render_buffer = args.render_buffer or args.case == "missing-support"
    track_carrier = args.physical_carrier or render_buffer
    render_raw = args.render_raw or track_carrier or args.case == "raw-short-dwell"
    if render_raw:
        configure_raw(config)
    if render_raw and render_drive:
        config.update({"process_place.inspect_alt_mm": 175., "process_place.slot2_survey_mm": 190.})
    if track_carrier:
        configure_carrier(config)
    if render_buffer:
        configure_buffer(config)
        if render_drive:
            config.update({"buffer_place.inspect_alt_mm": 175.,
                           "buffer_place.support_survey_mm": 275.,
                           "process_place.slot1_survey_mm": 200.,
                           "process_place.slot1_aim_view_mm": 185.,
                           "process_place.pick_keep_close_target": 1,
                           "process_dock.speed_mm_s": 130.,
                           "buffer_dock.speed_mm_s": 130.})
    for item in args.overrides:
        key, sep, value = item.partition("=")
        if not sep:
            cli.error("--set expects KEY=VALUE, got %r" % item)
        config[key] = float(value)
    out = args.out.resolve()
    out.mkdir(parents=True)
    record = out / "round.tlm"
    record.with_suffix(".tlm.json").write_text(json.dumps({"configure": config}), encoding="utf-8")
    rig = Rig(zone=args.zone, task=args.task, configure=config,
              radar={"scan_ms": args.radar_scan_ms} if args.radar_scan_ms else None)
    rig.features = LandmarkFeatures(rig, {"edges": True})
    rig.k230_config["LOOP_YIELD_MS"] = 100
    drive = None
    fixture_error = None
    with record.open("wb") as stream, BlenderCamera(args.blender, out / "current.png", 4, -2.6, seed=args.seed) as camera:
        if render_drive:
            drive = RenderedFeatures(rig, {"edges": True, "period_ms": 100}, 0,
                                     camera, OnnxDetector(MODEL), out, blackout_at)
            rig.features = drive
        detector = ProcessBatchCamera(rig, camera, model, out, args.exposure, args.case,
                                      render_drive=render_drive,
                                      raw_task=args.task if render_raw else None,
                                      raw_dwell_ms=925 if args.case == "raw-short-dwell" else 3100,
                                      track_carrier=track_carrier, render_buffer=render_buffer)
        if args.render_qr:
            detector.qr_renderer = RenderedQR(rig, camera, model, out, args.task)
            detector.qr = detector.qr_renderer.adapter.qr
        rig.detector = detector
        rig.on_tick = detector.on_tick
        rig.telemetry_sink = stream.write
        try:
            status = rig.run(max_iterations=3800)
        except RuntimeError as error:
            fixture_error = str(error)
            status = rig.status()
        version = camera.version
    check = replay(record, json_path=out / "replay.json")
    scores = {token: score_flat(p["slot"], RING_WORLD, p["landed"], BLOCK_DIAMETER_MM, True, False)
              for token, p in detector.placements.items()}
    fault = detector.removed or detector.repeated_aim
    fault_at = fault["ms"] if fault else blackout_at
    if args.case == "raw-short-dwell" and detector.raw.frames:
        fault_at = detector.raw.frames[0]["ms"]
    if detector.buffer is not None and detector.buffer.missing:
        fault_at = detector.buffer.missing["ms"]
    placed = detector.placements | (detector.buffer.deposits if detector.buffer is not None else {})
    votes = vote_summary(record, placed, detector.retrievals, fault_at)
    process_votes = set(votes["placement"]).intersection(detector.placements)
    passed = check["consistent"] and detector.sweep_min_mm is not None and detector.sweep_min_mm > 0
    if args.case == "nominal":
        passed = (passed and status["state"] == "DONE" and not status["time_up"] and
                  status["picks"] == status["places"] == 12 and
                  len(scores) == len(detector.retrievals) == 6 and not detector.inventory and
                  len(process_votes) == len(votes["retrieval"]) == 6 and
                  all(score["official_points"] >= 3 for score in scores.values()))
    elif args.case == "missing-retrieval":
        passed = (passed and status["state"] == "FAULT" and status["mission_fault"] == "TIMEOUT" and
                  len(scores) == len(votes["placement"]) == 3 and not detector.retrievals and
                  detector.removed is not None and not votes["clamps_after_fault"])
    elif args.case == "repeated-aim":
        passed = (passed and detector.repeated_aim is not None and status["state"] == "FAULT" and
                  status["grip_fault"] == "TIMEOUT" and not votes["clamps_after_fault"] and
                  detector.repeated_aim["transfer"] == status["transfer"][0] and
                  detector.repeated_aim["transfer"] not in detector.retrievals)
    elif args.case == "drive-blackout":
        passed = (check["consistent"] and status["state"] == "FAULT" and status["mission_fault"] == "POSE"
                  and drive.blacked_out > 0 and not votes["clamps_after_fault"])
    elif args.case == "raw-short-dwell":
        passed = (check["consistent"] and detector.raw.frames and status["stage"] == 1 and
                  status["state"] == "FAULT" and status["picks"] == 0 and
                  (status["mission_fault"] == "TIMEOUT" or status["grip_fault"] in ("TIMEOUT", "INTERLOCK")) and
                  not votes["clamps_after_fault"] and not detector.raw.contacts)
    else:
        passed = (passed and status["state"] == "FAULT" and status["stage"] == 6 and
                  status["mission_fault"] == "TIMEOUT" and detector.buffer.missing is not None and
                  len(detector.buffer.deposits) == 3 and votes["lift_only_after_fault"] and
                  len(votes["commands_after_fault"]) <= 1)
    raw_report = None
    if detector.raw is not None:
        raw_report = dict(dwell_ms=detector.raw.tray.dwell_ms, lifts=detector.raw.lifts, frames=detector.raw.frames)
        if args.case == "nominal":
            passed = passed and len(detector.raw.lifts) == 6
    carrier_report = None
    if detector.carrier is not None:
        carrier = detector.carrier
        carrier_report = dict(loads=carrier.loads, regrips=carrier.regrips,
                              remaining_slots=sorted(carrier.stock))
        if args.case == "nominal":
            passed = passed and len(carrier.loads) == len(carrier.regrips) == 12 and not carrier.stock
    buffer_report = None
    if detector.buffer is not None:
        deposits = detector.buffer.deposits
        buffer_votes = sorted(set(votes["placement"]).intersection(deposits))
        buffer_report = dict(deposits=deposits, placement_votes=buffer_votes,
                             missing_support=detector.buffer.missing,
                             remaining_layers={slot: len(stack) for slot, stack in detector.buffer.layers.items()})
        if args.case == "nominal":
            passed = passed and len(deposits) == len(buffer_votes) == 6
    drive_report = None
    if drive is not None:
        drive_report = dict(judge=detector.judge.summary(), frames=drive.frame_count,
                            with_points=drive.with_points, edges=drive.edge_count,
                            projection_error_px=drive.projection_max_px,
                            image_sha256=drive.image_digest.hexdigest(), error=drive.error,
                            blackout_at_ms=blackout_at, blacked_out_frames=drive.blacked_out,
                            point_fixes=status["fix_point"] + status["fix_pose"],
                            edge_fixes=status["fix_edge"])
        passed = (passed and not drive.error and drive.with_points > 0 and drive_report["point_fixes"] > 0
                  and not drive_report["judge"]["violation"])
        if args.case == "nominal":
            passed = passed and drive_report["judge"]["park_margin_mm"] >= 0.
    qr_report = None
    if detector.qr_renderer is not None:
        qr_report = detector.qr_renderer.frames
        if args.case == "nominal":
            passed = passed and any(row["status"] == "OK" and row["payload"] == args.task
                                    for row in qr_report)
    passed = passed and fixture_error is None
    report = dict(passed=bool(passed), case=args.case, blender=version, zone=args.zone, task=args.task,
                  status={k: status[k] for k in ("state", "stage", "mission_fault", "grip_fault", "elapsed_ms", "time_up",
                                                "picks", "places", "transfer", "operation")},
                  exact_replay=check["consistent"], steps=check["steps"], telemetry_sha256=check["sha256"],
                  renders=detector.rendered_views, minimum_dock_clearance_mm=detector.sweep_min_mm,
                  placements=detector.placements, retrievals=detector.retrievals, scores=scores, votes=votes,
                  removed_for_fault=detector.removed, repeated_aim=detector.repeated_aim,
                  drive=drive_report, qr=qr_report, raw=raw_report, carrier=carrier_report, buffer=buffer_report,
                  fixture_error=fixture_error,
                  camera_frames=detector.trace)
    (out / "result.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"zone={args.zone} {args.case}: {status['state']}, {len(scores)} placed, "
          f"{len(detector.retrievals)} retrieved, evidence={out}, pass={bool(passed)}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
