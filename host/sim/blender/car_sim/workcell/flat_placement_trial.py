"""Observe a numbered ring and release a carried block in the Blender workcell."""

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
sys.path[:0] = [str(SIM), str(SIM.parents[1] / "k230_transport_mvp")]
from actuator_loop import ActuatorLoop, decode, encode
from assets import asset_path
from build_scene import prepare_round, shoot, target_slot, write_json
from gripper_rig import JointPose, ToolDimensions, set_joint_pose, tool_contract
from workcell.carrier_kinematics import inverse_planar, LEFT_DECK_CARRIER_MM, carrier_pose, tool_target
from workcell.carrier_trial import TEST_YAW_RANGE_DEG, build_bays
from workcell.geometry import Calibration
from workcell.kinematic_grasp import MaterialBody, opposed_contact
from workcell.placement_judge import score_flat


PLANE_MM = 3.
GRIP_ABOVE_BOTTOM_MM = 47.
TRAVEL_HEIGHT_MM = 400.
RETRIEVAL_RETRY_HEIGHT_MM = 360.
DOCK_X_MM = 273.


class Workcell:
    def __init__(self, scene, rig, blocks, cad, tool, vision, out, *, bench_cargo=True):
        self.scene, self.rig, self.cad, self.tool = scene, rig, cad, tool
        self.blocks = tuple(blocks.values())
        self.vision, self.out = vision, out
        self.base, self.tcp, self.camera = (rig[name] for name in ("root", "tcp", "camera"))
        self.pose = JointPose(-90, TRAVEL_HEIGHT_MM, tool.slide_max_mm, tool.open_gap_mm)
        self.calibration = Calibration.from_vehicle()
        self.actuator = ActuatorLoop()
        self.trace = []
        self.event_id = 0
        self.held = None
        self.attach_theta_deg = None
        self.hold_offset = None
        self.bays = {}
        self.rings = {}
        self.navigate = None
        self.repark = None
        build_bays(self.base)
        if bench_cargo:
            for slot, color in enumerate((1, 5, 6), 1):
                block = blocks[1, color]
                self.bays[slot] = block
                block.hide_render = block.hide_viewport = False
        self._apply_pose(self.pose)

    def _apply_pose(self, pose):
        set_joint_pose(self.rig, pose)
        bpy.context.view_layer.update()
        if self.held is not None:
            spin = math.radians(pose.theta_deg - self.attach_theta_deg)
            self.held.location = self.tcp.matrix_world.translation + Matrix.Rotation(spin, 3, "Z") @ self.hold_offset
            self.held.rotation_euler.z = spin
            bpy.context.view_layer.update()
        self.pose = pose

    def set_body(self, position):
        if self.held is not None:
            raise ValueError("Cannot reposition the chassis while gripping cargo")
        cargo = {bay: self.base.matrix_world.inverted() @ block.location for bay, block in self.bays.items()}
        x, y, angle = position
        self.base.rotation_euler.z = angle
        self.base.location = (x, y, 0.)
        bpy.context.view_layer.update()
        for bay, location in cargo.items():
            self.bays[bay].location = self.base.matrix_world @ location
        bpy.context.view_layer.update()

    def dock(self, station, slot, lateral_mm=0.):
        """Reach a measured dock through the mission navigator or the standalone bench."""
        center = target_slot(station, slot)
        yaw = -math.pi / 2 if station == "PROCESS" else math.pi
        point = (center.x - DOCK_X_MM / 1000 * math.cos(yaw) + lateral_mm / 1000 * math.sin(yaw),
                 center.y - DOCK_X_MM / 1000 * math.sin(yaw) - lateral_mm / 1000 * math.cos(yaw), yaw)
        if self.navigate is not None:
            self.navigate(station, slot, point)
            return
        self.set_body(point)
        for bay, item in self.bays.items():
            item.location = self.base.matrix_world @ (Vector(LEFT_DECK_CARRIER_MM[bay - 1]) / 1000)
        self.trace.append({"event": "BENCH_DOCK", "station": station, "slot": slot,
                           "base_xyz_m": list(self.base.location), "yaw_rad": yaw, "carried": len(self.bays)})

    def action(self, axis, value, apply=None, observation=None):
        channel, key = {"TURRET": ("TURRET_MOVE", "theta_deg"), "LIFT": ("LIFT_MOVE", "optical_height_mm"),
                        "SLIDE": ("SLIDE_MOVE", "slide_mm"), "JAW": ("JAW_MOVE", "gap_mm"),
                        "BASE": ("BASE_VELOCITY", None)}[axis]
        self.event_id += 1
        ms = self.event_id * 100
        packet = encode({"type": "COMMAND", "axis": axis, "command": channel, "action_id": f"flat-{self.event_id}",
                         "sequence": self.event_id, "observation_id": observation, "issued_ms": ms,
                         "valid_until_ms": ms + 90, "values": {key: value} if key else value})

        def movement(values):
            before, target = self.pose, replace(self.pose, **values)
            for step in range(1, 12):
                setting = getattr(before, key) + (getattr(target, key) - getattr(before, key)) * step / 12
                self._apply_pose(replace(before, **{key: setting}))
            self._apply_pose(target)
            return {"at_position": True, "pose": asdict(self.pose)}

        messages = self.actuator.receive(packet, ms + 10, apply or movement)
        receipts = [decode(item, "RECEIPT") for item in messages]
        self.trace.append({"event": channel, "wire": packet.decode("ascii").strip(), "receipts": receipts})
        return receipts[-1]["feedback"]

    def move_tool(self, target, observation=None):
        self.action("LIFT", TRAVEL_HEIGHT_MM, observation=observation)
        self.action("TURRET", target.theta_deg)
        self.action("SLIDE", target.slide_mm)
        self.action("LIFT", target.optical_height_mm)

    def capture(self, station, wanted, name, kind="empty_rings", exposure_delta=0.):
        self.event_id += 1
        path = self.out / f"{name}.png"
        ambient = self.scene.view_settings.exposure
        self.scene.view_settings.exposure = ambient + exposure_delta
        try:
            shoot(self.scene, self.camera, path)
        finally:
            self.scene.view_settings.exposure = ambient
        plane = PLANE_MM if kind == "empty_rings" else PLANE_MM + 60
        u, v = self.calibration.project(self.pose, (DOCK_X_MM, 0., plane))
        window = [max(0, round(u - 52)), max(0, round(v - 52)),
                  min(640, round(u + 52)), min(360, round(v + 52))]
        expected_color = None if kind == "empty_rings" else wanted
        answer = self.vision({"image": str(path), "description": [station, kind, expected_color],
                              "slot": wanted if kind == "empty_rings" else None, "window": window})
        self.trace.append({"event": "RING_RGB" if kind == "empty_rings" else "TOP_RGB",
                           "id": self.event_id, "observation": answer,
                           "frame": path.name, "pose": asdict(self.pose), "exposure_delta_ev": exposure_delta})
        return answer, self.event_id

    def capture_ring(self, station, slot, name):
        start_yaw = self.pose.theta_deg
        paper_centers = []
        for attempt, (offset, exposure) in enumerate(((0., 0.), (.35, .25), (.75, .65), (1.15, .45), (1.6, 1.))):
            if offset:
                self.action("TURRET", start_yaw + offset)
            answer, observation = self.capture(station, slot, name if not attempt else f"{name}-retry-{attempt}",
                                               exposure_delta=exposure)
            entries = answer.get("rings_in_window", [])
            unread = (answer["reason"] == "SLOT_DIGIT_UNREADABLE_OR_WRONG" and len(entries) == 1
                      and entries[0]["read_slot"] is None)
            weak_outline = answer["reason"] == "REQUIRE_UNIQUE_EMPTY_CONCENTRIC_MARK" and not entries
            conflicting_material = (answer["reason"] == "MATERIAL_PREDICTED_IN_SLOT" and len(entries) == 1
                                    and entries[0]["interior_paper_fraction"] >= .92 and entries[0]["read_slot"] == slot
                                    and all(hit["color"] == 5 for hit in answer["detections_in_window"]))
            if conflicting_material:
                xy = self.calibration.unproject(self.pose, entries[0]["center"], PLANE_MM)
                if all(math.dist(xy, prior) <= 2 for prior in paper_centers):
                    paper_centers.append(xy)
                else:
                    paper_centers = [xy]
                if len(paper_centers) == 3:
                    answer = {**answer, "status": "ACQUIRED", "reason": "CONSISTENT_VISIBLE_PAPER_AND_DIGIT",
                              "center_xy": entries[0]["center"]}
                    self.trace.append({"event": "RING_CROSS_VIEW_CHECK", "observation": observation,
                                       "slot": slot, "centers_body_mm": paper_centers})
                    break
            else:
                paper_centers.clear()
            if not (unread or weak_outline or conflicting_material):
                break
        return answer, observation

    def present(self):
        self.move_tool(replace(self.pose, theta_deg=-90, optical_height_mm=TRAVEL_HEIGHT_MM,
                               slide_mm=self.tool.slide_max_mm))

    def grip(self, block, source):
        """Confirm opposing finger contact from the physical scene state."""
        body = MaterialBody(int(block["batch"]), int(block["color_id"]), tuple(v * 1000 for v in block.location))

        def clamp(values):
            tcp = tuple(v * 1000 for v in self.tcp.matrix_world.translation)
            yaw = self.base.rotation_euler.z + math.radians(self.pose.theta_deg)
            contact, reason = opposed_contact(tcp, yaw, self.pose.gap_mm, values["gap_mm"],
                                              self.tool, self.cad, (body,))
            if contact is None:
                return {"holding": False, "reason": reason}
            self._apply_pose(replace(self.pose, gap_mm=contact.supported_diameter_mm))
            self.held = block
            self.attach_theta_deg = self.pose.theta_deg
            self.hold_offset = block.location - self.tcp.matrix_world.translation
            return {"holding": True, "identity": list(contact.identity), "reason": reason, "source": source}

        receipt = self.action("JAW", 0., clamp)
        return receipt["holding"]

    def take_bay(self, slot):
        block = self.bays[slot]
        target = carrier_pose(slot, GRIP_ABOVE_BOTTOM_MM, self.tool, yaw_range=TEST_YAW_RANGE_DEG)
        if target is None:
            return False
        self.move_tool(target)
        if not self.grip(block, f"BAY_{slot}"):
            return False
        before = block.location.z
        self.action("LIFT", self.pose.optical_height_mm + 10.)
        if block.location.z <= before + .009:
            return False
        del self.bays[slot]
        return True

    def release_flat(self, station, requested_slot, bay, *, physical_probe=None, dock_offset_mm=0.):
        fixture_slot = 2 if requested_slot == 1 else 1
        if physical_probe != "wrong-digit":
            fixture_slot = requested_slot
        self.dock(station, fixture_slot, dock_offset_mm)
        self.present()
        preflight, _ = self.capture_ring(station, requested_slot, f"{station.lower()}-{requested_slot}-front")
        if preflight["status"] != "ACQUIRED":
            return {"status": "HOLD", "reason": preflight["reason"]}
        if not self.take_bay(bay):
            return {"status": "HOLD", "reason": "CARRIER_PICK_NOT_CONFIRMED"}
        self.present()
        observed, observation_id = self.capture_ring(station, requested_slot, f"{station.lower()}-{requested_slot}-held")
        if observed["status"] != "ACQUIRED":
            return {"status": "HOLD", "reason": observed["reason"], "holding": True}
        xy = self.calibration.unproject(self.pose, observed["center_xy"], PLANE_MM)
        angle = tool_target(xy, self.calibration, self.tool, *TEST_YAW_RANGE_DEG)
        if angle is None:
            return {"status": "HOLD", "reason": "RING_OUT_OF_REACH", "holding": True}
        z = self.tool.tcp_below_lens_mm - self.hold_offset.z * 1000 + PLANE_MM + 1.
        material = self.held
        target = JointPose(angle[0], z, angle[1], self.pose.gap_mm)
        offset = Matrix.Rotation(math.radians(target.theta_deg - self.attach_theta_deg), 3, "Z") @ self.hold_offset
        target_x, target_y = self.calibration.tcp_xy(target, self.tool)
        center = self.base.matrix_world @ Vector((target_x / 1000, target_y / 1000, 0.))
        center += offset
        diameter = self.cad["geometry"]["bottom_cylinder"]["diameter"] / 1000
        obstructed = any(block != material and not block.hide_render
                         and abs(block.location.z - PLANE_MM / 1000) < .060
                         and math.dist(block.location[:2], center[:2]) < diameter
                         for block in self.blocks)
        self.trace.append({"event": "VIRTUAL_PLACEMENT_CLEARANCE", "slot": requested_slot,
                           "station": station, "observation": observation_id, "blocked": obstructed})
        if obstructed:
            return {"status": "HOLD", "reason": "PLACEMENT_VOLUME_OCCUPIED", "holding": True}
        self.move_tool(target, observation=observation_id)

        def release(values):
            self.held = None
            self._apply_pose(replace(self.pose, **values))
            start = material.location.copy()
            material.location.z = PLANE_MM / 1000
            if physical_probe == "tip":
                material.rotation_euler.y = math.pi / 2
                material.location.z += .025
            bpy.context.view_layer.update()
            return {"gripper_empty": True, "release_bottom_xyz_m": list(start),
                    "settled_bottom_xyz_m": list(material.location), "variant": "geometric"}

        terminal = self.action("JAW", self.tool.open_gap_mm, release)
        self.action("LIFT", TRAVEL_HEIGHT_MM)
        self.action("SLIDE", self.tool.slide_max_mm)
        tilted = abs(material.rotation_euler.y) > math.radians(5)
        ring_world = {slot: tuple(v * 1000 for v in target_slot(station, slot)[:2]) for slot in (1, 2, 3)}
        score = score_flat(requested_slot, ring_world, tuple(v * 1000 for v in material.location[:2]),
                           self.cad["geometry"]["bottom_cylinder"]["diameter"], not tilted, tilted)
        if score["official_points"] and score["observed_slot"] == requested_slot:
            self.rings[station, requested_slot] = material
        path = self.out / f"{station.lower()}-{requested_slot}-released.png"
        shoot(self.scene, self.camera, path)
        return {"status": "PLACED" if score["official_points"] else "REFUSED_SCORE",
                "station": station, "bay": bay, "color": int(material["color_id"]),
                "release": terminal, "score": score, "witness": path.name}

    def retrieval_position(self, station, color, name):
        hit, frame = self.capture(station, color, name, "pick_top")
        if hit["status"] != "ACQUIRED":
            # Black silhouettes are cross-checked by the same R2 station detector.
            if color != 5:
                return None, None, hit["reason"]
            path = self.out / f"{name}.png"
            hit = self.vision({"image": str(path), "description": [station, "pick_top", color],
                               "window": hit["capture_window_xyxy"], "profile": [.400, .063]})
            self.trace.append({"event": "BLACK_PROFILE_REVIEW", "id": frame, "observation": hit})
            if hit["status"] != "ACQUIRED":
                return None, None, hit["reason"]
        xy = self.calibration.unproject(self.pose, hit["center_xy"], PLANE_MM + 60)
        self.action("LIFT", 320.)
        close_hit, close_frame = self.capture(station, color, f"{name}-refine", "pick_top")
        if close_hit["reason"] in {"INSUFFICIENT_TOP_CONFIDENCE", "REQUIRE_UNIQUE_COLOR_TOP"}:
            self.action("LIFT", RETRIEVAL_RETRY_HEIGHT_MM)
            close_hit, close_frame = self.capture(station, color, f"{name}-mid", "pick_top")
        if close_hit["status"] == "ACQUIRED":
            close_xy = self.calibration.unproject(self.pose, close_hit["center_xy"], PLANE_MM + 60)
            if math.dist(xy, close_xy) > 8:
                return None, None, "TOP_CENTER_DISAGREEMENT"
            xy, frame = close_xy, close_frame
        return xy, frame, None

    def retrieval_nudge(self, xy):
        # Find a small displacement that brings the observed target inside the joint bounds.
        low, high = TEST_YAW_RANGE_DEG
        for amount in range(4, 13, 2):
            for step in range(16):
                heading = step * math.tau / 16
                dx, dy = amount * math.cos(heading), amount * math.sin(heading)
                feasible = inverse_planar((xy[0] - dx, xy[1] - dy), self.calibration,
                                          self.tool, low + .6, high - .6)
                if feasible and (self.tool.slide_min_mm + 1 < feasible[1] < self.tool.slide_max_mm - 1):
                    return dx, dy
        return None

    def retrieve(self, station, slot, color, bay):
        material = self.rings.get((station, slot))
        if material is None or bay in self.bays:
            return {"status": "HOLD", "reason": "RING_OR_BAY_UNAVAILABLE"}
        self.dock(station, slot)
        self.present()
        name = f"{station.lower()}-{slot}-retrieve"
        xy, frame, fault = self.retrieval_position(station, color, name)
        if fault:
            return {"status": "HOLD", "reason": fault}
        angles = tool_target(xy, self.calibration, self.tool, *TEST_YAW_RANGE_DEG)
        if angles is None and self.repark is not None:
            delta = self.retrieval_nudge(xy)
            if delta is not None:
                self.repark(delta)
                self.present()
                xy, frame, fault = self.retrieval_position(station, color, f"{name}-repark")
                if fault:
                    return {"status": "HOLD", "reason": fault}
                angles = tool_target(xy, self.calibration, self.tool, *TEST_YAW_RANGE_DEG)
        if angles is None:
            return {"status": "HOLD", "reason": "RING_MATERIAL_OUT_OF_REACH"}
        height = PLANE_MM + GRIP_ABOVE_BOTTOM_MM + self.tool.tcp_below_lens_mm
        self.move_tool(JointPose(angles[0], height, angles[1], self.tool.open_gap_mm), observation=frame)
        if not self.grip(material, f"{station}_{slot}"):
            return {"status": "HOLD", "reason": "RING_CONTACT_UNCONFIRMED"}
        before = material.location.z
        self.action("LIFT", self.pose.optical_height_mm + 10)
        if material.location.z <= before + .009:
            return {"status": "HOLD", "reason": "RING_LIFT_UNCONFIRMED"}
        target = carrier_pose(bay, -self.hold_offset.z * 1000, self.tool, yaw_range=TEST_YAW_RANGE_DEG)
        self.move_tool(replace(target, gap_mm=self.pose.gap_mm))

        # The virtual bay reports its seating envelope before the jaws open.
        local = self.base.matrix_world.inverted() @ material.location
        residual = math.dist(tuple(v * 1000 for v in local), LEFT_DECK_CARRIER_MM[bay - 1])
        if residual > 4:
            return {"status": "HOLD", "reason": "RETURN_TO_BAY_UNCONFIRMED", "residual_mm": residual}

        def store(values):
            self.held = None
            self._apply_pose(replace(self.pose, **values))
            self.bays[bay] = material
            return {"loaded": True, "bay": bay, "residual_mm": residual}

        got = self.action("JAW", self.tool.open_gap_mm, store)
        del self.rings[station, slot]
        return {"status": "RETRIEVED", "color": color, **got}


def run(args):
    tool = ToolDimensions(**tool_contract()["nominal"])
    scene, rig, _, _, blocks, _, _, _, _ = prepare_round(args.hub, gripper=tool)
    scene.frame_set(1)
    for item in (rig["root"], rig["turret"], rig["lift"], *blocks.values()):
        item.animation_data_clear()
    for item in blocks.values():
        item.hide_render = item.hide_viewport = True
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
                cell = Workcell(scene, rig, blocks, cad, tool, vision, args.out)
                if args.sequence:
                    results = []
                    for slot in (1, 2, 3):
                        result = cell.release_flat("PROCESS", slot, slot)
                        results.append(result)
                        if result["status"] != "PLACED":
                            break
                    if len(cell.rings) == 3:
                        for slot, color in enumerate((1, 5, 6), 1):
                            result = cell.retrieve("PROCESS", slot, color, slot)
                            results.append(result)
                            if result["status"] != "RETRIEVED":
                                break
                    report = {"status": "SEQUENCE_CONFIRMED" if len(results) == 6 and len(cell.bays) == 3
                              else "SEQUENCE_INCOMPLETE", "results": results, "final_bays": sorted(cell.bays)}
                else:
                    if args.physical_probe == "occupied":
                        other = blocks[2, 6]
                        other.location = target_slot(args.station, args.slot)
                        other.hide_render = other.hide_viewport = False
                    report = cell.release_flat(args.station, args.slot, 1, dock_offset_mm=args.dock_offset_mm,
                                               physical_probe=args.physical_probe)
                write_json(args.out / "flat_placement.json", {"result": report, "trace": cell.trace})
            finally:
                proc.stdin.close()
            if proc.wait(timeout=15) != 0:
                raise RuntimeError("Frozen perception subprocess failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--python", type=Path, required=True)
    parser.add_argument("--station", choices=("PROCESS", "BUFFER"), default="PROCESS")
    parser.add_argument("--slot", type=int, choices=(1, 2, 3), default=2)
    parser.add_argument("--dock-offset-mm", type=float, default=0.)
    parser.add_argument("--physical-probe", choices=("tip", "wrong-digit", "occupied"))
    parser.add_argument("--sequence", action="store_true")
    run(parser.parse_args(sys.argv[sys.argv.index("--") + 1:]))
