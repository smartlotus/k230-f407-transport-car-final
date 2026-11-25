"""Independent carrier-bay geometry and inventory for the Blender round."""

import math

from host.ref.arm_kin import tcp
from host.sim.blender.car_sim.workcell.kinematic_grasp import MaterialBody, opposed_contact, test_lift
from host.sim.blender.process_closed_loop import BLOCK_GRIP_MM, PROCESS_GEOM, TCP_BELOW_MM
from host.sim.blender.raw_batch import GRASP_MM
from host.sim.blender.workcell_closed_loop import body_to_world

# Left-deck carrier in the archived workcell's body frame.
BAYS_MM = ((-100., 65., 81.), (-100., -10., 81.), (-100., -85., 81.))
PROCESS_PICK_GRIP_MM = 50.
MAX_BAY_ERROR_MM = 4.


def configure_carrier(config):
    config.update({"carrier.enabled": 1, "carrier.pick_grip_mm": BLOCK_GRIP_MM,
                   "carrier.raw_grip_mm": GRASP_MM, "carrier.process_grip_mm": PROCESS_PICK_GRIP_MM,
                   "carrier.release_clearance_mm": 1.})
    for slot, center in enumerate(BAYS_MM, 1):
        for axis, value in zip("xyz", center):
            config[f"carrier.bay{slot}_{axis}_mm"] = value


def body_center_after_grasp(point, theta, contact):
    """Rotate the measured grasp offset with the gripper."""
    cross, along = contact.cross_center_offset_mm, contact.along_center_offset_mm
    c, s = math.cos(theta), math.sin(theta)
    return point[0] + c * cross - s * along, point[1] + s * cross + c * along


class CarrierFixture:
    def __init__(self, tool, cad):
        self.tool = tool
        self.cad = cad
        self.stock = {}
        self.loads = {}
        self.contacts = {}
        self.regrips = {}

    def observe(self, rig, status, source_contacts):
        transfer, _, batch, color, slot, _, pickup, carrier = status["transfer"]
        phase = status["grip_stage"]
        if not carrier or phase not in ("VERIFY", "CLAMP", "PROOF"):
            return
        feedback = rig.car.arm_feedback()
        pose = feedback["actual"]
        yaw = math.radians(pose["yaw_deg"])
        tip_xy = tcp(PROCESS_GEOM, yaw, pose["slide_mm"])
        tip = (*tip_xy, pose["lift_mm"] - TCP_BELOW_MM)
        if phase == "VERIFY" and not pickup and transfer not in self.loads:
            if feedback["holding"] or feedback["contact"] or pose["gap_mm"] < self.tool.open_gap_mm - 1.:
                return
            self._load(transfer, slot, (batch, color), tip, yaw, status["stage"], source_contacts)
        elif phase == "CLAMP" and pickup and transfer not in self.contacts and feedback["contact"]:
            contact, reason = opposed_contact(tip, yaw, self.tool.open_gap_mm, 0.,
                                               self.tool, self.cad, self.stock.values())
            if contact is None or contact.identity != (batch, color) or self.stock.get(slot) is None:
                raise RuntimeError(f"Carrier regrip {transfer} failed independent contact check: {reason}, {tip}")
            self.contacts[transfer] = (contact, tip)
        elif phase == "PROOF" and pickup and transfer not in self.regrips and feedback["holding"]:
            contact, initial = self.contacts[transfer]
            result = test_lift(contact, initial, tip)
            if not result["holding"]:
                raise RuntimeError(f"Carrier regrip {transfer} failed independent lift check: {result}")
            self.stock.pop(slot)
            self.regrips[transfer] = dict(result, slot=slot, batch=batch, color=color,
                                          error_mm=math.hypot(contact.cross_center_offset_mm,
                                                              contact.along_center_offset_mm))

    def _load(self, transfer, slot, identity, tip, yaw, stage, source_contacts):
        contact, *_ = source_contacts[transfer - 1]
        if contact.identity != identity or slot in self.stock:
            raise RuntimeError(f"Unexpected material identity or occupancy for carrier load {transfer}")
        center = BAYS_MM[slot - 1]
        grip_height = GRASP_MM if stage in (1, 4) else PROCESS_PICK_GRIP_MM
        xy = body_center_after_grasp(tip, yaw, contact)
        clearance = tip[2] - grip_height - center[2]
        error = math.dist(xy, center[:2])
        if not 0. <= clearance <= 3. or error > MAX_BAY_ERROR_MM:
            raise RuntimeError(f"Carrier load {transfer} missed bay {slot}: {clearance=}, {error=}")
        self.stock[slot] = MaterialBody(*identity, (*xy, center[2]))
        self.loads[transfer] = dict(slot=slot, batch=identity[0], color=identity[1], body_bottom_mm=(*xy, center[2]),
                                    clearance_mm=clearance, error_mm=error)

    def scene_materials(self, truth, block_path):
        return [dict(glb=block_path, color=piece.color,
                     bottom_mm=(*body_to_world(truth, piece.bottom_xyz_mm[:2]), piece.bottom_xyz_mm[2]))
                for piece in self.stock.values()]
