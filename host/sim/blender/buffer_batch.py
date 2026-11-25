"""Independent BUFFER staging and stack measurements from measured arm poses."""

import math

from host.sim.blender.car_sim.workcell.kinematic_grasp import MaterialBody
from host.sim.blender.car_sim.workcell.placement_judge import score_flat
from host.sim.blender.process_closed_loop import (
    BLOCK_DIAMETER_MM, BLOCK_GRIP_MM, BLOCK_HEIGHT_MM, PANEL_MM, RELEASE_MM, RING_BODY, TCP_BELOW_MM,
)

BUFFER_RINGS = {1: (2325., 1350.), 2: (2325., 1200.), 3: (2325., 1050.)}
# Rotated from the corresponding PROCESS offsets and swept against the field mask.
BUFFER_OFFSETS = {1: (20., 20., 0., 34.), 2: (0., -5., -10., 30.), 3: (-5., -90., -22., 16.)}


def configure_buffer(config):
    config.update({"buffer_place.enabled": 1, "buffer_place.ring_aim": 1,
                   "buffer_place.ring_z_mm": PANEL_MM, "buffer_place.top_z_mm": PANEL_MM + BLOCK_HEIGHT_MM,
                   "buffer_place.release_lift_mm": RELEASE_MM, "buffer_place.inspect_lift_mm": 235.,
                   "buffer_place.inspect_alt_mm": 190., "buffer_place.support_survey_mm": 325.,
                   "buffer_place.view_retry_ms": 900,
                   "buffer_place.tolerance_mm": 6., "buffer_place.settle_ms": 80, "buffer_place.frames": 3,
                   "buffer_dock.timeout_ms": 4000, "buffer_dock.speed_mm_s": 100.})
    for slot, (x, y) in RING_BODY.items():
        config[f"buffer_place.slot{slot}_x_mm"] = x
        config[f"buffer_place.slot{slot}_y_mm"] = y
    for slot, values in BUFFER_OFFSETS.items():
        for key, value in zip(("dx_mm", "dy_mm", "dyaw_deg", "sweep_mm"), values):
            config[f"buffer_dock.slot{slot}_{key}"] = value


class BufferFixture:
    def __init__(self, case):
        self.case = case
        self.layers = {}
        self.deposits = {}
        self.missing = None

    def observe_target(self, status):
        ident, _, _, color, slot, layer, pickup, carrier = status["transfer"]
        if (self.case == "missing-support" and self.missing is None and status["stage"] == 6 and
                status["mission"] == "TARGET" and not carrier and not pickup and layer == 2):
            self.layers.pop(slot)
            self.missing = dict(transfer=ident, slot=slot, color=color, ms=status["now_ms"])

    def deposit(self, status, arm, xy):
        ident, _, batch, color, slot, layer, pickup, carrier = status["transfer"]
        current = self.layers.setdefault(slot, [])
        if pickup or carrier or ident in self.deposits or layer != len(current) + 1 or layer not in (1, 2):
            raise RuntimeError(f"Invalid BUFFER inventory for transfer {ident}")
        height = PANEL_MM + BLOCK_HEIGHT_MM * (layer - 1)
        gap = arm["lift_mm"] - TCP_BELOW_MM - BLOCK_GRIP_MM - height
        if not 0. <= gap <= 3.:
            raise RuntimeError(f"Invalid BUFFER release gap for {ident}: {gap} mm")
        if layer == 1:
            result = score_flat(slot, BUFFER_RINGS, xy, BLOCK_DIAMETER_MM, True, False)
            if result["official_points"] < 3:
                raise RuntimeError(f"BUFFER flat placement {ident} missed the ring: {result}")
        else:
            lower = current[0]
            offset = math.dist(lower.bottom_xyz_mm[:2], xy)
            if lower.color != color or offset > 8.:
                raise RuntimeError(f"BUFFER upper placement {ident} unsupported: {offset} mm")
            result = dict(supported=True, offset_mm=offset, lower_color=lower.color,
                          height_difference_mm=BLOCK_HEIGHT_MM)
        current.append(MaterialBody(batch, color, (*xy, height)))
        self.deposits[ident] = dict(slot=slot, batch=batch, color=color, layer=layer, gap_mm=gap,
                                   landed_mm=(*xy, height), **result)

    def scene_materials(self, block_path):
        return [dict(glb=block_path, color=piece.color, bottom_mm=piece.bottom_xyz_mm)
                for stack in self.layers.values() for piece in stack]
