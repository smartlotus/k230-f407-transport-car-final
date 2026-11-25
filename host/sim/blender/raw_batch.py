"""Render persisting raw workpieces on the archived turntable."""

import math
import shutil

from host.ref.camera import lens_body
from host.sim.blender.car_sim.workcell.kinematic_grasp import MaterialBody, opposed_contact, test_lift
from host.sim.blender.car_sim.workcell.turntable import Turntable, close_window
from host.sim.blender.closed_loop import place_camera
from host.sim.blender.process_closed_loop import BLOCK_HEIGHT_MM, CAMERA_ARM, PROFILE, arm_tcp_world
from host.sim.blender.workcell_closed_loop import TABLE_MM, TCP_BELOW_MM, TopFaceFrame

TABLE_CENTER_MM = (1200., -70.)
CUP_RADIUS_MM = 120.
GRASP_MM = 56.
TOP_MM = TABLE_MM + BLOCK_HEIGHT_MM


def configure_raw(config):
    config.update({"site.raw_dock_dx_mm": -45., "raw_pickup.enabled": 1,
                   "raw_pickup.top_z_mm": TOP_MM, "raw_pickup.grasp_z_mm": TABLE_MM + GRASP_MM,
                   "raw_pickup.aim_view_mm": 260., "raw_pickup.settle_ms": 80,
                   "raw_pickup.clamp_tol_mm": 2.4, "raw_pickup.close_reaim_limit_mm": 4.})


class RawTurntable:
    def __init__(self, rig, camera, model, out, adapter, block_path, task, cad, tool, dwell_ms):
        self.rig = rig
        self.camera = camera
        self.model = model
        self.out = out
        self.adapter = adapter
        self.block_path = block_path
        self.orders = tuple(tuple(map(int, encoded[:3])) for encoded in task.split("+")[::2])
        self.cad = cad
        self.tool = tool
        self.tray = Turntable(direction=1, revolution_ms=6000, dwell_ms=dwell_ms)
        self.batch = None
        self.origin_ms = 0
        self.previous_request = None
        self.last_sample = None
        self.saved = set()
        self.removed = set()
        self.contacts = {}
        self.lifts = {}
        self.frames = []

    def _table(self, now):
        angle, feedback = self.tray.state(now - self.origin_ms)
        feedback["sampled_ms"] = now
        if feedback["stop_until_ms"] is not None:
            feedback["stop_until_ms"] += self.origin_ms
        contents = []
        for index, color in enumerate(self.orders[self.batch - 1]):
            if (self.batch, color) in self.removed:
                continue
            theta = math.pi / 2 + index * math.tau / 3 - angle
            xy = (TABLE_CENTER_MM[0] + CUP_RADIUS_MM * math.cos(theta),
                  TABLE_CENTER_MM[1] + CUP_RADIUS_MM * math.sin(theta))
            contents.append(MaterialBody(self.batch, color, (*xy, TABLE_MM)))
        return contents, feedback

    def detect(self, frame, target):
        import numpy as np
        from PIL import Image

        status = self.rig.status()
        token, _, batch, *_ = status["transfer"]
        now = status["now_ms"]
        if self.batch != batch:
            self.batch = batch
            self.origin_ms = now
            self.last_sample = None
        bodies, feedback = self._table(now)
        arm = self.rig.car.arm_feedback()["actual"]
        view = dict(theta_rad=math.radians(arm["yaw_deg"]), height_mm=arm["lift_mm"])
        request = place_camera(self.rig.truth(), lens_body(CAMERA_ARM, view), view, self.model)
        request.update(workcell=True, exposure=-2.0, blocks=[
            dict(glb=self.block_path, color=body.color, bottom_mm=body.bottom_xyz_mm) for body in bodies])
        if self.previous_request != request:
            self.camera.render(request)
            with Image.open(self.camera.output) as image:
                self.image = TopFaceFrame(np.asarray(image.convert("RGB")))
            self.previous_request = request
        obs = self.adapter.detect("COLOR", {**frame, "image": self.image, "camera_id": "ARM",
                                           "is_simulated": False, "image_profile": PROFILE},
                                  target_id=target, station="RAW")
        if obs["status"] == "OK" and obs["stable"]:
            self.last_sample = feedback
        phase = status["grip_stage"]
        self.frames.append(dict(transfer=token, ms=now, color=target, phase=phase, lift_mm=arm["lift_mm"],
                                status=obs["status"], stable=obs["stable"], frame_id=obs["frame_id"],
                                u_px=obs.get("u_px"), v_px=obs.get("v_px"), reason=obs.get("reason"),
                                stop_id=feedback["stop_id"], moving=feedback["moving"]))
        name = f"raw-{token:02d}-{phase.lower()}.png"
        if name not in self.saved:
            shutil.copyfile(self.camera.output, self.out / name)
            self.saved.add(name)
        return obs

    def on_tick(self, status):
        token, _, batch, color, _, _, pick, carrier = status["transfer"]
        phase = status["grip_stage"]
        if status["stage"] not in (1, 4) or not pick or carrier or phase not in ("CLAMP", "PROOF"):
            return
        feedback = self.rig.car.arm_feedback()
        arm = feedback["actual"]
        truth = self.rig.truth()
        tip = (*arm_tcp_world(truth, arm), arm["lift_mm"] - TCP_BELOW_MM)
        if phase == "CLAMP" and feedback["contact"] and token not in self.contacts:
            bodies, current = self._table(status["now_ms"])
            theta = math.radians(truth[2] + arm["yaw_deg"])
            contact, reason = opposed_contact(tip, theta, self.tool.open_gap_mm, 0., self.tool, self.cad, bodies)
            window = close_window(self.last_sample, current, status["now_ms"]) if self.last_sample else None
            if contact is None or contact.identity != (batch, color) or not window or not window["allow"]:
                raise RuntimeError(f"RAW transfer {token} rejected by the independent judge: {reason}, {window}")
            self.contacts[token] = (contact, tip, window)
        if phase == "PROOF" and feedback["holding"] and token not in self.lifts:
            contact, initial, window = self.contacts[token]
            result = test_lift(contact, initial, tip)
            if not result["holding"]:
                raise RuntimeError(f"RAW transfer {token} failed its independent trial lift: {result}")
            self.lifts[token] = dict(result, batch=batch, color=color, window=window,
                                     contact_error_mm=math.hypot(contact.cross_center_offset_mm,
                                                                 contact.along_center_offset_mm))
            self.removed.add((batch, color))
