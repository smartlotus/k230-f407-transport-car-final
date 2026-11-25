"""R3.5 comparative navigation using two RGB position estimators and range sensing."""

from dataclasses import asdict
import math

import bpy

from build_scene import shoot
from mission_nav import Navigator, TICK_S
from r35_radar import NORTH_BLOCKER, blocked, north_detour, scan, world_points
from route_control import BodyPose, Twist, WaypointFollower, angle_delta, integrate, route_leg, workcell_dock


CAPTURE_PERIOD = 10  # 1.2 virtual s between full-scene navigation images.
SCAN_PERIOD = 3
MAX_LEG_TICKS = 800
POSE_GATE_M = .085
FUSED_GAIN = .025
CORRECTION_LIMIT_M = .00125
ZERO = Twist(0., 0., 0.)


def add_blocker(fixtures, config):
    if config is None:
        return None
    x, y = config["center_m"]
    radius = config["radius_m"]
    height = .035
    bpy.ops.mesh.primitive_cylinder_add(vertices=48, radius=radius, depth=height,
                                       location=(x, y, height / 2))
    obj = bpy.context.object
    obj.name = NORTH_BLOCKER
    mat = bpy.data.materials.new("R35 blocker black matte")
    mat.diffuse_color = (.012, .012, .012, 1.)
    obj.data.materials.append(mat)
    obj.hide_render = obj.hide_viewport = config["active_from_tick"] > 0
    fixtures.append({"name": obj.name, "center_m": [x, y], "radius_m": radius,
                     "top_m": height, "active_from_tick": config["active_from_tick"]})
    return obj


class SensorNavigator(Navigator):
    def __init__(self, cell, case, fixtures, obstacle, xy_request, policy):
        super().__init__(cell, case["start_id"], case["seed"], case.get("frame_faults", False))
        self.xy_request = xy_request
        self.mission_policy = policy
        self.fixtures = fixtures
        self.obstacle = obstacle
        self.encoder = self.last_plant = BodyPose(*self.origin)
        self.correction = (0., 0.)
        self.xy_frames = []
        self.radar_frames = []
        self.reroutes = []
        self.last_radar = None
        self.last_image_tick = -CAPTURE_PERIOD
        self.motion_effect_ticks = 0
        self.stops = []

    def sensor_report(self):
        return {"policy": self.mission_policy, "vision_observations": self.xy_frames,
                "radar_scans": self.radar_frames, "reroutes": self.reroutes, "stops": self.stops,
                "motion_effect_ticks": self.motion_effect_ticks}

    def read_encoder(self, plant):
        # Simulate incremental wheel/gyro observations. Only the start prior is absolute.
        last = self.last_plant
        self.last_plant = plant
        prev = self.encoder
        self.encoder = BodyPose(
            prev.x_m + (plant.x_m - last.x_m) * 1.0004,
            prev.y_m + (plant.y_m - last.y_m) * .9996,
            prev.yaw_rad + angle_delta(plant.yaw_rad, last.yaw_rad) * 1.00006,
        )
        return BodyPose(self.encoder.x_m + self.rng.uniform(-.00012, .00012),
                        self.encoder.y_m + self.rng.uniform(-.00012, .00012),
                        self.encoder.yaw_rad + self.rng.uniform(-.0004, .0004))

    def estimated(self, encoder):
        return BodyPose(encoder.x_m + self.correction[0], encoder.y_m + self.correction[1],
                        encoder.yaw_rad)

    def control_stop_reason(self):
        return None

    def baseline_control_pose(self, encoder):
        return encoder

    def count_imu_effect(self, follower, encoder):
        pass

    def capture_xy(self, encoder, plant):
        if self.tick - self.last_image_tick < CAPTURE_PERIOD:
            return False
        self.last_image_tick = self.tick
        camera = self.cell.rig["camera"]
        # Only the camera-to-body calibration is used to form the navigation measurement.
        local = (self.cell.base.matrix_world.inverted() @ camera.matrix_world).translation
        cos, sin = math.cos(encoder.yaw_rad), math.sin(encoder.yaw_rad)
        dx, dy = cos * local.x - sin * local.y, sin * local.x + cos * local.y
        prior = [encoder.x_m + dx, encoder.y_m + dy]
        folder = self.cell.out / "camera-xy"
        image = folder / f"xy-{self.tick:05d}.png"
        shoot(self.cell.scene, camera, image)
        obs = self.xy_request({"image": str(image), "tick": self.tick, "prior_m": prior})
        key = "raw_camera_xy_m" if self.mission_policy == "strict" else "conditioned_camera_xy_m"
        candidate = obs[key]
        innovation = (0., 0.) if candidate is None else (candidate[0] - prior[0], candidate[1] - prior[1])
        distance = math.hypot(*innovation)
        good = candidate is not None and distance <= POSE_GATE_M and obs["local_visual_mass"] >= .0001
        applied = (0., 0.)
        if good and self.mission_policy == "fused":
            gain = min(FUSED_GAIN, CORRECTION_LIMIT_M / max(distance, 1e-9))
            applied = innovation[0] * gain, innovation[1] * gain
        elif good and self.mission_policy == "strict":
            applied = tuple(innovation)
        self.correction = applied
        row = {"tick": self.tick, "image": str(image), "encoder_prior_camera_m": prior,
               **obs, "used": good, "body_correction_m": applied,
               "observed_truth_camera_m": list(camera.matrix_world.translation[:2]),
               "body_encoder_error_m": math.hypot(encoder.x_m - plant.x_m, encoder.y_m - plant.y_m)}
        self.xy_frames.append(row)
        return True

    def capture_radar(self, actual, estimate):
        if self.last_radar is not None and self.tick - self.last_radar.tick < SCAN_PERIOD:
            return False
        if (self.obstacle is not None and self.obstacle.hide_render
                and self.tick >= self.fixtures[-1]["active_from_tick"]):
            self.obstacle.hide_render = self.obstacle.hide_viewport = False
            bpy.context.view_layer.update()
        self.last_radar = scan(actual, self.fixtures, self.tick)
        self.radar_frames.append({
            "tick": self.tick, "beams": 240, "returns": self.last_radar.returns,
            "estimated_body_pose": asdict(estimate),
        })
        return True

    def record_leg(self, destination, start, first_tick, samples, full, dock):
        if not samples:
            return False
        endpoint = samples[-1]["integrated_pose"]
        error = math.dist(endpoint[:2], dock[:2])
        verified = full and error <= .008 and abs(angle_delta(dock[2], endpoint[2])) <= .012
        self.rows.append({"from": list(self.site), "to": list(destination), "first_tick": first_tick,
                          "integrated_start": list(asdict(start).values()), "samples": samples,
                          "arrival_error_mm": error * 1000., "arrival_verified": verified,
                          "control": getattr(self, "navigation_control", f"CAMERA_XY_{self.mission_policy.upper()}_AND_RADAR")})
        if full:
            self.site = destination
        return full

    def stop(self, destination, start, first_tick, samples, dock, reason):
        self.stops.append({"tick": self.tick, "reason": reason, "to": destination})
        self.cell.action("BASE", asdict(ZERO),
                         lambda _: {"moving": False, "held": False, "bay_count": len(self.cell.bays)})
        self.record_leg(destination, start, first_tick, samples, False, dock)
        raise RuntimeError(reason)

    def nudge(self, delta_mm):
        """Advance a relative, RGB-derived distance using the same radar and encoder path."""
        start = self.encoder
        cos, sin = math.cos(start.yaw_rad), math.sin(start.yaw_rad)
        dx, dy = (value / 1000 for value in delta_mm)
        self.to(*self.site, dock=(start.x_m + dx * cos - dy * sin,
                                 start.y_m + dx * sin + dy * cos, start.yaw_rad))

    def to(self, station, slot=None, dock=None):
        if self.cell.held is not None:
            raise ValueError("CARGO_IN_CLAW_AT_TRAVEL")
        if slot is None and station in ("PROCESS", "BUFFER"):
            slot = 2
        destination = station, slot
        dock = dock or workcell_dock(station, slot)
        base = self.cell.base
        start = actual = BodyPose(base.location.x, base.location.y, base.rotation_euler.z)
        encoder = self.read_encoder(actual)
        estimate = self.estimated(encoder)
        if self.site == destination and math.dist((estimate.x_m, estimate.y_m), dock[:2]) <= .0006:
            return
        first_tick = self.tick
        path = route_leg(self.site, destination, tuple(asdict(estimate).values()), dock)
        follower = WaypointFollower(path, position_tol_m=.00055, yaw_tol_rad=.002)
        samples = []
        applied_detour = False
        if self.deployed_at_m is not None:
            self.cell.present()
        for _ in range(MAX_LEG_TICKS):
            encoder = self.read_encoder(actual)
            if reason := self.control_stop_reason():
                self.stop(destination, start, first_tick, samples, dock, reason)
            fresh_xy = self.capture_xy(encoder, actual)
            if self.mission_policy == "strict" and fresh_xy and not self.xy_frames[-1]["used"]:
                self.capture_radar(actual, encoder)
                self.stop(destination, start, first_tick, samples, dock, "VISION_XY_OUTSIDE_GATE")
            blend_xy = self.mission_policy != "fused" or math.dist((encoder.x_m, encoder.y_m), dock[:2]) > .020
            estimate = self.estimated(encoder) if blend_xy else encoder
            fresh_radar = self.capture_radar(actual, estimate)
            if fresh_radar and not follower.done:
                points = world_points(self.last_radar, estimate)
                remaining = [tuple(asdict(estimate).values()), *path[follower.index:]]
                if blocked(remaining, points):
                    revised = north_detour(remaining, points)
                    if revised is not None and not applied_detour:
                        lane, path = revised
                        follower = WaypointFollower(path, position_tol_m=.00055, yaw_tol_rad=.002)
                        self.reroutes.append({"tick": self.tick, "to": destination, "lane": lane,
                                              "rejected_path": remaining, "path": path,
                                              "ray_hit_points_m": points})
                        applied_detour = True
                    else:
                        self.stop(destination, start, first_tick, samples, dock, "RADAR_NO_CLEAR_ROUTE")
            alternative = None
            baseline = self.baseline_control_pose(encoder)
            if blend_xy:
                self.count_imu_effect(follower, encoder)
            if blend_xy and (math.hypot(estimate.x_m-baseline.x_m, estimate.y_m-baseline.y_m) > .00001
                             or abs(angle_delta(estimate.yaw_rad,baseline.yaw_rad)) > .00001):
                # Compare from exactly the same waypoint state.
                index, within = follower.index, follower.within
                alternative = follower.update(baseline, TICK_S)
                follower.index, follower.within = index, within
            speed = follower.update(estimate, TICK_S)
            if alternative is not None:
                self.motion_effect_ticks += speed != alternative
            if self.mission_policy == "fused":
                speed, observation = self.observe_road(estimate, speed)
            else:
                observation = None
            before = actual

            def apply(tx):
                nonlocal actual
                actual = integrate(before, Twist(**tx), TICK_S)
                self.cell.set_body((actual.x_m, actual.y_m, actual.yaw_rad))
                return {"moving": speed != ZERO, "held": False, "bay_count": len(self.cell.bays)}

            self.cell.action("BASE", asdict(speed), apply, observation=observation)
            sample = {"tick": self.tick, "estimated_pose": list(asdict(estimate).values()),
                      "integrated_pose": list(asdict(actual).values()), "waypoint": follower.index,
                      "radar_tick": self.last_radar.tick, "arm_deployed": self.deployed_at_m is not None}
            samples.append(sample)
            self.tick += 1
            if self.deployed_at_m is None:
                # Deployment is based on measured motion from the known bay.
                distance = math.dist((estimate.x_m, estimate.y_m), self.origin[:2])
                if distance >= .040:
                    self.cell.present()
                    self.deployed_at_m = distance
                    self.travel_clearance = self.measure_arm()
            if follower.done:
                break
        if not self.record_leg(destination, start, first_tick, samples, follower.done, dock):
            raise RuntimeError(f"NAVIGATION_DID_NOT_ARRIVE {station} {slot}")
