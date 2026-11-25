"""Episode navigator using a noisy encoder and a kinematic virtual STM32."""

from dataclasses import asdict
import math
import random

from gripper_rig import JointPose
from rig_trial import extents
from road_trial import sample_frame
from route_control import BodyPose, Twist, WaypointFollower, angle_delta, integrate, route_leg, workcell_dock


TICK_S = .12
MAX_LEG_TICKS = 420


class Navigator:
    def __init__(self, cell, start, seed, frame_faults=False):
        self.cell = cell
        self.site = (start, None)
        self.origin = workcell_dock(start)
        self.rng = random.Random(seed)
        self.rows = []
        self.tick = 0
        self.deployed_at_m = None
        self.road_frames = []
        self.last_road_tick = -100
        self.previous_near = False
        self.frame_faults = frame_faults
        self.frame_fault_phase = seed % 9
        self.cell.set_body(self.origin)
        dimensions = self.cell.tool
        self.cell._apply_pose(JointPose(90., 330., dimensions.slide_min_mm, dimensions.gap_min_mm))
        self.stowed_extent = extents(self.cell.rig)
        self.travel_clearance = None

    def measure_arm(self):
        from mathutils import Vector

        inverse = self.cell.base.matrix_world.inverted()
        meshes = [obj for obj in self.cell.rig["collection"].objects
                  if obj.type == "MESH" and obj.name.startswith("GRIPPER |")]
        points = [inverse @ obj.matrix_world @ Vector(point) for obj in meshes for point in obj.bound_box]
        return {"gripper_lowest_m": min(p.z for p in points),
                "extended_right_m": max(p.x for p in points),
                "gripper_mesh_count": len(meshes)}

    def observe_road(self, odometry, command):
        # T04 validated the north straight in this camera orientation.
        if (self.deployed_at_m is None or abs(odometry.x_m) > .06 or abs(odometry.yaw_rad) > .1
                or not .23 <= odometry.y_m <= .54 or abs(command.vy_mps) < .12
                or self.tick - self.last_road_tick < 3):
            return command, None
        self.last_road_tick = self.tick
        self.cell.event_id += 1
        frame_id = self.cell.event_id
        folder = self.cell.out
        path = folder / f"road-{self.tick:04d}.png"
        cam = self.cell.camera
        data = sample_frame(self.cell.scene, self.cell.rig, cam, path, "ROAD_SIDE", frame_id, frame_id * 100)
        fault = (len(self.road_frames) + self.frame_fault_phase) % 9 if self.frame_faults else -1
        age_ms = 240 if fault == 1 else 40
        if fault == 0:
            observed = {"status": "UNKNOWN", "reason": "INJECTED_FRAME_DROP"}
        else:
            observed = self.cell.vision({**data, "kind": "road", "received_ms": frame_id * 100 + age_ms,
                                         "previously_near": self.previous_near})
        self.previous_near = observed["status"] == "NEAR"
        correction = 0.
        if observed["status"] != "UNKNOWN":
            correction = max(-.025, min(.025, (observed["gap_mm"] - 60) * .001))
        self.road_frames.append({"frame_id": frame_id, "tick": self.tick, "image": str(path),
                                 "observation": observed, "lateral_correction_mps": correction,
                                 "age_ms": None if fault == 0 else age_ms,
                                 "injected_fault": "DROP" if fault == 0 else "DELAY" if fault == 1 else None})
        vx = max(-.30, min(.30, command.vx_mps + correction))
        return Twist(vx, command.vy_mps, command.yaw_rate_rad_s), frame_id

    def to(self, station, slot=None, dock=None):
        if self.cell.held is not None:
            raise ValueError("CARGO_IN_CLAW_AT_TRAVEL")
        if slot is None and station in ("PROCESS", "BUFFER"):
            slot = 2
        destination = (station, slot)
        dock = dock or workcell_dock(station, slot)
        base = self.cell.base
        actual = BodyPose(base.location.x, base.location.y, base.rotation_euler.z)
        if math.dist((actual.x_m, actual.y_m), dock[:2]) <= .00045 and abs(angle_delta(dock[2], actual.yaw_rad)) <= .002:
            self.site = destination
            return
        path = route_leg(self.site, destination, (actual.x_m, actual.y_m, actual.yaw_rad), dock)
        follower = WaypointFollower(path, position_tol_m=.00045, yaw_tol_rad=.002)
        if self.deployed_at_m is not None:
            self.cell.present()
        start = actual
        first_tick = self.tick
        samples = []
        for _ in range(MAX_LEG_TICKS):
            odometry = BodyPose(
                actual.x_m + self.rng.uniform(-.00012, .00012),
                actual.y_m + self.rng.uniform(-.00012, .00012),
                actual.yaw_rad + self.rng.uniform(-.0004, .0004),
            )
            speed = follower.update(odometry, TICK_S)
            speed, observation = self.observe_road(odometry, speed)
            old = actual

            def apply(tx):
                nonlocal actual
                actual = integrate(old, Twist(**tx), TICK_S)
                self.cell.set_body((actual.x_m, actual.y_m, actual.yaw_rad))
                return {"moving": speed != Twist(0., 0., 0.), "held": False, "bay_count": len(self.cell.bays)}

            self.cell.action("BASE", asdict(speed), apply, observation=observation)
            self.tick += 1
            if self.deployed_at_m is None:
                distance = math.dist((actual.x_m, actual.y_m), self.origin[:2])
                if distance >= .040:
                    self.cell.present()
                    self.deployed_at_m = distance
                    self.travel_clearance = self.measure_arm()
            samples.append({
                "tick": self.tick, "estimated_pose": list(asdict(odometry).values()),
                "integrated_pose": list(asdict(actual).values()), "waypoint": follower.index,
                "arm_deployed": self.deployed_at_m is not None,
            })
            if follower.done:
                break
        position_error_mm = 1000 * math.dist((actual.x_m, actual.y_m), dock[:2])
        self.rows.append({
            "from": list(self.site), "to": list(destination), "first_tick": first_tick,
            "path_m_rad": path, "integrated_start": list(asdict(start).values()), "samples": samples,
            "arrival_error_mm": position_error_mm, "arrival_verified": follower.done and position_error_mm <= .8,
            "control": "ODOMETRY_WAYPOINT",
        })
        if not self.rows[-1]["arrival_verified"]:
            raise RuntimeError(f"NAVIGATION_DID_NOT_ARRIVE {station} {slot}: {position_error_mm:.3f} mm")
        self.site = destination
