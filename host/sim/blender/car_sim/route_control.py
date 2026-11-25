"""Waypoint progression driven by odometry and integrated motion receipts."""

from dataclasses import dataclass
import math

from round_plan import HUB, NORTH, SITE_PATHS, _site_path


WORKCELL_X_M = .273
RAW_DOCK_Y_M = 1.27 - .09 - .289
CONTINUOUS_APPROACH = {
    "QR": [HUB, (0., .054, -math.pi / 2), (.95, .054, -math.pi / 2), SITE_PATHS["QR"][-1]],
    "RAW": [HUB, NORTH, (*NORTH[:2], math.pi / 2), (0., RAW_DOCK_Y_M, math.pi / 2)],
}


def angle_delta(to, from_):
    return (to - from_ + math.pi) % math.tau - math.pi


@dataclass(frozen=True)
class BodyPose:
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class Twist:
    vx_mps: float
    vy_mps: float
    yaw_rate_rad_s: float


def integrate(state, twist, delta_t):
    c, s = math.cos(state.yaw_rad), math.sin(state.yaw_rad)
    return BodyPose(
        state.x_m + delta_t * (c * twist.vx_mps - s * twist.vy_mps),
        state.y_m + delta_t * (s * twist.vx_mps + c * twist.vy_mps),
        angle_delta(state.yaw_rad + delta_t * twist.yaw_rate_rad_s, 0.),
    )


def workcell_dock(station, slot=None):
    if station == "RAW":
        return 0., RAW_DOCK_Y_M, math.pi / 2
    if station == "PROCESS":
        return (2 - slot) * .15, -1.125 + WORKCELL_X_M, -math.pi / 2
    if station == "BUFFER":
        return -1.125 + WORKCELL_X_M, (slot - 2) * .15, math.pi
    return SITE_PATHS[station][-1]


def route_leg(source, target, actual, dock):
    source_site, source_slot = source
    target_site, target_slot = target
    if source_site == target_site:
        return [actual, dock]
    def approach(site, slot):
        return CONTINUOUS_APPROACH.get(site) or _site_path(site, slot)

    departing = approach(source_site, source_slot)
    arriving = approach(target_site, target_slot)
    shared = 1
    while shared < min(len(departing), len(arriving)) and departing[shared] == arriving[shared]:
        shared += 1
    return [actual, *reversed(departing[shared - 1:-1]), *arriving[shared:-1], dock]


class WaypointFollower:
    def __init__(self, path, *, position_tol_m=.002, yaw_tol_rad=math.radians(.8)):
        cleaned = [BodyPose(*path[0])]
        for raw in path[1:]:
            pose = BodyPose(*raw)
            if pose != cleaned[-1]:
                cleaned.append(pose)
        self.path = tuple(cleaned)
        self.index = 1
        self.position_tol_m = position_tol_m
        self.yaw_tol_rad = yaw_tol_rad
        self.within = 0

    @property
    def done(self):
        return self.index >= len(self.path)

    def update(self, odometry, dt):
        if self.done:
            return Twist(0., 0., 0.)
        start, goal = self.path[self.index - 1], self.path[self.index]
        dx, dy = goal.x_m - odometry.x_m, goal.y_m - odometry.y_m
        remaining = math.hypot(dx, dy)
        final_yaw_error = angle_delta(goal.yaw_rad, odometry.yaw_rad)
        if remaining <= self.position_tol_m and abs(final_yaw_error) <= self.yaw_tol_rad:
            self.within += 1
            if self.within >= 2:
                self.index += 1
                self.within = 0
            return Twist(0., 0., 0.)
        self.within = 0
        segment_dx, segment_dy = goal.x_m - start.x_m, goal.y_m - start.y_m
        length = math.hypot(segment_dx, segment_dy)
        forward_step = min(.28, remaining / dt, 5.0 * remaining)
        fraction = 1.
        if length >= .001 and remaining > self.position_tol_m:
            # Target the yaw at the next predicted position, computed solely
            # from the declared segment and the measured current pose.
            along = ((odometry.x_m - start.x_m) * segment_dx +
                     (odometry.y_m - start.y_m) * segment_dy) / length
            fraction = max(0., min(1., (along + forward_step * dt) / length))
        yaw_target = start.yaw_rad + angle_delta(goal.yaw_rad, start.yaw_rad) * fraction
        yaw_error = angle_delta(yaw_target, odometry.yaw_rad)
        rate = max(-1.2, min(1.2, yaw_error / dt))
        if remaining <= self.position_tol_m:
            return Twist(0., 0., rate)
        c, s = math.cos(odometry.yaw_rad), math.sin(odometry.yaw_rad)
        velocity = forward_step / remaining
        return Twist((c * dx + s * dy) * velocity, (-s * dx + c * dy) * velocity, rate)
