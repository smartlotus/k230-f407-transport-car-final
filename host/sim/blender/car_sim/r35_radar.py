"""Planar radar simulation. Only angles and distances pass to the controller."""

from dataclasses import dataclass
import math


RANGE_M = 1.60
BEAMS = 240
HULL_PROBE_M = .212  # Diagonal radius of the 280脳295 mm chassis + margin.
NORTH_BLOCKER = "R35 crossing obstacle"


@dataclass(frozen=True)
class RadarPacket:
    tick: int
    returns: tuple  # (body angle in radians, range in metres)


def scan(pose, fixtures, tick):
    rays = []
    for index in range(BEAMS):
        body_angle = index * math.tau / BEAMS
        angle = body_angle + pose.yaw_rad
        c, s = math.cos(angle), math.sin(angle)
        nearest = RANGE_M
        for item in fixtures:
            if tick < item.get("active_from_tick", 0):
                continue
            x, y = item["center_m"]
            dx, dy = x - pose.x_m, y - pose.y_m
            along = c * dx + s * dy
            discriminant = item["radius_m"] ** 2 - (dx * s - dy * c) ** 2
            if discriminant < 0. or along < 0.:
                continue
            near = along - math.sqrt(discriminant)
            nearest = min(nearest, max(0., near))
        if nearest < RANGE_M:
            rays.append((body_angle, nearest))
    return RadarPacket(tick, tuple(rays))


def world_points(packet, estimate):
    return tuple((estimate.x_m + distance * math.cos(bearing + estimate.yaw_rad),
                  estimate.y_m + distance * math.sin(bearing + estimate.yaw_rad))
                 for bearing, distance in packet.returns)


def segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    size = dx * dx + dy * dy
    px, py = point[0] - start[0], point[1] - start[1]
    fraction = min(1., max(0., (px * dx + py * dy) / size)) if size else 0.
    return math.hypot(px - fraction * dx, py - fraction * dy)


def blocked(path, points, margin=HULL_PROBE_M):
    return any(segment_distance(point, a, b) <= margin
               for a, b in zip(path, path[1:]) for point in points)


def north_detour(path, points):
    """Replace the blocked north approach with the declared east-sided gray corridor."""
    # The controller knows map waypoints and ray endpoints, never fixture coordinates or IDs.
    west = [(0., 0., 0.), (-.875, 0., 0.), (-.875, .86, 0.), (0., .86, 0.)]
    east = [(0., 0., -math.pi / 2), (0., .054, -math.pi / 2),
            (.95, .054, -math.pi / 2), (.95, .86, -math.pi / 2), (0., .86, 0.)]
    for lane, bypass in (("WEST", west), ("EAST", east)):
        patched = [path[0]]
        changed = False
        for start, end in zip(path, path[1:]):
            crosses_north = (max(abs(start[0]), abs(end[0])) < .060 and
                             min(start[1], end[1]) < .40 and max(start[1], end[1]) > .72)
            if crosses_north and blocked((start, end), points):
                patched.extend(bypass if start[1] < end[1] else reversed(bypass))
                changed = True
            patched.append(end)
        if changed and not blocked(patched, points):
            return lane, patched
    return None
