"""Reach and placement checks for the proposed three-bin PC fixture."""

import math

from gripper_rig import JointPose
from workcell.geometry import Calibration


R2_CARRIER_MM = ((-68., -53., 81.), (0., -53., 81.), (68., -53., 81.))
LEFT_DECK_CARRIER_MM = ((-100., 65., 81.), (-100., -10., 81.), (-100., -85., 81.))


def inverse_planar(point_xy_mm, calibration, dimensions, theta_min_deg, theta_max_deg):
    x, y = point_xy_mm
    dx, dy = x - calibration.turret_x_mm, y - calibration.turret_y_mm
    side = calibration.camera_local_x_mm
    radius_squared = dx * dx + dy * dy
    if radius_squared < side ** 2:
        return None
    along = math.sqrt(radius_squared - side ** 2)
    slide = along - calibration.camera_local_y_mm - dimensions.tcp_outward_mm
    if not dimensions.slide_min_mm <= slide <= dimensions.slide_max_mm:
        return None
    first = math.degrees(math.atan2(dy, dx) - math.atan2(along, side))
    valid = [first + turns * 360 for turns in (-1, 0, 1)
             if theta_min_deg <= first + turns * 360 <= theta_max_deg]
    return None if not valid else (min(valid, key=abs), slide)


def tool_target(point_xy_mm, calibration, dimensions, theta_min_deg, theta_max_deg, tolerance_mm=2.):
    """Accept a near-limit pose only if its modeled tool error fits the bound."""
    exact = inverse_planar(point_xy_mm, calibration, dimensions, theta_min_deg, theta_max_deg)
    if exact:
        return exact
    candidates = []
    dx = point_xy_mm[0] - calibration.turret_x_mm
    dy = point_xy_mm[1] - calibration.turret_y_mm
    for angle in (theta_min_deg, theta_max_deg):
        yaw = math.radians(angle)
        distance_along = -dx * math.sin(yaw) + dy * math.cos(yaw)
        slide = distance_along - calibration.camera_local_y_mm - dimensions.tcp_outward_mm
        slide = min(dimensions.slide_max_mm, max(dimensions.slide_min_mm, slide))
        pose = JointPose(angle, 300., slide, dimensions.open_gap_mm)
        error = math.dist(point_xy_mm, calibration.tcp_xy(pose, dimensions))
        candidates.append((error, angle, slide))
    error, angle, slide = min(candidates)
    return (angle, slide) if error <= tolerance_mm else None


def carrier_pose(slot, material_grip_height_mm, dimensions, *, centers=LEFT_DECK_CARRIER_MM,
                 yaw_range=(-90., 145.)):
    if type(slot) is not int or not 1 <= slot <= len(centers):
        raise ValueError("Carrier slot outside inventory")
    x, y, z = centers[slot - 1]
    angles = inverse_planar((x, y), Calibration.from_vehicle(), dimensions, *yaw_range)
    if angles is None:
        return None
    angle, slide = angles
    return JointPose(angle, z + material_grip_height_mm + dimensions.tcp_below_lens_mm,
                     slide, dimensions.open_gap_mm)
