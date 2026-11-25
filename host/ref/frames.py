"""Coordinate conventions shared by tools and tests. Authority: docs/plan/02-architecture.md section 3.

N (navigation): origin at the top-right field corner, +X left, +Y down, millimetres.
F (R37 training): origin at the field centre, +x right, +y up, metres.
B (body): origin under the chassis centre, +X right, +Y front.
"""
import math

FIELD_MM = 2400.0


def field_center_to_nav(x_m, y_m):
    return FIELD_MM / 2 - 1000.0 * x_m, FIELD_MM / 2 - 1000.0 * y_m


def body_to_nav(pose, point_b):
    """pose = (x_mm, y_mm, yaw_rad) of the body in N; yaw is counter-clockwise positive."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * point_b[0] - s * point_b[1], y + s * point_b[0] + c * point_b[1]


def arm_direction(theta_rad):
    """Unit vector of the arm in B; theta 0 points to the front, counter-clockwise positive."""
    return -math.sin(theta_rad), math.cos(theta_rad)
