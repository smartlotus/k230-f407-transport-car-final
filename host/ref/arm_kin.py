"""Python reference for the arm kinematics contract (docs/contracts/arm-kinematics.md).

Double precision, standard library only. Function-for-function counterpart of
firmware/core/manip/arm_kin.c: tcp, solve, tcp_pixel. Failure returns None (the
C side returns false); tcp_pixel returns (u, v, inside).
"""
import math

from . import camera as _camera

STATUS = ("OK", "TOO_CLOSE", "YAW_LIMIT", "SLIDE_SHORT", "SLIDE_LONG")


def _wrap(angle):
    return math.remainder(angle, 2.0 * math.pi)


def tcp(geom, theta_rad, slide_mm):
    """TCP landing point in the body frame: (x_mm, y_mm)."""
    r = geom["r_cam_mm"] + geom["tcp_out_mm"] + slide_mm
    s, c = math.sin(theta_rad), math.cos(theta_rad)
    return (geom["pivot_x_mm"] - r * s + geom["tcp_lat_mm"] * c,
            geom["pivot_y_mm"] + r * c + geom["tcp_lat_mm"] * s)


def solve(geom, reach, target_xy):
    """Inverse kinematics for a body-frame target.

    Returns (status, theta_rad, slide_mm, base_move_xy). theta/slide are always
    produced (r clamped at 0 for TOO_CLOSE); base_move is the chassis translation
    that lands the target mid-travel, (0, 0) when status is OK."""
    dx = target_xy[0] - geom["pivot_x_mm"]
    dy = target_xy[1] - geom["pivot_y_mm"]
    rho2 = dx * dx + dy * dy
    lat2 = geom["tcp_lat_mm"] ** 2
    r = math.sqrt(max(0.0, rho2 - lat2))
    theta = _wrap(math.atan2(dy, dx) - math.atan2(r, geom["tcp_lat_mm"]))
    slide = r - geom["r_cam_mm"] - geom["tcp_out_mm"]
    if rho2 <= lat2:
        status = "TOO_CLOSE"
    elif theta < reach["yaw_min_rad"] or theta > reach["yaw_max_rad"]:
        status = "YAW_LIMIT"
    elif slide < reach["slide_min_mm"]:
        status = "SLIDE_SHORT"
    elif slide > reach["slide_max_mm"]:
        status = "SLIDE_LONG"
    else:
        return "OK", theta, slide, (0.0, 0.0)
    tc = min(reach["yaw_max_rad"], max(reach["yaw_min_rad"], theta))
    sm = 0.5 * (reach["slide_min_mm"] + reach["slide_max_mm"])
    q = tcp(geom, tc, sm)
    return status, theta, slide, (target_xy[0] - q[0], target_xy[1] - q[1])


def tcp_pixel(geom, model, arm, theta_rad, height_mm, slide_mm, plane_z_mm):
    """Pixel of the TCP's vertical projection onto plane z = plane_z_mm.

    Returns (u, v, inside) or None on projection failure."""
    tx, ty = tcp(geom, theta_rad, slide_mm)
    view = {"theta_rad": theta_rad, "height_mm": height_mm}
    return _camera.body_to_pixel(model, arm, view, tx, ty, plane_z_mm)
