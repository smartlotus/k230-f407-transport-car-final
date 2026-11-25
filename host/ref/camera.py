"""Python reference for the camera model contract (docs/contracts/camera-model.md).

Double precision, standard library only. Function-for-function counterpart of
firmware/core/geom/camera.c: valid, undistort, distort, lens_body,
pixel_to_body, pixel_to_body_jac, body_to_pixel. Failure returns None (the C
side returns false); body_to_pixel returns (u, v, inside).
"""
import math

ROT_TOL = 1e-3
MIN_DOWN = 0.2          # d_A.z must be < -0.2: the ray points down
MIN_HEIGHT = 20.0       # h - z_p >= 20 mm
UNDISTORT_ITERS = 8
UNDISTORT_RESID = 1e-4


def _finite(*values):
    return all(math.isfinite(v) for v in values)


def _distort_scale(model, xn, yn):
    r2 = xn * xn + yn * yn
    return 1.0 + model["k1"] * r2 + model["k2"] * r2 * r2


def _det3(m):
    return (m[0] * (m[4] * m[8] - m[5] * m[7])
            - m[1] * (m[3] * m[8] - m[5] * m[6])
            + m[2] * (m[3] * m[7] - m[4] * m[6]))


def mount_is_rotation(mount):
    """Rows pairwise orthogonal, unit length, determinant +1 within ROT_TOL."""
    if len(mount) != 9 or not _finite(*mount):
        return False
    for i in range(3):
        ri = mount[3 * i:3 * i + 3]
        if abs(math.sqrt(sum(c * c for c in ri)) - 1.0) > ROT_TOL:
            return False
        for j in range(i + 1, 3):
            rj = mount[3 * j:3 * j + 3]
            if abs(sum(a * b for a, b in zip(ri, rj))) > ROT_TOL:
                return False
    return abs(_det3(mount) - 1.0) <= ROT_TOL


def valid(model):
    """Contract section 5: fx, fy > 0; every parameter finite; mount a rotation."""
    if not (_finite(model["fx"], model["fy"], model["cx"], model["cy"],
                    model["k1"], model["k2"])):
        return False
    if model["fx"] <= 0.0 or model["fy"] <= 0.0:
        return False
    return mount_is_rotation(model["mount"])


def _undistort_iter(model, u, v):
    """Fixed-point undistortion; returns (xn, yn, residual) or None when an
    iterate hits s <= MIN_DOWN. residual is max(|xn*s-xd|, |yn*s-yd|)."""
    xd = (u - model["cx"]) / model["fx"]
    yd = (v - model["cy"]) / model["fy"]
    x, y = xd, yd
    for _ in range(UNDISTORT_ITERS):
        s = _distort_scale(model, x, y)
        if s <= MIN_DOWN:
            return None
        x, y = xd / s, yd / s
    s = _distort_scale(model, x, y)
    resid = max(abs(x * s - xd), abs(y * s - yd))
    return x, y, resid


def undistort(model, u, v):
    """Pixel -> normalized undistorted coords, or None on failure."""
    it = _undistort_iter(model, u, v)
    if it is None or it[2] > UNDISTORT_RESID:
        return None
    return it[0], it[1]


def distort(model, xn, yn):
    """Normalized coords -> pixel (section 2 forward model)."""
    s = _distort_scale(model, xn, yn)
    return model["fx"] * (xn * s) + model["cx"], model["fy"] * (yn * s) + model["cy"]


def lens_body(arm, view):
    """Optical centre in body frame: pivot + r_cam*u(theta) + e_lat*(cos,sin)."""
    ct, st = math.cos(view["theta_rad"]), math.sin(view["theta_rad"])
    return (arm["pivot_x_mm"] - arm["radius_mm"] * st + arm["lateral_mm"] * ct,
            arm["pivot_y_mm"] + arm["radius_mm"] * ct + arm["lateral_mm"] * st)


def _ray_to_plane(model, arm, view, u, v, plane_z):
    und = undistort(model, u, v)
    if und is None:
        return None
    xn, yn = und
    r = model["mount"]
    dax = r[0] * xn + r[1] * yn + r[2]
    day = r[3] * xn + r[4] * yn + r[5]
    daz = r[6] * xn + r[7] * yn + r[8]
    if daz >= -MIN_DOWN:
        return None
    clearance = view["height_mm"] - plane_z
    if clearance < MIN_HEIGHT:
        return None
    t = clearance / (-daz)
    cx, cy = lens_body(arm, view)
    ct, st = math.cos(view["theta_rad"]), math.sin(view["theta_rad"])
    ax, ay = t * dax, t * day
    return cx + ct * ax - st * ay, cy + st * ax + ct * ay


def pixel_to_body(model, arm, view, u, v, plane_z):
    """Pixel -> point on the plane z=plane_z in body frame, or None."""
    return _ray_to_plane(model, arm, view, u, v, plane_z)


def pixel_to_body_jac(model, arm, view, u, v, plane_z):
    """(x, y, jac) with jac = (dx/du, dx/dv, dy/du, dy/dv) mm/px, or None."""
    x0 = _ray_to_plane(model, arm, view, u, v, plane_z)
    if x0 is None:
        return None
    xp = _ray_to_plane(model, arm, view, u + 0.5, v, plane_z)
    xm = _ray_to_plane(model, arm, view, u - 0.5, v, plane_z)
    if xp is None or xm is None:
        return None
    jac_u = (xp[0] - xm[0], xp[1] - xm[1])
    xp = _ray_to_plane(model, arm, view, u, v + 0.5, plane_z)
    xm = _ray_to_plane(model, arm, view, u, v - 0.5, plane_z)
    if xp is None or xm is None:
        return None
    jac_v = (xp[0] - xm[0], xp[1] - xm[1])
    return x0[0], x0[1], jac_u[0], jac_v[0], jac_u[1], jac_v[1]


def body_to_pixel(model, arm, view, x_mm, y_mm, plane_z):
    """Plane point -> (u, v, inside) in body frame, or None on failure."""
    cx, cy = lens_body(arm, view)
    dx, dy = x_mm - cx, y_mm - cy
    ct, st = math.cos(view["theta_rad"]), math.sin(view["theta_rad"])
    ax = ct * dx + st * dy          # a = R(theta)^T * (p_B - c_B)
    ay = -st * dx + ct * dy
    wz = -(view["height_mm"] - plane_z)
    r = model["mount"]
    dcx = r[0] * ax + r[3] * ay + r[6] * wz   # d_C = R_AC^T * w
    dcy = r[1] * ax + r[4] * ay + r[7] * wz
    dcz = r[2] * ax + r[5] * ay + r[8] * wz
    if dcz <= 0.0:
        return None
    xn, yn = dcx / dcz, dcy / dcz
    u, v = distort(model, xn, yn)
    inside = 0.0 <= u <= 639.0 and 0.0 <= v <= 359.0
    return u, v, inside
