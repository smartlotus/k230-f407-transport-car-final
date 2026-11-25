"""Python reference for firmware/core/nav/site.c (M3-2).

Site_FitCircleCenter: known-radius circle fit by Gauss-Newton, double
precision. Same algorithm and rejection rules as the C code; the firmware
tests run randomized differentials between the two.
"""
import math

_SPREAD_MIN = math.radians(20.0)
_RMS_MAX = 15.0
_ITERS = 8
_TAU = 2.0 * math.pi


def _spread_ok(pts, cx, cy):
    """Angular coverage around the fitted centre (centroid bearings would
    fake coverage on shallow arcs)."""
    n = len(pts)
    ang = sorted(math.atan2(p[1] - cy, p[0] - cx) for p in pts)
    gap = -1.0
    for i in range(n):
        a = ang[i]
        b = ang[(i + 1) % n] + (_TAU if i + 1 == n else 0.0)
        if b - a > gap:
            gap = b - a
    return _TAU - gap >= _SPREAD_MIN


def fit_circle_center(pts, radius_mm, guess):
    """-> (ok, center_xy, rms_mm); mirrors Site_FitCircleCenter."""
    n = len(pts)
    if n < 3 or n > 64 or not (radius_mm > 0.0) or not math.isfinite(radius_mm):
        return False, None, None
    if not all(math.isfinite(v) for p in pts for v in p):
        return False, None, None
    if not all(math.isfinite(v) for v in guess):
        return False, None, None

    cx, cy = float(guess[0]), float(guess[1])
    cost0 = None
    cost = 0.0
    for _ in range(_ITERS):
        h00 = h01 = h11 = g0 = g1 = 0.0
        cost = 0.0
        for px, py in pts:
            dx, dy = px - cx, py - cy
            dist = math.hypot(dx, dy)
            if not (dist > 0.0) or not math.isfinite(dist):
                return False, None, None
            ux, uy = dx / dist, dy / dist
            r = dist - radius_mm
            cost += r * r
            h00 += ux * ux
            h01 += ux * uy
            h11 += uy * uy
            g0 += ux * r
            g1 += uy * r
        if not math.isfinite(cost):
            return False, None, None
        if cost0 is None:
            cost0 = cost
        det = h00 * h11 - h01 * h01
        if not math.isfinite(det) or abs(det) < 1e-12:
            return False, None, None
        sx = (h11 * g0 - h01 * g1) / det
        sy = (h00 * g1 - h01 * g0) / det
        if not (math.isfinite(sx) and math.isfinite(sy)) or \
                abs(sx) > 100000.0 or abs(sy) > 100000.0:
            return False, None, None
        cx += sx
        cy += sy
    if not (math.isfinite(cx) and math.isfinite(cy)) or cost > cost0:
        return False, None, None
    if not _spread_ok(pts, cx, cy):
        return False, None, None

    ss = 0.0
    for px, py in pts:
        r = math.hypot(px - cx, py - cy) - radius_mm
        ss += r * r
    rms = math.sqrt(ss / n)
    if not math.isfinite(rms) or rms > _RMS_MAX:
        return False, None, None
    return True, (cx, cy), rms
