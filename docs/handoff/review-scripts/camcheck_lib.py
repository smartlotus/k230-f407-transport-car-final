import math, random
def undistort(m, u, v, iters=8):
    xd = (u - m['cx']) / m['fx']; yd = (v - m['cy']) / m['fy']
    xn, yn = xd, yd
    for _ in range(iters):
        r2 = xn * xn + yn * yn; s = 1 + m['k1'] * r2 + m['k2'] * r2 * r2
        if s <= 0.2: return None
        xn, yn = xd / s, yd / s
    r2 = xn * xn + yn * yn; s = 1 + m['k1'] * r2 + m['k2'] * r2 * r2
    if abs(xn * s - xd) > 1e-4 or abs(yn * s - yd) > 1e-4: return None
    return xn, yn
def distort(m, xn, yn):
    r2 = xn * xn + yn * yn; s = 1 + m['k1'] * r2 + m['k2'] * r2 * r2
    return m['fx'] * xn * s + m['cx'], m['fy'] * yn * s + m['cy']
def matvec(R, d): return tuple(sum(R[3 * i + j] * d[j] for j in range(3)) for i in range(3))
def matTvec(R, d): return tuple(sum(R[3 * j + i] * d[j] for j in range(3)) for i in range(3))
def lens(arm, th): 
    return (arm['px'] - arm['r'] * math.sin(th) + arm['e'] * math.cos(th), arm['py'] + arm['r'] * math.cos(th) + arm['e'] * math.sin(th))
def p2b(m, arm, th, h, u, v, zp):
    n = undistort(m, u, v)
    if n is None: return None
    d = matvec(m['mount'], (n[0], n[1], 1.0))
    if not d[2] < -0.2 or h - zp < 20: return None
    t = (h - zp) / (-d[2]); ax, ay = t * d[0], t * d[1]
    c = lens(arm, th); co, si = math.cos(th), math.sin(th)
    return c[0] + co * ax - si * ay, c[1] + si * ax + co * ay
def b2p(m, arm, th, h, x, y, zp):
    c = lens(arm, th); co, si = math.cos(th), math.sin(th)
    dx, dy = x - c[0], y - c[1]
    a = (co * dx + si * dy, -si * dx + co * dy)
    d = matTvec(m['mount'], (a[0], a[1], -(h - zp)))
    if d[2] <= 0: return None
    return distort(m, d[0] / d[2], d[1] / d[2])
