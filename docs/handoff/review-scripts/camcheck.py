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
m = dict(fx=328, fy=328, cx=319.5, cy=179.5, k1=0, k2=0, mount=[1, 0, 0, 0, -1, 0, 0, 0, -1])
arm = dict(px=79.05, py=33, r=180, e=0); th = math.radians(-90)
print('lens', lens(arm, th))
for uv in ((319.5, 179.5), (639.5, 179.5), (319.5, -0.5)):
    for zp in (0, 70):
        p = p2b(m, arm, th, 400, uv[0], uv[1], zp)
        q = b2p(m, arm, th, 400, p[0], p[1], zp)
        print(uv, 'zp', zp, '->', tuple(round(x, 3) for x in p), 'back', tuple(round(x, 4) for x in q))
print('expected zp=70 offsets: 390.244*330/400 =', round(390.244 * 330 / 400, 3), ' 219.512*330/400 =', round(219.512 * 330 / 400, 3))
# footprint corners on the floor at drive view, body frame
for uv in ((0, 0), (639, 0), (639, 359), (0, 359)):
    print('corner', uv, tuple(round(x, 1) for x in p2b(m, arm, th, 400, uv[0], uv[1], 0)))
# success rate of the undistort iteration over the brief's ranges
rng = random.Random(1); ok = n = 0; near = 0
for _ in range(20000):
    mm = dict(fx=rng.uniform(250, 700), fy=rng.uniform(250, 700), cx=319.5 + rng.uniform(-30, 30), cy=179.5 + rng.uniform(-20, 20),
              k1=rng.uniform(-0.35, 0.10), k2=rng.uniform(-0.05, 0.15))
    u, v = rng.uniform(0, 639), rng.uniform(0, 359)
    n += 1; r = undistort(mm, u, v)
    ok += r is not None
print('undistort success fraction over brief ranges: %.3f' % (ok / n))
for iters in (8, 12, 20):
    ok = 0
    rng = random.Random(1)
    for _ in range(20000):
        mm = dict(fx=rng.uniform(250, 700), fy=rng.uniform(250, 700), cx=319.5 + rng.uniform(-30, 30), cy=179.5 + rng.uniform(-20, 20),
                  k1=rng.uniform(-0.35, 0.10), k2=rng.uniform(-0.05, 0.15))
        u, v = rng.uniform(0, 639), rng.uniform(0, 359)
        ok += undistort(mm, u, v, iters) is not None
    print('iters', iters, 'success %.3f' % (ok / 20000))
# realistic wide lens: fx=328, k1=-0.30, k2=0.09 at corners
mm = dict(fx=328, fy=328, cx=319.5, cy=179.5, k1=-0.30, k2=0.09)
for uv in ((0, 0), (639, 359), (320, 0), (0, 180)):
    print('wide lens', uv, undistort(mm, *uv), undistort(mm, uv[0], uv[1], 20))
