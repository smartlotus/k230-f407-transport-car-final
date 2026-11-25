# Prototype of the arm kinematics contract: TCP forward, solve, round trip, reach limits.
import math, random
def tcp(c, th, s):
    r = c['r_cam'] + c['tcp_out'] + s
    return (c['px'] - r * math.sin(th) + c['e_t'] * math.cos(th), c['py'] + r * math.cos(th) + c['e_t'] * math.sin(th))
def solve(c, p):
    dx, dy = p[0] - c['px'], p[1] - c['py']; rho2 = dx * dx + dy * dy
    if rho2 <= c['e_t'] ** 2: return None
    r = math.sqrt(rho2 - c['e_t'] ** 2)                  # r_cam + tcp_out + s
    # d = r*u(th) + e_t*n(th), u = (-sin, cos), n = (cos, sin)  ->  rotate d back by th: (e_t, r)
    th = math.atan2(dy, dx) - math.atan2(r, c['e_t'])
    th = math.atan2(math.sin(th), math.cos(th))
    return th, r - c['r_cam'] - c['tcp_out']
c = dict(px=79.05, py=33.0, r_cam=180.0, tcp_out=15.0, e_t=0.0)
print('theta=-90deg s=0 ->', tcp(c, math.radians(-90), 0), ' (expect (274.05, 33))')
print('theta=0 s=10   ->', tcp(c, 0.0, 10), ' (expect (79.05, 238))')
print('solve (274.05,33) ->', [round(x, 6) for x in (math.degrees(solve(c, (274.05, 33))[0]), solve(c, (274.05, 33))[1])])
rng = random.Random(1); worst = 0.0
for _ in range(20000):
    cc = dict(c, e_t=rng.uniform(-8, 8)); th = rng.uniform(-math.pi, math.pi); s = rng.uniform(-25, 35)
    p = tcp(cc, th, s); r = solve(cc, p)
    worst = max(worst, abs(math.atan2(math.sin(r[0] - th), math.cos(r[0] - th))), abs(r[1] - s))
print('round trip worst (rad, mm):', worst)
