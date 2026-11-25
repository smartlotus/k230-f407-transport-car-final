# Third-party check of M4-2: the repo's Python reference vs my own implementation of the contract.
import math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import camcheck_lib as cc
from host.ref import arm_kin as ref
import inspect
print(inspect.getsource(ref.solve)[:1500])
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
def my_tcp(g, th, s):
    r = g['r_cam'] + g['tcp_out'] + s
    return (g['px'] - r * math.sin(th) + g['lat'] * math.cos(th), g['py'] + r * math.cos(th) + g['lat'] * math.sin(th))
def my_solve(g, reach, p):
    dx, dy = p[0] - g['px'], p[1] - g['py']; rho2 = dx * dx + dy * dy
    if rho2 <= g['lat'] ** 2: return 'TOO_CLOSE', None, None, None
    r = math.sqrt(rho2 - g['lat'] ** 2); th = wrap(math.atan2(dy, dx) - math.atan2(r, g['lat'])); s = r - g['r_cam'] - g['tcp_out']
    st = 'OK'
    if not (reach['ymin'] <= th <= reach['ymax']): st = 'YAW_LIMIT'
    elif s < reach['smin']: st = 'SLIDE_SHORT'
    elif s > reach['smax']: st = 'SLIDE_LONG'
    move = (0.0, 0.0)
    if st != 'OK':
        thc = min(reach['ymax'], max(reach['ymin'], th)); q = my_tcp(g, thc, 0.5 * (reach['smin'] + reach['smax'])); move = (p[0] - q[0], p[1] - q[1])
    return st, th, s, move

rng = random.Random(8); n = mism = 0; md = ms = mm_ = mp = 0.0; dist = {}
for _ in range(20000):
    g = dict(px=79.05 + rng.uniform(-3, 3), py=33 + rng.uniform(-3, 3), r_cam=180 + rng.uniform(-5, 5), tcp_out=15 + rng.uniform(-3, 3), lat=rng.uniform(-8, 8))
    gr = dict(pivot_x_mm=g['px'], pivot_y_mm=g['py'], r_cam_mm=g['r_cam'], tcp_out_mm=g['tcp_out'], tcp_lat_mm=g['lat'], tcp_below_mm=80.0)
    reach = dict(ymin=math.radians(-90), ymax=math.radians(145), smin=-25.0, smax=35.0)
    rr = dict(yaw_min_rad=reach['ymin'], yaw_max_rad=reach['ymax'], slide_min_mm=reach['smin'], slide_max_mm=reach['smax'])
    p = (g['px'] + rng.uniform(-400, 400), g['py'] + rng.uniform(-400, 400)) if rng.random() < 0.95 else (g['px'] + rng.uniform(-6, 6), g['py'] + rng.uniform(-6, 6))
    a = my_solve(g, reach, p); b = ref.solve(gr, rr, p)
    n += 1; dist[b[0]] = dist.get(b[0], 0) + 1
    if a[0] != b[0]: mism += 1; continue
    if a[0] == 'TOO_CLOSE': continue
    md = max(md, abs(wrap(a[1] - b[1]))); ms = max(ms, abs(a[2] - b[2])); mm_ = max(mm_, math.hypot(a[3][0] - b[3][0], a[3][1] - b[3][1]))
    th = rng.uniform(-math.pi, math.pi); s = rng.uniform(-25, 35)
    ta, tb = my_tcp(g, th, s), ref.tcp(gr, th, s); mp = max(mp, math.hypot(ta[0] - tb[0], ta[1] - tb[1]))
print('cases', n, 'status mismatches', mism, dist)
print('max diff: theta %.2e rad, slide %.2e mm, base move %.2e mm, tcp %.2e mm' % (md, ms, mm_, mp))
# tcp pixel vs my camera prototype
m = dict(fx=328, fy=328, cx=319.5, cy=179.5, k1=0, k2=0, mount=[1, 0, 0, 0, -1, 0, 0, 0, -1])
gr = dict(pivot_x_mm=79.05, pivot_y_mm=33, r_cam_mm=180, tcp_out_mm=15, tcp_lat_mm=4.0, tcp_below_mm=80)
armr = dict(pivot_x_mm=79.05, pivot_y_mm=33, radius_mm=180, lateral_mm=0); armc = dict(px=79.05, py=33, r=180, e=0)
worst = 0.0
for _ in range(2000):
    th = rng.uniform(-math.pi, math.pi); h = rng.uniform(120, 400); s = rng.uniform(-25, 35); zp = rng.choice((0.0, 70.0))
    out = ref.tcp_pixel(gr, m, armr, th, h, s, zp)
    t = my_tcp(dict(px=79.05, py=33, r_cam=180, tcp_out=15, lat=4.0), th, s); mine = cc.b2p(m, armc, th, h, t[0], t[1], zp)
    worst = max(worst, abs(out[0] - mine[0]), abs(out[1] - mine[1]))
print('tcp_pixel max diff vs my projection: %.2e px' % worst, '| example', ref.tcp_pixel(dict(gr, tcp_lat_mm=0.0), m, armr, 0.7, 400, 10, 0))
