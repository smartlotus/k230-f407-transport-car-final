import math, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import camcheck_lib as cc
m = dict(fx=328, fy=328, cx=319.5, cy=179.5, k1=0, k2=0, mount=[1, 0, 0, 0, -1, 0, 0, 0, -1])
arm = dict(px=79.05, py=33, r=180, e=0)
def tcp(th, s, lat=0.0): r = 180 + 15 + s; return (79.05 - r * math.sin(th) + lat * math.cos(th), 33 + r * math.cos(th) + lat * math.sin(th))
for h, zp in ((400, 0), (250, 70)):
    px = []
    for th_deg in (-90, -30, 0, 45, 120):
        th = math.radians(th_deg); px.append(cc.b2p(m, arm, th, h, *tcp(th, 10), zp))
    print('h', h, 'zp', zp, 'pixel at s=10 for five thetas:', [(round(u, 3), round(v, 3)) for u, v in px])
    a = cc.b2p(m, arm, 0.3, h, *tcp(0.3, 0), zp); b = cc.b2p(m, arm, 0.3, h, *tcp(0.3, 20), zp)
    print('   s 0 -> 20: dv = %.4f, expected -20*fy/(h-zp) = %.4f; v at s=0 = %.3f, expected cy - 15*fy/(h-zp) = %.3f' % (b[1] - a[1], -20 * 328 / (h - zp), a[1], 179.5 - 15 * 328 / (h - zp)))
