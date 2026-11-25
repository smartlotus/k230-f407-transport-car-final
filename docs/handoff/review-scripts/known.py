import sys, math
sys.argv = ['x']
sys.path.insert(0, '/tmp/k230v2-scratch')
import measure as m
def brute(x, y, yaw):
    body = m.corners(x, y, yaw); cnt = {}
    xs = [p[0] for p in body]; ys = [p[1] for p in body]
    for py in range(800):
        yc = (py - 80 + 0.5) * m.PX
        if yc < min(ys) - 4 or yc > max(ys) + 4: continue
        for px in range(800):
            xc = 2400.0 - (px - 80 + 0.5) * m.PX
            if xc < min(xs) - 4 or xc > max(xs) + 4: continue
            if m.inside_poly((xc, yc), body):
                c = m.MASK[py][px]; cnt[c] = cnt.get(c, 0) + 1
    clr = min((m.clearance(body, r), r[4]) for r in m.RECTS)
    return cnt, clr
for pose in [(150,150,0), (150,2250,0), (2000,700,180), (1840,700,0), (1200,2030,45), (1200,2030,43.5), (2000,1200,45), (1200,1200,45), (275,2060,0), (1200,2250,90), (2300,1200,0), (1200,1200,0), (140,1200,0), (139,1200,0)]:
    cnt, clr = brute(*pose)
    print(pose, dict(sorted(cnt.items())), 'clearance %.3f %s' % clr)
for p in [(150,150),(150,2250),(1200,1200),(776,776),(2395,920),(1200,2395),(-10,1200),(2325,1200),(2399.9,0.1),(0.1,0.1),(551.0,776),(551.5,776),(1848.5,776),(1849.0,776)]:
    print(p, m.cls(*p))
