"""Standalone geometry check for route v2 (no repo imports)."""
import math
Y = [(551.25, 1001.25), (1398.75, 1848.75)]
RECTS = [(a[0], b[0], a[1], b[1], 'yellow') for a in Y for b in Y]
RECTS += [(2250, 911.25, 2400, 1488.75, 'stripL'), (911.25, 2250, 1488.75, 2400, 'stripB')]
RECTS += [(-1e4, -1e4, 0, 1e4, 'out'), (2400, -1e4, 1e4, 1e4, 'out'), (-1e4, -1e4, 1e4, 0, 'out'), (-1e4, 2400, 1e4, 1e4, 'out')]
HW, HL = 140.0, 147.5
def corners(x, y, yaw):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return [(x + c*bx - s*by, y + s*bx + c*by) for bx, by in ((-HW,-HL),(HW,-HL),(HW,HL),(-HW,HL))]
def seg_pt(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]; L = dx*dx+dy*dy
    t = 0 if L == 0 else max(0, min(1, ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/L))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)
def sat(A, B):
    best = 1e9
    for poly in (A, B):
        for i in range(4):
            a, b = poly[i], poly[(i+1) % 4]; nx, ny = b[1]-a[1], a[0]-b[0]; L = math.hypot(nx, ny); nx /= L; ny /= L
            pa = [nx*p[0]+ny*p[1] for p in A]; pb = [nx*p[0]+ny*p[1] for p in B]
            o = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if o <= 0: return o
            best = min(best, o)
    return best
def clr(x, y, yaw):
    body = corners(x, y, yaw); best = (1e9, None)
    for r in RECTS:
        R = [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]
        o = sat(body, R)
        if o > 0: d = -o
        else:
            d = min(min(seg_pt(body[i], R[j], R[(j+1) % 4]), seg_pt(R[i], body[j], body[(j+1) % 4])) for i in range(4) for j in range(4))
        if d < best[0]: best = (d, r[4])
    return best
N = [(300,340),(300,1200),(300,2050),(1200,2050),(1200,340),(1200,1200),(2050,1200),(2050,340),(2050,2050)]
E = [(0,1),(1,2),(0,4),(1,5),(2,3),(4,5),(5,3),(4,7),(5,6),(3,8),(7,6),(6,8)]
print("edge clearances (worst of yaw 0/90, 1 mm sweep):")
out = []
for a, b in E:
    (ax, ay), (bx, by) = N[a], N[b]; L = math.hypot(bx-ax, by-ay); m = (1e9, None)
    for k in range(int(L)+1):
        t = k / L; x = ax + t*(bx-ax); y = ay + t*(by-ay)
        for yaw in (0, 90):
            c = clr(x, y, yaw)
            if c[0] < m[0]: m = (c[0], c[1], round(x), round(y), yaw)
    out.append(round(m[0], 2)); print((a, b), m)
print(out)
print("turn clearances:")
tc = []
for i, (x, y) in enumerate(N):
    m = min(clr(x, y, yaw) + (yaw,) for yaw in range(0, 180))
    tc.append(round(m[0], 1)); print(i, (x, y), m)
print(tc)
# zone centre and diagonal exit
for (x0, y0, x1, y1) in [(150,150,300,340), (150,2250,300,2050)]:
    L = math.hypot(x1-x0, y1-y0); m = (1e9,)
    for k in range(int(L)+1):
        t = k/L; c = clr(x0+t*(x1-x0), y0+t*(y1-y0), 0)
        if c[0] < m[0]: m = c + (round(x0+t*(x1-x0)), round(y0+t*(y1-y0)))
    print("zone leg", (x0, y0, x1, y1), m)
