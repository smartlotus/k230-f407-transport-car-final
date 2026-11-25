"""Throwaway design measurement: nominal mission truth footprint vs field_mask.png."""
import sys, zlib, struct, math, time, json
ROOT = '.'
sys.path[:0] = [ROOT, ROOT + '/k230']
from host.sim.kin.rig import Rig

def decode(path):
    d = open(path, 'rb').read(); pos = 8; idat = b''
    while pos < len(d):
        n, t = struct.unpack('>I4s', d[pos:pos+8]); body = d[pos+8:pos+8+n]; pos += 12+n
        if t == b'IHDR': w, h = struct.unpack('>II', body[:8])
        elif t == b'IDAT': idat += body
    raw = zlib.decompress(idat); rows = []; prev = bytearray(w); i = 0
    for y in range(h):
        f = raw[i]; line = bytearray(raw[i+1:i+1+w]); i += 1+w
        for x in range(w):
            a = line[x-1] if x else 0; b = prev[x]; c = prev[x-1] if x else 0
            if f == 1: line[x] = (line[x]+a) & 255
            elif f == 2: line[x] = (line[x]+b) & 255
            elif f == 3: line[x] = (line[x]+((a+b)>>1)) & 255
            elif f == 4:
                p = a+b-c; pa, pb, pc = abs(p-a), abs(p-b), abs(p-c)
                line[x] = (line[x] + (a if pa<=pb and pa<=pc else b if pb<=pc else c)) & 255
        rows.append(bytes(line)); prev = line
    return rows
MASK = decode(ROOT + '/assets/field/field_mask.png')
PX = 3.75
def cls(xn, yn):
    """class at N-frame mm point."""
    px = int(math.floor((2400.0 - xn) / PX)) + 80
    py = int(math.floor(yn / PX)) + 80
    if px < 0 or py < 0 or px >= 800 or py >= 800: return 255
    return MASK[py][px]
# forbidden rects in N mm (x0,y0,x1,y1,name)
Y = [(551.25, 1001.25), (1398.75, 1848.75)]
RECTS = [(a[0], b[0], a[1], b[1], 'yellow') for a in Y for b in Y]
RECTS += [(2250, 911.25, 2400, 1488.75, 'stripL'), (911.25, 2250, 1488.75, 2400, 'stripB')]
RECTS += [(-1e4, -1e4, 0, 1e4, 'out_x0'), (2400, -1e4, 1e4, 1e4, 'out_x2400'),
          (-1e4, -1e4, 1e4, 0, 'out_y0'), (-1e4, 2400, 1e4, 1e4, 'out_y2400')]
ZONES = [(0, 0, 300, 300, 'zone1'), (0, 2100, 300, 2400, 'zone2')]
HW, HL = 140.0, 147.5
def corners(x, y, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [(x + c*bx - s*by, y + s*bx + c*by) for bx, by in ((-HW,-HL),(HW,-HL),(HW,HL),(-HW,HL))]
def seg_pt(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx-ax, by-ay; L = dx*dx+dy*dy
    t = 0 if L == 0 else max(0, min(1, ((px-ax)*dx+(py-ay)*dy)/L))
    return math.hypot(px-ax-t*dx, py-ay-t*dy)
def inside_poly(p, poly):
    sgn = 0
    for i in range(4):
        a, b = poly[i], poly[(i+1) % 4]
        cr = (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])
        if cr != 0:
            if sgn == 0: sgn = 1 if cr > 0 else -1
            elif (cr > 0) != (sgn > 0): return False
    return True
def sat_overlap(A, B):
    """min overlap along SAT axes (>0 means intersecting, value = penetration)."""
    best = 1e9
    for poly in (A, B):
        for i in range(4):
            a, b = poly[i], poly[(i+1) % 4]
            nx, ny = b[1]-a[1], a[0]-b[0]; L = math.hypot(nx, ny); nx /= L; ny /= L
            pa = [nx*p[0]+ny*p[1] for p in A]; pb = [nx*p[0]+ny*p[1] for p in B]
            o = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if o <= 0: return o
            best = min(best, o)
    return best
def clearance(body, r):
    R = [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]
    o = sat_overlap(body, R)
    if o > 0: return -o
    d = 1e9
    for i in range(4):
        for j in range(4):
            d = min(d, seg_pt(body[i], R[j], R[(j+1) % 4]), seg_pt(R[i], body[j], body[(j+1) % 4]))
    return d
def perimeter_bad(body):
    bad = 0
    for i in range(4):
        a, b = body[i], body[(i+1) % 4]; n = int(math.hypot(b[0]-a[0], b[1]-a[1]) / 2.0) + 1
        for k in range(n):
            t = k / n; c = cls(a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
            if c not in (0, 3): bad += 1
    return bad

def run(zone, grids):
    rig = Rig(zone=zone, grids=grids)
    rec = []
    def tick(r, st):
        if st["state"] == "READY": r.buttons["start"] = 1
        x, y, yaw = r.truth()
        rec.append((r.clock[0], st["stage"], st["waypoint"], st.get("follow_state"), x, y, yaw, st["state"]))
    rig.on_tick = tick
    t0 = time.time(); st = rig.run(); wall = time.time() - t0
    routes = rig.car.route_dump()
    return rig, st, rec, routes, wall

if __name__ == '__main__':
    zone = int(sys.argv[1]); grids = [int(g) for g in sys.argv[2].split(',') if g] if len(sys.argv) > 2 else None
    rig, st, rec, routes, wall = run(zone, grids)
    print('zone', zone, 'grids', grids, 'state', st['state'], 'elapsed', st['elapsed_ms'], 'wall %.1fs' % wall, 'ticks', len(rec))
    print('routes', routes)
    # judge
    t0 = time.time(); last = None; worst = {}; viol = {}; zone_other = 0
    per_stage = {}
    for (ms, stage, wp, fs, x, y, yaw, state) in rec:
        if last and abs(x-last[0]) < 1.0 and abs(y-last[1]) < 1.0 and abs(yaw-last[2]) < 0.2: continue
        last = (x, y, yaw); body = corners(x, y, yaw)
        for r in RECTS:
            if abs(x - min(max(x, r[0]), r[2])) > 420 or abs(y - min(max(y, r[1]), r[3])) > 420: continue
            c = clearance(body, r)
            key = (stage, r[4])
            if key not in worst or c < worst[key][0]: worst[key] = (c, ms, round(x, 1), round(y, 1), round(yaw, 1), wp)
        pb = perimeter_bad(body)
        if pb: viol.setdefault(stage, [0, ms, ms]); viol[stage][0] += 1; viol[stage][2] = ms
        for z in ZONES:
            c = clearance(body, z)
            k = (stage, z[4])
            if c < 0 and (k not in per_stage or c < per_stage[k][0]): per_stage[k] = (c, ms, round(x, 1), round(y, 1), round(yaw, 1))
    print('judge wall %.1fs' % (time.time() - t0))
    for stage in range(8):
        rows = sorted((v[0], k[1], v[1:]) for k, v in worst.items() if k[0] == stage)[:3]
        print('stage', stage, ' | '.join('%s %.1fmm @%s' % (n, c, d) for c, n, d in rows), ' perim-viol-ticks', viol.get(stage))
    print('zone overlaps', per_stage)
