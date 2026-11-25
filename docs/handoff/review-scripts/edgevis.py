# How often does the arm camera (drive view, R37 sim optics) see a map edge that constrains lateral position?
import json, math, sys
from host.sim.kin import scenario as sc
from host.sim.kin.rig import Rig
f = json.load(open('config/field.json'))
EDGES = f['map_edges_mm']['value']
LM = f['landmarks_mm']['value']; EN = set(f['enabled_landmark_kinds']['value'])
X0, X1, Y0, Y1 = 150.0, 478.0, -357.0, 423.0     # unoccluded footprint in body frame (lens at (259,33), 780x439, chassis half width 140 + 10)

def clip(p, q):
    (x0, y0), (x1, y1) = p, q; dx, dy = x1 - x0, y1 - y0; t0, t1 = 0.0, 1.0
    for pp, qq in ((-dx, x0 - X0), (dx, X1 - x0), (-dy, y0 - Y0), (dy, Y1 - y0)):
        if pp == 0:
            if qq < 0: return 0.0
        else:
            t = qq / pp
            if pp < 0: t0 = max(t0, t)
            else: t1 = min(t1, t)
    return max(0.0, t1 - t0) * math.hypot(dx, dy)

def to_body(x, y, psi, px, py):
    c, s = math.cos(psi), math.sin(psi); dx, dy = px - x, py - y
    return c * dx + s * dy, -s * dx + c * dy

log = []; ref = {}
_init = Rig.__init__
def init(self, *a, **kw): _init(self, *a, **kw); ref['rig'] = self
Rig.__init__ = init
_obs = sc.Judge.observe
def observe(self, now, stage, tx, ty, tyaw):
    st = ref['rig'].car.status(); log.append((now, stage, tx, ty, tyaw, st['mission'], st['round_id']))
    return _obs(self, now, stage, tx, ty, tyaw)
sc.Judge.observe = observe

for name, spec in (('z1-g3', {'zone': 1, 'grids': [3]}), ('z2-g37', {'zone': 2, 'grids': [3, 7]})):
    log.clear(); sc.run_scenario(spec)
    rows = [t for t in log if t[6] and t[5] == 'DRIVE']
    n = len(rows); any_edge = lat_edge = pt = either = 0; px = py = None
    blind = worst = 0.0; worst_at = None; blind_any = worst_any = 0.0
    kinds_seen = {0: 0, 1: 0, 2: 0}
    for now, stage, x, y, yaw, mis, rid in rows:
        psi = math.radians(yaw)
        d = 0.0 if px is None else math.hypot(x - px, y - py)
        tdir = None if px is None or d < 0.05 else math.atan2(y - py, x - px)
        px, py = x, y
        vis = []
        for k, x1, y1, x2, y2 in EDGES:
            L = clip(to_body(x, y, psi, x1, y1), to_body(x, y, psi, x2, y2))
            if L >= 100.0: vis.append((k, math.atan2(y2 - y1, x2 - x1), L))
        has_any = bool(vis)
        has_lat = False
        if tdir is not None:
            for k, ang, L in vis:
                a = abs((ang - tdir + math.pi / 2) % math.pi - math.pi / 2)
                if a < math.radians(30): has_lat = True; kinds_seen[k] += 1; break
        npts = 0
        for k, lx, ly in LM:
            if k not in EN: continue
            bx, by = to_body(x, y, psi, lx, ly)
            if X0 + 5 <= bx <= X1 - 5 and Y0 + 5 <= by <= Y1 - 5: npts += 1
        any_edge += has_any; lat_edge += has_lat; pt += npts > 0; either += (npts > 0 or has_lat)
        if tdir is not None:
            if has_lat or npts > 0: blind = 0.0
            else:
                blind += d
                if blind > worst: worst, worst_at = blind, (stage, round(x), round(y), round(yaw))
    print(name, 'drive ticks', n, '| any edge >=100mm: %.1f%%' % (100 * any_edge / n), '| lane-parallel edge: %.1f%%' % (100 * lat_edge / n),
          '| point landmark: %.1f%%' % (100 * pt / n), '| point or parallel edge: %.1f%%' % (100 * either / n),
          '| longest stretch with neither: %d mm at %s' % (worst, worst_at), '| edge kinds', kinds_seen)
