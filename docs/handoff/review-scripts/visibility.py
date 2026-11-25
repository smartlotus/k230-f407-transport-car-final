# Which enabled landmarks does the arm camera (drive view, R37 sim optics) see along the M1-9 routes?
import json, math, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import camcheck_lib as cc
from host.sim.kin import scenario as sc
from host.sim.kin.rig import Rig

f = json.load(open('config/field.json'))
LM = f['landmarks_mm']['value']
EN = set(f['enabled_landmark_kinds']['value'])
m = dict(fx=328, fy=328, cx=319.5, cy=179.5, k1=0, k2=0, mount=[1, 0, 0, 0, -1, 0, 0, 0, -1])
arm = dict(px=79.05, py=33, r=180, e=0); TH = math.radians(-90); H = 400
HALF_W, HALF_L, MARGIN = 140.0, 147.5, 10.0

def visible(x, y, yaw_deg, kinds):
    psi = math.radians(yaw_deg); c, s = math.cos(psi), math.sin(psi)
    out = []
    for k, lx, ly in LM:
        if k not in kinds: continue
        dx, dy = lx - x, ly - y
        bx, by = c * dx + s * dy, -s * dx + c * dy
        if abs(bx) <= HALF_W + MARGIN and abs(by) <= HALF_L + MARGIN: continue
        uv = cc.b2p(m, arm, TH, H, bx, by, 0)
        if uv is None: continue
        if 8 <= uv[0] <= 631 and 8 <= uv[1] <= 351: out.append((k, lx, ly))
    return out

log = []
rig_ref = {}
_init = Rig.__init__
def init(self, *a, **kw):
    _init(self, *a, **kw); rig_ref['rig'] = self
Rig.__init__ = init
_obs = sc.Judge.observe
def observe(self, now, stage, tx, ty, tyaw):
    st = rig_ref['rig'].car.status()
    log.append((now, stage, tx, ty, tyaw, st['mission'], st['follow_state'], st['round_id']))
    return _obs(self, now, stage, tx, ty, tyaw)
sc.Judge.observe = observe

def analyse(name, spec):
    log.clear()
    r = sc.run_scenario(spec)
    rows = [t for t in log if t[7] and t[5] == 'DRIVE']
    res = {}
    for label, kinds in (('enabled(0,2)', EN), ('all(0,1,2,3)', {0, 1, 2, 3})):
        n0 = n1 = n2 = 0; gap = worst = 0.0; gap_ms = worst_ms = 0; px = py = None; dist_total = 0.0
        worst_at = None
        for now, stage, x, y, yaw, mis, fs, rid in rows:
            v = visible(x, y, yaw, kinds); k = len(v)
            d = 0.0 if px is None else math.hypot(x - px, y - py); px, py = x, y; dist_total += d
            if k == 0:
                n0 += 1; gap += d; gap_ms += 10
                if gap > worst: worst, worst_at = gap, (stage, round(x), round(y), round(yaw))
                worst_ms = max(worst_ms, gap_ms)
            else:
                gap = 0.0; gap_ms = 0
            if k == 1: n1 += 1
            if k >= 2: n2 += 1
        n = len(rows)
        res[label] = dict(drive_ticks=n, none_pct=round(100 * n0 / n, 1), one_pct=round(100 * n1 / n, 1), two_plus_pct=round(100 * n2 / n, 1),
                          longest_blind_mm=round(worst), longest_blind_ms=worst_ms, at=worst_at, drive_mm=round(dist_total))
    print(name, r['outcome'], r['elapsed_ms'])
    for k, v in res.items(): print('   ', k, v)
    return rows

for name, spec in (('z1-g3', {'zone': 1, 'grids': [3]}), ('z2-g37', {'zone': 2, 'grids': [3, 7]}), ('z1-g0', {'zone': 1, 'grids': []})):
    rows = analyse(name, spec)
# at start (parked in zone 1, yaw 0) and zone 2
for z, (x, y) in (('zone1 start', (150, 150)), ('zone2 start', (150, 2250))):
    print(z, 'enabled visible:', visible(x, y, 0.0, EN), '| all kinds:', visible(x, y, 0.0, {0, 1, 2, 3}))
# heading histogram during drive for the last scenario
from collections import Counter
print('headings (deg, rounded to 90) share of drive ticks:', {k: round(100 * v / len(rows), 1) for k, v in Counter(round(t[4] / 90) * 90 % 360 for t in rows).items()})
