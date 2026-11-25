# Independent look at M3-2: where the car actually stops while searching for the QR board, and the raw-zone dock offset.
import math
from host.sim.kin import scenario as sc
from host.sim.kin.rig import Rig
log = []; ref = {}
_init = Rig.__init__
def init(self, *a, **kw): _init(self, *a, **kw); ref['rig'] = self
Rig.__init__ = init
_obs = sc.Judge.observe
def observe(self, now, stage, tx, ty, tyaw):
    rig = ref['rig']; st = rig.car.status()
    log.append((now, stage, tx, ty, tyaw, st['mission'], st['round_id'], any(abs(x) > 1e-6 for x in rig.rpm), st.get('task') or '', st['state']))
    return _obs(self, now, stage, tx, ty, tyaw)
sc.Judge.observe = observe
def qr(name, spec):
    log.clear(); r = sc.run_scenario(spec)
    rows = [t for t in log if t[6] and t[5] == 'QR']
    stops = []; still = 0
    for t in rows:
        if not t[7]:
            still += 1
            if still == 30: stops.append(round(t[3] - 1200))      # stopped for 300 ms: a dwell position (offset along the lane from node 1)
        else: still = 0
    ys = [t[3] for t in rows]
    leave = next((t for t in log if t[6] and t[0] > rows[-1][0]), None)
    print('%-26s %s/%s picks %d violation %s | QR phase %d ms, y range %.0f..%.0f (nominal 1200) | dwell offsets %s | pose when leaving QR (%.1f, %.1f)' % (
        name, r['outcome'], r['mission_fault'], r['picks'], r['judge']['violation'], len(rows) * 10, min(ys), max(ys), stops, leave[2] if leave else float('nan'), leave[3] if leave else float('nan')))
base = {'zone': 1, 'grids': [3]}
qr('board at nominal', dict(base))
qr('board +100', dict(base, site={'qr_dy_mm': 100}))
qr('board -100', dict(base, site={'qr_dy_mm': -100}))
qr('board -130', dict(base, site={'qr_dy_mm': -130}))
qr('board +250 (out of reach)', dict(base, site={'qr_dy_mm': 250}))
def dock(name, dx):
    log.clear(); r = sc.run_scenario(dict(base, configure={'site.raw_dock_dx_mm': dx}))
    seen = {}
    for t in log:
        if t[6] and t[5] in ('TARGET', 'GRIP') and t[1] in (1, 4): seen.setdefault(t[1], (round(t[2], 1), round(t[3], 1), round(t[4], 1)))
    print('%-26s %s picks %d places %d violation %s lane_min %.1f | truth pose at the raw zone, stages 1 and 4: %s' % (name, r['outcome'], r['picks'], r['places'], r['judge']['violation'], r['judge']['lane_min_clearance_mm'], seen))
for dx in (0, 80, -80, 200): dock('raw_dock_dx %+d' % dx, dx)
