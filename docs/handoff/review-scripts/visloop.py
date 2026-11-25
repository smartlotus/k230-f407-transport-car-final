# Independent look at the M2-3 closed loop: my own error/visibility accounting around run_scenario.
import json, math, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import camcheck_lib as cc
from host.sim.kin import scenario as sc
from host.sim.kin.rig import Rig
f = json.load(open('config/field.json'))
LM = f['landmarks_mm']['value']
m = dict(fx=328, fy=328, cx=319.5, cy=179.5, k1=0, k2=0, mount=[1, 0, 0, 0, -1, 0, 0, 0, -1])
arm = dict(px=79.05, py=33, r=180, e=0); TH = math.radians(-90)
def visible(x, y, yaw_deg, kinds):
    psi = math.radians(yaw_deg); c, s = math.cos(psi), math.sin(psi); n = 0
    for k, lx, ly in LM:
        if k not in kinds: continue
        dx, dy = lx - x, ly - y; bx, by = c * dx + s * dy, -s * dx + c * dy
        if abs(bx) <= 150 and abs(by) <= 157.5: continue
        uv = cc.b2p(m, arm, TH, 400, bx, by, 0)
        if uv and 4 <= uv[0] <= 636 and 4 <= uv[1] <= 356: n += 1
    return n
log = []; ref = {}
_init = Rig.__init__
def init(self, *a, **kw): _init(self, *a, **kw); ref['rig'] = self
Rig.__init__ = init
_obs = sc.Judge.observe
def observe(self, now, stage, tx, ty, tyaw):
    st = ref['rig'].car.status()
    log.append((now, stage, tx, ty, tyaw, st['pose'], st['mission'], st['round_id'], st.get('loc_mode'), st.get('fix_pose'), st.get('fix_point'), st.get('fix_rejected'), st.get('fix_dropped'), st['loc'], st['state']))
    return _obs(self, now, stage, tx, ty, tyaw)
sc.Judge.observe = observe
def run(name, spec):
    log.clear(); r = sc.run_scenario(spec)
    rows = [t for t in log if t[7]]
    emax = 0.0; at = None; ymax = 0.0
    for now, stage, x, y, yaw, est, mis, rid, lm, fp, fpt, fr, fd, loc, state in rows:
        e = math.hypot(est[0] - x, est[1] - y)
        if mis == 'DRIVE' and e > emax: emax, at = e, (now, stage, round(x), round(y), round(yaw))
        d = abs((est[2] - math.radians(yaw) + math.pi) % (2 * math.pi) - math.pi); ymax = max(ymax, math.degrees(d))
    last = rows[-1]
    holds = [t for t in rows if t[8] == 1]
    print('%-34s %s/%s elapsed %d | judge violation %s lane_min %.1f | my max drive err %.2f mm at %s, yaw %.3f deg | fix pose/point/rej/drop %s/%s/%s/%s' % (
        name, r['outcome'], r['mission_fault'], r['elapsed_ms'], r['judge']['violation'], (r['judge']['lane_min_clearance_mm'] or float('nan')), emax, at, ymax, last[9], last[10], last[11], last[12]))
    if holds:
        h0 = holds[0]; print('    first HOLD at ms %d stage %d truth (%.0f, %.0f, %.0f deg) | landmarks visible there: enabled %d, all kinds %d | hold ticks %d' % (
            h0[0], h0[1], h0[2], h0[3], h0[4], visible(h0[2], h0[3], h0[4], {0, 2}), visible(h0[2], h0[3], h0[4], {0, 1, 2, 3}), len(holds)))
    return r
base = {'zone': 1, 'grids': [3]}
run('nominal, vision off', dict(base))
run('nominal, vision on', dict(base, vision={'enabled': True}))
run('gyro scale 1.01, vision off', dict(base, imu={'scale': 1.01}))
run('gyro scale 1.01, vision on', dict(base, imu={'scale': 1.01}, vision={'enabled': True}))
run('gyro scale 1.01, vision on, 1px', dict(base, imu={'scale': 1.01}, vision={'enabled': True, 'pixel_sigma': 1.0}))
run('radius 1.04, vision on', dict(base, plant={'radius_scale_common': 1.04}, vision={'enabled': True}))
run('lane gate on, vision on', dict(base, configure={'ignore_lane_clearance': 0}, vision={'enabled': True}))
run('lane gate on, vision off', dict(base, configure={'ignore_lane_clearance': 0}))
