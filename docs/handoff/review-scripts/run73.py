import json, math, sys, importlib.util
ROOT = '.'
spec_ = importlib.util.spec_from_file_location('mcdrv', ROOT + '/.ops/local/m2-4b-mc.py'); drv = importlib.util.module_from_spec(spec_); spec_.loader.exec_module(drv)
from host.sim.kin.montecarlo import sample_spec
from host.sim.kin import scenario as sc
from host.sim.kin.rig import Rig
letter, idx = sys.argv[1], int(sys.argv[2])
args = dict(A=(False, False, False), B=(True, False, False), C=(True, False, True), D=(True, True, False), E=(True, True, True), F=(True, True, True))[letter]
prof = drv.variant_profile(letter, *args, **({'k_cross': 0.01} if letter == 'F' else {}))
spec, drawn = sample_spec(prof, idx, drv.SEED)
log = []; ref = {}
_init = Rig.__init__
def init(self, *a, **kw): _init(self, *a, **kw); ref['rig'] = self
Rig.__init__ = init
_obs = sc.Judge.observe
def observe(self, now, stage, tx, ty, tyaw):
    st = ref['rig'].car.status()
    est = st['pose']; e = math.hypot(est[0] - tx, est[1] - ty); dy = math.degrees((est[2] - math.radians(tyaw) + math.pi) % (2 * math.pi) - math.pi)
    log.append((now, stage, round(tx), round(ty), round(tyaw, 1), round(est[0]), round(est[1]), round(e, 1), round(dy, 2), st.get('loc_mode'), st.get('fix_pose'), st.get('fix_point'), st.get('fix_rejected'), st['loc'], st['follow_state'], round(st.get('sigma_major_mm', 0), 1)))
    return _obs(self, now, stage, tx, ty, tyaw)
sc.Judge.observe = observe
out = sc.run_scenario(spec)
rec = json.load(open(ROOT + '/evidence/m2/m2-4b/mc-%s.json' % letter))['results'][idx]
print('rerun:', out['outcome'], out['mission_fault'], out['elapsed_ms'], 'violation', out['judge']['violation'], 'lane_min', out['judge']['lane_min_clearance_mm'], '| trace equal to evidence:', out['trace_sha256'] == rec['trace_sha256'])
print('cols: now stage truth(x,y,yaw) est(x,y) err_mm err_deg mode fix_pose fix_point rejected loc follow sigma')
lo, hi = int(sys.argv[3]), int(sys.argv[4]); stepn = int(sys.argv[5]) if len(sys.argv) > 5 else 10
prev_mode = None
for row in log:
    if lo <= row[0] <= hi and (row[0] % stepn == 0 or row[9] != prev_mode): print(row)
    prev_mode = row[9]
