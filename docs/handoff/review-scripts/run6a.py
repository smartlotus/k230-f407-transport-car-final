import json, math, sys, importlib.util
ROOT = '.'
spec_ = importlib.util.spec_from_file_location('mcdrv', ROOT + '/.ops/local/m2-4c-mc.py'); drv = importlib.util.module_from_spec(spec_); spec_.loader.exec_module(drv)
from host.sim.kin.montecarlo import sample_spec
from host.sim.kin import scenario as sc
from host.sim.kin.rig import Rig
letter, idx = sys.argv[1], int(sys.argv[2])
args = dict(G=(False, True, True, False, False), H=(True, True, True, False, False), I=(True, True, True, False, True), J=(True, True, True, True, True),
            K=(False, False, True, False, False), L=(True, False, True, False, True), M=(True, True, False, True, True), N=(True, True, False, False, True))[letter]
prof = drv.prof_gjkm(letter, *args)
spec, drawn = sample_spec(prof, idx, drv.SEED)
log = []; ref = {}; kframes = []
_init = Rig.__init__
def init(self, *a, **kw): _init(self, *a, **kw); ref['rig'] = self
Rig.__init__ = init
_obs = sc.Judge.observe
def observe(self, now, stage, tx, ty, tyaw):
    st = ref['rig'].car.status()
    est = st['pose']; e = math.hypot(est[0] - tx, est[1] - ty); dy = math.degrees((est[2] - math.radians(tyaw) + math.pi) % (2 * math.pi) - math.pi)
    log.append((now, stage, round(tx), round(ty), round(tyaw, 1), round(est[0]), round(est[1]), round(e, 1), round(dy, 2), st.get('loc_mode'), st.get('fix_pose'), st.get('fix_point'), st.get('fix_edge'), st['loc'], st['follow_state'], round(st.get('sigma_major_mm', 0), 1)))
    rig = ref['rig']; buf = bytes(rig.k230_to_f407); n0 = ref.get('n0', 0)
    if len(buf) > n0:
        for ln in buf[n0:].split(b'\n'):
            if ln.startswith(b'$K'): kframes.append((now, ln.decode(), (tx, ty, tyaw), tuple(est)))
        ref['n0'] = len(buf)
    return _obs(self, now, stage, tx, ty, tyaw)
sc.Judge.observe = observe
out = sc.run_scenario(spec)
rec = json.load(open(ROOT + '/evidence/m2/m2-4c/mc-%s.json' % letter))['results'][idx]
print('rerun:', out['outcome'], out['mission_fault'], out['elapsed_ms'], 'violation', out['judge']['violation'], 'lane_min', out['judge']['lane_min_clearance_mm'], '| trace equal to evidence:', out['trace_sha256'] == rec['trace_sha256'])
print('cols: now stage truth(x,y,yaw) est(x,y) err_mm err_deg mode fix_pose fix_point rejected loc follow sigma')
lo, hi = int(sys.argv[3]), int(sys.argv[4]); stepn = int(sys.argv[5]) if len(sys.argv) > 5 else 10
prev_mode = None
for row in log:
    if lo <= row[0] <= hi and (row[0] % stepn == 0 or row[9] != prev_mode): print(row)
    prev_mode = row[9]

import locproto as lp, camcheck_lib as cc
print('--- K frames in window ---')
for now, ln, truth, est in kframes:
    if lo <= now <= hi:
        f = ln.split('*')[0].split(','); npts = int(f[5]); ne = int(f[6]); pts = [(int(f[7 + 4 * i]), int(f[8 + 4 * i]), int(f[9 + 4 * i]), int(f[10 + 4 * i])) for i in range(npts)]
        # classify each point: nearest true landmark projection (ideal) in px
        true_px = lp.observe((truth[0], truth[1], math.radians(truth[2])), kinds=(0, 1, 2, 3))
        tags = []
        for k, U, V, sc in pts:
            best = min((math.hypot(U - tu, V - tv) / 10 for tk, tu, tv, _ in true_px if tk == k), default=999)
            b = cc.p2b(lp.CAM, lp.ARM, lp.TH, lp.HGT, U / 10, V / 10, 0)
            tags.append('k%d s%d %s(%.0fpx) body(%.0f,%.0f)' % (k, sc, 'TRUE' if best < 8 else 'FALSE/OUT', best, b[0], b[1]))
        print(now, 'age', f[4], 'ne', ne, 'truth (%.0f,%.0f,%.1f)' % truth, 'est (%.0f,%.0f,%.1f deg)' % (est[0], est[1], math.degrees(est[2])), '|', '; '.join(tags))
