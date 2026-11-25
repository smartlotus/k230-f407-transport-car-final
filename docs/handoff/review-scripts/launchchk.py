# Independent look at the M3-4 launch sequence: phases, arm yaw, first wheel command, first accepted fix.
import math
from host.sim.kin import scenario as sc
from host.sim.kin.rig import Rig
log = []; ref = {}
_init = Rig.__init__
def init(self, *a, **kw): _init(self, *a, **kw); ref['rig'] = self
Rig.__init__ = init
_obs = sc.Judge.observe
def observe(self, now, stage, tx, ty, tyaw):
    rig = ref['rig']; st = rig.car.status(); fb = rig.car.arm_feedback()
    log.append((now, st['state'], st.get('launch'), st['mission'], round(fb['actual']['yaw_deg'], 1) if fb else None, st.get('fix_pose', 0) + st.get('fix_point', 0) + st.get('fix_edge', 0),
                any(abs(x) > 1e-6 for x in rig.rpm), st['round_id'], st['elapsed_ms'], st.get('stop')))
    return _obs(self, now, stage, tx, ty, tyaw)
sc.Judge.observe = observe
def run(name, spec):
    log.clear(); r = sc.run_scenario(spec)
    t0 = next(t[0] for t in log if t[7]); phases = []
    for t in log:
        if not t[7]: continue
        if not phases or phases[-1][0] != t[2]: phases.append([t[2], t[0] - t0, t[0] - t0])
        phases[-1][2] = t[0] - t0
    first_move = next((t[0] - t0 for t in log if t[7] and t[6]), None)
    yaw_before = next(t[4] for t in log if not t[7] and t[1] == 'READY')
    yaw_at_start = next(t[4] for t in log if t[7] and t[2] == 0)
    first_fix = next((t[0] - t0 for t in log if t[7] and t[5] > 0), None)
    moved_in_launch = any(t[6] for t in log if t[7] and t[2] in (1, 2))
    print('%-34s %s/%s elapsed %d picks %d places %d | launch phases (phase, from ms, to ms after press): %s | arm yaw READY %s -> at mission start %s | first accepted fix +%s ms | first wheel command +%s ms | wheels moved during launch: %s' % (
        name, r['outcome'], r['mission_fault'], r['elapsed_ms'], r['picks'], r['places'], phases[:4], yaw_before, yaw_at_start, first_fix, first_move, moved_in_launch))
run('zone 1, vision off', {'zone': 1, 'grids': [3]})
run('zone 1, vision on', {'zone': 1, 'grids': [3], 'vision': {'enabled': True}})
run('zone 2, vision on', {'zone': 2, 'grids': [3, 7], 'vision': {'enabled': True}})
run('zone 2, vision on, fix required', {'zone': 2, 'grids': [3, 7], 'vision': {'enabled': True}, 'configure': {'launch.start_fix_required': 1}})
