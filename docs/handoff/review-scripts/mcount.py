# Independent check of M3-3: read the M frames the car sent to the K230 over a full nominal run.
import sys
from host.sim.kin import scenario as sc
from host.sim.kin.rig import Rig
ref = {}
_init = Rig.__init__
def init(self, *a, **kw): _init(self, *a, **kw); ref['rig'] = self
Rig.__init__ = init
r = sc.run_scenario({'zone': 2, 'grids': [3, 7]})
buf = bytes(ref['rig'].f407_to_k230)
ms = [ln.decode() for ln in buf.split(b'\n') if ln.startswith(b'$M,')]
print('outcome', r['outcome'], 'picks/places (workcell)', r['picks'], r['places'], '| M frames', len(ms))
seq = []; prev = None; bad = []
for ln in ms:
    f = ln.split('*')[0].split(',')
    # M,tx_seq,round_id,state,zone,task,picks,places,elapsed_ds,fault
    cur = (f[3], f[5], int(f[6]), int(f[7]), f[9])
    if prev is None or cur != prev:
        seq.append((f[8],) + cur)
        if prev is not None:
            dp, dq = cur[2] - prev[2], cur[3] - prev[3]
            if dp not in (0, 1) or dq not in (0, 1) or (dp and dq) or cur[3] > cur[2]: bad.append((prev, cur))
    prev = cur
print('distinct states seen:', sorted({s[1] for s in seq}), '| boot faults seen:', sorted({s[5] for s in seq if s[1] == 'BOOT'}))
print('count changes (elapsed_ds, picks, places):', [(s[0], s[3], s[4]) for i, s in enumerate(seq) if i == 0 or (s[3], s[4]) != (seq[i - 1][3], seq[i - 1][4])])
print('violations', bad[:3], '| final', seq[-1])
