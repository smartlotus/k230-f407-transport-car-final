# Third-party check: the repo's Python reference for edge updates vs my own prototype.
import json, math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import edgeproto as ep, locproto as lp
from host.ref import loc_update as ref
f = json.load(open('config/field.json'))
cfg = dict(enabled_edge_kinds=[0], edge_min_score=40, edge_min_len_mm=120.0, edge_sigma_mm=5.0, edge_sigma_rad=math.radians(0.5), edge_gate_rad=math.radians(15),
           edge_gate_mm=100.0, edge_end_margin_mm=40.0, edge_chi2=9.21, occlude_half_x_mm=150, occlude_half_y_mm=157.5, trusted_radius_mm=480,
           map_edges=[tuple(e) for e in f['map_edges_mm']['value']])
model = dict(lp.CAM); arm = dict(pivot_x_mm=79.05, pivot_y_mm=33, radius_mm=180, lateral_mm=0); view = dict(theta_rad=lp.TH, height_mm=400)
names = {getattr(ref, n): n for n in ('LOCE_ACCEPTED', 'LOCE_SKIPPED', 'LOCE_NO_CANDIDATE', 'LOCE_AMBIGUOUS', 'LOCE_GATE')}
mapn = {'ACCEPTED': 'LOCE_ACCEPTED', 'SHORT': 'LOCE_SKIPPED', 'PROJ': 'LOCE_SKIPPED', 'NO_CAND': 'LOCE_NO_CANDIDATE', 'AMBIG': 'LOCE_AMBIGUOUS', 'GATE': 'LOCE_GATE'}
rng = random.Random(77); n = 0; mism = []; maxd = maxy = maxP = 0.0; dist = {}
while n < 5000:
    true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-4, 4)) if rng.random() < 0.6 else rng.uniform(-math.pi, math.pi))
    edges = ep.synth_edges(true, noise_px=rng.uniform(0, 2), rng=rng)
    if not edges: continue
    e = list(edges[0])
    r = rng.random()
    if r < 0.1: e[1], e[2], e[3], e[4] = e[3], e[4], e[1], e[2]                   # reversed endpoint order -> wrong gray side
    elif r < 0.2: e = [0, rng.randrange(100, 6300), rng.randrange(100, 3500), rng.randrange(100, 6300), rng.randrange(100, 3500), 90]   # false edge
    sm, sd = rng.choice(((5, 0.5), (20, 2), (60, 5)))
    P = [[sm ** 2, 0, 0], [0, sm ** 2, 0], [0, 0, math.radians(sd) ** 2]]
    if rng.random() < 0.3: P[0][2] = P[2][0] = 0.5 * sm * math.radians(sd); P[0][1] = P[1][0] = 0.3 * sm * sm
    prior = (true[0] + rng.gauss(0, sm), true[1] + rng.gauss(0, sm), true[2] + rng.gauss(0, math.radians(sd)))
    n += 1
    st_a, res_a, P_a = ep.edge_update(tuple(e), prior, P)
    out = ref.update_edges([(e[0], e[5], e[1], e[2], e[3], e[4])], prior, [row[:] for row in P], cfg, model, arm, view, 1000, False)
    st_b = names[out['status'][0]]
    dist[st_b] = dist.get(st_b, 0) + 1
    if mapn[st_a] != st_b: mism.append((n, st_a, st_b)); continue
    if st_a == 'ACCEPTED':
        da = res_a[0]; db = out['delta']
        maxd = max(maxd, math.hypot(da[0] - db[0], da[1] - db[1])); maxy = max(maxy, abs(da[2] - db[2]))
        for i in range(3):
            for j in range(3):
                den = math.sqrt(abs(P_a[i][i] * P_a[j][j])); maxP = max(maxP, abs(P_a[i][j] - out['P'][i][j]) / den)
print('scenes', n, 'status mismatches', len(mism), mism[:10])
print('distribution', dist)
print('max delta diff mm %.3e  yaw rad %.3e  max normalised P diff %.3e' % (maxd, maxy, maxP))
