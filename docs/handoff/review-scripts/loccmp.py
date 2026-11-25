# Third-party check: the repo's Python reference for the localizer update vs my own prototype of the contract.
import json, math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import locproto as lp
from host.ref import loc_update as ref
f = json.load(open('config/field.json'))
LMcfg = [(float(x), float(y), int(k)) for k, x, y in f['landmarks_mm']['value']]
cfg = dict(enabled_kinds=[0, 2], min_score=40, sigma_px=2.0, sigma_model_mm=4.0, trusted_radius_mm=480, occlude_half_x_mm=150, occlude_half_y_mm=157.5,
           cand_max_mm=380, assoc_chi2=13.82, baseline_mm=85, pair_residual_mm=35, inlier_mm=28, cost_per_mm=0.12, cost_per_rad=28,
           ambiguity_cost=12, ambiguity_mm=85, ambiguity_rad=0.18, hyp_gate_mm=220, hyp_gate_rad=0.33, reloc_gate_mm=500, reloc_gate_rad=0.70,
           pose_chi2=11.34, point_chi2=9.21, max_delay_ms=200, latency_ms=0, reloc_sigma_mm=150, reloc_sigma_rad=math.radians(15), landmarks=LMcfg)
model = dict(lp.CAM); arm = dict(pivot_x_mm=79.05, pivot_y_mm=33, radius_mm=180, lateral_mm=0); view = dict(theta_rad=lp.TH, height_mm=400)
NAMES = ref.STATUS_NAMES
rng = random.Random(2024); n = 0; mism = []; cases = []; big = []; maxd = maxy = maxP = 0.0; dist = {}
sig = ((5, 0.5), (20, 2), (60, 5), (150, 15))
while n < 6000:
    true = (rng.uniform(200, 2200), rng.uniform(200, 2200), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-5, 5)) if rng.random() < 0.5 else rng.uniform(-math.pi, math.pi))
    obs = lp.observe(true, noise_px=rng.uniform(0, 2), rng=rng)
    obs = [o for o in obs if rng.random() > 0.2]
    for _ in range(rng.choice((0, 0, 1, 2))):
        obs.append((rng.choice((0, 2)), rng.randrange(0, 6400), rng.randrange(0, 3600), 90))
    rng.shuffle(obs)
    if not obs: continue
    n += 1
    sm, sd = rng.choice(sig); reloc = sm == 150 and rng.random() < 0.7
    P = [[sm ** 2, 0, 0], [0, sm ** 2, 0], [0, 0, math.radians(sd) ** 2]]
    # correlated P sometimes
    if rng.random() < 0.3: P[0][2] = P[2][0] = 0.5 * sm * math.radians(sd); P[0][1] = P[1][0] = 0.3 * sm * sm
    prior = (true[0] + rng.gauss(0, sm), true[1] + rng.gauss(0, sm), true[2] + rng.gauss(0, math.radians(sd)))
    st_a, d_a, P_a, meas = lp.update(obs, prior, P, reloc=reloc)
    frame = dict(received_ms=1000, age_ms=40, points=[(k, sc, U, V) for k, U, V, sc in obs])
    r = ref.update(frame, prior, [row[:] for row in P], cfg, model, arm, view, 1010, reloc, history=[prior])
    st_b = NAMES[r['status']]
    dist[st_b] = dist.get(st_b, 0) + 1
    if st_a != st_b: mism.append((n, st_a, st_b, len(obs), sm, reloc)); cases.append((obs, prior, P, reloc, true)); continue
    if st_a.startswith('ACCEPTED'):
        db = r['delta']
        maxd = max(maxd, math.hypot(d_a[0] - db[0], d_a[1] - db[1])); maxy = max(maxy, abs(d_a[2] - db[2]))
        if math.hypot(d_a[0] - db[0], d_a[1] - db[1]) > 1e-6: big.append((n, st_a, round(math.hypot(d_a[0] - db[0], d_a[1] - db[1]), 3), len(obs), sm, reloc)); cases.append((obs, prior, P, reloc, true))
        Pb = r['P']
        for i in range(3):
            for j in range(3):
                den = max(abs(P_a[i][j]), 1e-6); maxP = max(maxP, abs(P_a[i][j] - Pb[i][j]) / den)
print('scenes', n, 'status mismatches', len(mism), mism[:12])
print('distribution', dist)
print('accepted with delta diff > 1e-6 mm:', len(big), big[:10])
import pickle; pickle.dump(cases, open('/tmp/m17review/cases.pkl', 'wb'))
print('max delta diff mm %.3e  yaw rad %.3e  max rel P diff %.3e' % (maxd, maxy, maxP))
# apply_delta vs prototype
p = (1000.0, 500.0, 0.3); qs = [(1100.0, 520.0, 0.5), (900.0, 480.0, 0.1)]; d = (5.0, -3.0, 0.02)
print('apply ref', ref.apply_delta(qs, p, d)); print('apply mine', [lp.apply(p, d, q) for q in qs])
print('inflate', ref.inflate([[4, 1, 0.1], [1, 30000, 0.2], [0.1, 0.2, 1e-6]], 150, math.radians(15)))
