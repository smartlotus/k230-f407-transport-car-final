# TRACK with a large along-track sigma: which rule stops wrong accepts (false single points, period aliasing)?
import math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import locproto as lp
from confirmstudy import frame
def study(name, sx, sy, syaw, over, point_confirm, n=20000, seed=4):
    rng = random.Random(seed); P = [[sx ** 2, 0, 0], [0, sy ** 2, 0], [0, 0, math.radians(syaw) ** 2]]
    applied = 0; kinds = {}; badk = {}; worst = 0.0; rej = {}
    for _ in range(n):
        true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-2, 2)))
        prior = (true[0] + rng.gauss(0, sx), true[1] + rng.gauss(0, sy), true[2] + rng.gauss(0, math.radians(syaw)))
        f1 = frame(true, rng, 0.4, 0.1, 1.5, 0.03)
        st, d, Pn, meas = lp.update(f1, prior, P, cfg_over=over)
        if not st.startswith('ACCEPTED'): rej[st] = rej.get(st, 0) + 1; continue
        if point_confirm and st == 'ACCEPTED_POINT' and (math.hypot(d[0], d[1]) > 30 or abs(d[2]) > math.radians(3)):
            f2 = frame(true, rng, 0.4, 0.1, 1.5, 0.03)
            st2, d2, _, _ = lp.update(f2, prior, P, cfg_over=over)
            if not (st2.startswith('ACCEPTED') and math.hypot(d2[0] - d[0], d2[1] - d[1]) <= 30 and abs(d2[2] - d[2]) <= math.radians(3)):
                rej['UNCONFIRMED'] = rej.get('UNCONFIRMED', 0) + 1; continue
            st, d = st2, d2
        post = lp.apply(prior, d, prior); eb = math.hypot(prior[0] - true[0], prior[1] - true[1]); ea = math.hypot(post[0] - true[0], post[1] - true[1])
        applied += 1; kinds[st] = kinds.get(st, 0) + 1
        if ea > eb + 25: badk[st] = badk.get(st, 0) + 1; worst = max(worst, ea)
    print('  %-52s applied %5d %s | made worse by >25 mm %s worst %.0f mm | rejected %s' % (name, applied, kinds, badk or '{}', worst, {k: v for k, v in sorted(rej.items()) if k in ('AMBIGUOUS', 'NO_CONSENSUS', 'GATE', 'UNCONFIRMED')}))
for sx in (45, 80, 130):
    print('sigma along %d mm, across 10 mm, yaw 1 deg; frames: miss 0.4, false 0.1/frame, outliers 3%%' % sx)
    study('baseline (hyp gate 220 mm, cost margin 12)', sx, 10, 1.0, None, False)
    study('wide hyp gate 500 mm, any equal-support rival = ambiguous', sx, 10, 1.0, dict(gmm=500, amb_cost=1e9), False)
    study('  + single point with big correction needs 2nd frame', sx, 10, 1.0, dict(gmm=500, amb_cost=1e9), True)
