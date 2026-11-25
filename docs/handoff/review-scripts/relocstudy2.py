import math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import locproto as lp
from relocstudy import frame
def study(name, over, confirm, false_rate, n=6000, seed=5):
    rng = random.Random(seed); ok = wrong = none = 0
    P = [[150.0 ** 2, 0, 0], [0, 150.0 ** 2, 0], [0, 0, math.radians(4) ** 2]]
    def solve(obs, prior):
        st, d, Pn, meas = lp.update(obs, prior, P, reloc=True, cfg_over=over)
        return None if st != 'ACCEPTED_POSE' else (lp.apply(prior, d, prior), meas)
    for _ in range(n):
        true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-2, 2)))
        prior = (true[0] + rng.uniform(-110, 110), true[1] + rng.uniform(-110, 110), true[2] + math.radians(rng.uniform(-2, 2)))
        a = solve(frame(true, rng, 0.3, false_rate, 1.5), prior)
        if a is None: none += 1; continue
        if confirm:
            b = solve(frame(true, rng, 0.3, false_rate, 1.5), prior)
            if b is None or math.hypot(a[1][0][0] - b[1][0][0], a[1][0][1] - b[1][0][1]) > 30 or abs(lp.wrap(a[1][1] - b[1][1])) > math.radians(3): none += 1; continue
        e = math.hypot(a[0][0] - true[0], a[0][1] - true[1])
        if e < 25: ok += 1
        else: wrong += 1
    print('%-66s false %.1f: ok %5d WRONG %3d none %5d' % (name, false_rate, ok, wrong, none))
for fr in (0.1, 0.3):
    study('m2-4b reloc (gate 500 mm / 0.15 rad, cost margin 12) + confirm', dict(gmm=500, grad=0.15), True, fr)
    study('same, any equal-support rival = ambiguous + confirm', dict(gmm=500, grad=0.15, amb_cost=1e9), True, fr)
    study('same, any equal-support rival = ambiguous, no confirm', dict(gmm=500, grad=0.15, amb_cost=1e9), False, fr)
