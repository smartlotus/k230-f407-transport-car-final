# How often does RELOC accept a wrong pose when false points are present, and which rule fixes it?
import math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import locproto as lp
def frame(true, rng, miss, false_rate, px):
    obs = [o for o in lp.observe(true, noise_px=px, rng=rng) if rng.random() > miss]
    k = 0; L = math.exp(-false_rate); p = 1.0
    while True:
        p *= rng.random()
        if p <= L: break
        k += 1
    for _ in range(k): obs.append((rng.choice((0, 1, 2, 3)), rng.randrange(40, 6360), rng.randrange(40, 3560), 60))
    rng.shuffle(obs); return obs
def study(name, sig_mm, sig_deg, gmm, grad, min_n=2, confirm=False, false_rate=0.3, miss=0.3, n=6000, seed=5):
    rng = random.Random(seed); ok = wrong = none = 0
    P = [[sig_mm ** 2, 0, 0], [0, sig_mm ** 2, 0], [0, 0, math.radians(sig_deg) ** 2]]
    def solve(obs, prior):
        st, d, Pn, meas = lp.update(obs, prior, P, reloc=True, cfg_over=dict(gmm=gmm, grad=grad))
        if st != 'ACCEPTED_POSE' or meas[3] < min_n: return None
        return lp.apply(prior, d, prior), meas
    for _ in range(n):
        true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-2, 2)))
        prior = (true[0] + rng.uniform(-110, 110), true[1] + rng.uniform(-110, 110), true[2] + math.radians(rng.uniform(-2, 2)))
        a = solve(frame(true, rng, miss, false_rate, 1.5), prior)
        if a is None: none += 1; continue
        if confirm:
            b = solve(frame(true, rng, miss, false_rate, 1.5), prior)
            if b is None or math.hypot(a[1][0][0] - b[1][0][0], a[1][0][1] - b[1][0][1]) > 30 or abs(lp.wrap(a[1][1] - b[1][1])) > math.radians(3): none += 1; continue
        post = a[0]; e = math.hypot(post[0] - true[0], post[1] - true[1])
        if e < 25: ok += 1
        else: wrong += 1
    print('%-58s accepted ok %5d  WRONG %4d (%.2f%% of accepts)  no result %5d' % (name, ok, wrong, 100 * wrong / max(1, ok + wrong), none))
if __name__ == "__main__":
  for fr in (0.1, 0.3):
      print('false_rate', fr, '(per frame), miss 0.3, prior off by up to 110 mm, yaw off by up to 2 deg')
      study('baseline: sigma 150 mm / 15 deg, gates 500 mm / 0.70 rad', 150, 15, 500, 0.70, false_rate=fr)
      study('yaw tight: sigma 150 mm / 4 deg, gates 500 mm / 0.15 rad', 150, 4, 500, 0.15, false_rate=fr)
      study('yaw tight + position gate 300 mm', 150, 4, 300, 0.15, false_rate=fr)
      study('baseline + at least 3 matches', 150, 15, 500, 0.70, min_n=3, false_rate=fr)
      study('baseline + two-frame confirmation', 150, 15, 500, 0.70, confirm=True, false_rate=fr)
      study('yaw tight + two-frame confirmation', 150, 4, 500, 0.15, confirm=True, false_rate=fr)
