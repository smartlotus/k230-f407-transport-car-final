# TRACK mode with a large along-track sigma (after a blind strafe): do false points get accepted, and does
# "a correction larger than 30 mm / 3 deg needs a second agreeing frame" stop them without losing real fixes?
import math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import locproto as lp
def frame(true, rng, miss, false_rate, px, outlier):
    obs = []
    for o in lp.observe(true, noise_px=px, rng=rng):
        if rng.random() < miss: continue
        if rng.random() < outlier:
            a = rng.uniform(0, 2 * math.pi); r = rng.uniform(60, 180); o = (o[0], round(o[1] + r * math.cos(a)), round(o[2] + r * math.sin(a)), o[3])
        obs.append(o)
    L = math.exp(-false_rate); p = 1.0; k = 0
    while True:
        p *= rng.random()
        if p <= L: break
        k += 1
    for _ in range(k): obs.append((rng.choice((0, 1, 2, 3)), rng.randrange(40, 6360), rng.randrange(40, 3560), 60))
    rng.shuffle(obs); return obs
def study(name, sx, sy, syaw, confirm, n=20000, seed=4, false_rate=0.1, miss=0.4, pose_only=False):
    rng = random.Random(seed); P = [[sx ** 2, 0, 0], [0, sy ** 2, 0], [0, 0, math.radians(syaw) ** 2]]
    applied = bad = good_big = lost_big = 0; worst = 0.0; kinds = {}; badk = {}
    for _ in range(n):
        true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-2, 2)))
        prior = (true[0] + rng.gauss(0, sx), true[1] + rng.gauss(0, sy), true[2] + rng.gauss(0, math.radians(syaw)))
        f1 = frame(true, rng, miss, false_rate, 1.5, 0.03)
        st, d, Pn, meas = lp.update(f1, prior, P)
        if not st.startswith('ACCEPTED'): continue
        if pose_only and st != 'ACCEPTED_POSE': continue
        kinds[st] = kinds.get(st, 0) + 1
        big = math.hypot(d[0], d[1]) > 30 or abs(d[2]) > math.radians(3)
        if confirm and big:
            f2 = frame(true, rng, miss, false_rate, 1.5, 0.03)
            st2, d2, _, _ = lp.update(f2, prior, P)
            ok = st2.startswith('ACCEPTED') and math.hypot(d2[0] - d[0], d2[1] - d[1]) <= 30 and abs(d2[2] - d[2]) <= math.radians(3)
            if st2 != st: ok = False
            if not ok:
                eb = math.hypot(prior[0] - true[0], prior[1] - true[1]); post = lp.apply(prior, d, prior)
                if math.hypot(post[0] - true[0], post[1] - true[1]) < eb - 10: lost_big += 1      # a real fix that had to wait
                continue
            d = d2
        post = lp.apply(prior, d, prior); eb = math.hypot(prior[0] - true[0], prior[1] - true[1]); ea = math.hypot(post[0] - true[0], post[1] - true[1])
        applied += 1
        if ea > eb + 25: bad += 1; worst = max(worst, ea); badk[st] = badk.get(st, 0) + 1
        if big and ea < eb - 10: good_big += 1
    print('%-46s pose_only=%-5s confirm=%-5s applied %5d | made worse by >25 mm: %3d (%.3f%%), worst error after %.0f mm | big real fixes applied %d, deferred %d | first-frame kinds %s, bad by kind %s' % (
        name, pose_only, confirm, applied, bad, 100 * bad / max(1, applied), worst, good_big, lost_big, kinds, badk))
for name, sx, sy, syaw in (('sigma 45 / 10 mm, 1 deg', 45, 10, 1.0), ('sigma 80 / 10 mm, 1 deg', 80, 10, 1.0), ('sigma 130 / 10 mm, 1 deg', 130, 10, 1.0)):
    for po, c in ((False, False), (True, False), (True, True)): study(name, sx, sy, syaw, c, pose_only=po)
