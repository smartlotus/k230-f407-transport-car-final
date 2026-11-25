# Single-point update: full gain vs "do not touch yaw" (third row of K zeroed, Joseph form keeps P valid).
import math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import locproto as lp, camcheck_lib as cc
def point_update(obs, prior, P, freeze):
    k, U, V, sc = obs; u, v = U / 10, V / 10
    b = cc.p2b(lp.CAM, lp.ARM, lp.TH, lp.HGT, u, v, 0)
    bp = [cc.p2b(lp.CAM, lp.ARM, lp.TH, lp.HGT, u + du, v + dv, 0) for du, dv in ((.5, 0), (-.5, 0), (0, .5), (0, -.5))]
    J = [[bp[0][0] - bp[1][0], bp[2][0] - bp[3][0]], [bp[0][1] - bp[1][1], bp[2][1] - bp[3][1]]]
    JJ = lp.mm(J, lp.tr(J)); Rb = [[4.0 * JJ[i][j] + (16.0 if i == j else 0) for j in range(2)] for i in range(2)]
    best = None
    for idx, (lk, lx, ly) in enumerate(lp.LM):
        if lk != k: continue
        z, H = lp.Hmat((prior[0], prior[1]), prior[2], (lx, ly)); nu = (b[0] - z[0], b[1] - z[1])
        if math.hypot(*nu) > 380: continue
        S = lp.mm(lp.mm(H, P), lp.tr(H)); S = [[S[i][j] + Rb[i][j] for j in range(2)] for i in range(2)]; Si = lp.inv2(S)
        d2 = sum(nu[i] * Si[i][j] * nu[j] for i in range(2) for j in range(2))
        if d2 <= 13.82 and (best is None or d2 < best[0]): best = (d2, nu, H, Si)
    if best is None or best[0] > 9.21: return None
    d2, nu, H, Si = best
    K = lp.mm(lp.mm(P, lp.tr(H)), Si)
    if freeze: K[2] = [0.0, 0.0]
    return lp.mv(K, nu)
for label, sig_yaw in (('sigma_yaw 0.6 deg', 0.6), ('sigma_yaw 1.5 deg', 1.5)):
    for freeze in (False, True):
        rng = random.Random(9); n = acc = 0; yaw_jump = []; pos_after = []; yaw_after = []; pos_before = []
        P = [[8.0 ** 2, 0, 0], [0, 8.0 ** 2, 0], [0, 0, math.radians(sig_yaw) ** 2]]
        while n < 6000:
            true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-3, 3)))
            obs = lp.observe(true, noise_px=1.5, rng=rng)
            if len(obs) != 1: continue
            n += 1
            o = obs[0]
            if rng.random() < 0.05:                       # outlier: displaced 6-18 px
                a = rng.uniform(0, 2 * math.pi); r = rng.uniform(60, 180); o = (o[0], round(o[1] + r * math.cos(a)), round(o[2] + r * math.sin(a)), o[3])
            prior = (true[0] + rng.gauss(0, 8), true[1] + rng.gauss(0, 8), true[2] + rng.gauss(0, math.radians(sig_yaw)))
            d = point_update(o, prior, P, freeze)
            if d is None: continue
            acc += 1; post = lp.apply(prior, d, prior)
            yaw_jump.append(abs(math.degrees(d[2]))); pos_after.append(math.hypot(post[0] - true[0], post[1] - true[1])); pos_before.append(math.hypot(prior[0] - true[0], prior[1] - true[1]))
            yaw_after.append(abs(math.degrees(lp.wrap(post[2] - true[2]))))
        q = lambda v, p: sorted(v)[int(p * (len(v) - 1))]
        print('%s  freeze_yaw=%-5s accepted %d | yaw change p50 %.2f p99 %.2f max %.2f deg | yaw err after p50 %.2f p95 %.2f max %.2f | pos err before p50 %.1f after p50 %.1f p95 %.1f max %.1f mm' % (
            label, freeze, acc, q(yaw_jump, .5), q(yaw_jump, .99), max(yaw_jump), q(yaw_after, .5), q(yaw_after, .95), max(yaw_after), q(pos_before, .5), q(pos_after, .5), q(pos_after, .95), max(pos_after)))
