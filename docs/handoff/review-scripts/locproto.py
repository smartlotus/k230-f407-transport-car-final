# Prototype of the localizer-update contract math (steps 2-6) to check signs and formulas before handing off.
import json, math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import camcheck_lib as cc
f = json.load(open('config/field.json'))
LM = [(int(k), float(x), float(y)) for k, x, y in f['landmarks_mm']['value']]
CAM = dict(fx=328, fy=328, cx=319.5, cy=179.5, k1=0, k2=0, mount=[1, 0, 0, 0, -1, 0, 0, 0, -1])
ARM = dict(px=79.05, py=33, r=180, e=0); TH = math.radians(-90); HGT = 400
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
def R(a): c, s = math.cos(a), math.sin(a); return ((c, -s), (s, c))
def mv(M, v): return tuple(sum(M[i][j] * v[j] for j in range(len(v))) for i in range(len(M)))
def mm(A, B): return [[sum(A[i][k] * B[k][j] for k in range(len(B))) for j in range(len(B[0]))] for i in range(len(A))]
def tr(A): return [list(r) for r in zip(*A)]
def inv2(S):
    d = S[0][0] * S[1][1] - S[0][1] * S[1][0]; return [[S[1][1] / d, -S[0][1] / d], [-S[1][0] / d, S[0][0] / d]]
def inv3(m):
    a, b, c = m[0]; d, e, f_ = m[1]; g, h, i = m[2]
    A = e * i - f_ * h; B = -(d * i - f_ * g); C = d * h - e * g
    det = a * A + b * B + c * C
    return [[A / det, (c * h - b * i) / det, (b * f_ - c * e) / det], [B / det, (a * i - c * g) / det, (c * d - a * f_) / det], [C / det, (b * g - a * h) / det, (a * e - b * d) / det]]
def Hmat(t, psi, L):
    c, s = math.cos(psi), math.sin(psi); dx, dy = L[0] - t[0], L[1] - t[1]
    z = (c * dx + s * dy, -s * dx + c * dy)
    return z, [[-c, -s, z[1]], [s, -c, -z[0]]]

def observe(true_pose, kinds=(0, 2), noise_px=0.0, rng=None):
    x, y, psi = true_pose; out = []
    for k, lx, ly in LM:
        if k not in kinds: continue
        z, _ = Hmat((x, y), psi, (lx, ly))
        if abs(z[0]) <= 150 and abs(z[1]) <= 157.5: continue
        uv = cc.b2p(CAM, ARM, TH, HGT, z[0], z[1], 0)
        if uv is None or not (4 <= uv[0] <= 635 and 4 <= uv[1] <= 355): continue
        if rng: uv = (uv[0] + rng.gauss(0, noise_px), uv[1] + rng.gauss(0, noise_px))
        out.append((k, round(uv[0] * 10), round(uv[1] * 10), 90))
    return out

def update(points, p, P, reloc=False, cfg=None, cfg_over=None):
    c = dict(sigma_px=2.0, sigma_model=4.0, cand_max=380, assoc=13.82, base=85, pair_res=35, inl=28, cpm=0.12, cpr=28, amb_cost=12, amb_mm=85, amb_rad=0.18,
             gmm=220, grad=0.33, pose_chi2=11.34, point_chi2=9.21)
    if reloc: c.update(gmm=500, grad=0.70)
    if cfg_over: c.update(cfg_over)
    t = (p[0], p[1]); psi = p[2]
    pts = []; usable = []
    for k, U, V, sc in points[:12]:
        u, v = U / 10, V / 10
        if len(usable) == 8: break
        if k not in (0, 2) or sc < 40: continue
        b = cc.p2b(CAM, ARM, TH, HGT, u, v, 0)
        if b is None: continue
        bp = [cc.p2b(CAM, ARM, TH, HGT, u + du, v + dv, 0) for du, dv in ((.5, 0), (-.5, 0), (0, .5), (0, -.5))]
        if any(q is None for q in bp): continue
        if abs(b[0]) <= 150 and abs(b[1]) <= 157.5: continue
        lens_xy = cc.lens(ARM, TH)
        if math.hypot(b[0] - lens_xy[0], b[1] - lens_xy[1]) > 480: continue
        usable.append(1)
        J = [[bp[0][0] - bp[1][0], bp[2][0] - bp[3][0]], [bp[0][1] - bp[1][1], bp[2][1] - bp[3][1]]]
        JJ = mm(J, tr(J)); Rb = [[c['sigma_px'] ** 2 * JJ[i][j] + (c['sigma_model'] ** 2 if i == j else 0) for j in range(2)] for i in range(2)]
        cands = []
        for idx, (lk, lx, ly) in enumerate(LM):
            if lk != k: continue
            z, H = Hmat(t, psi, (lx, ly)); nu = (b[0] - z[0], b[1] - z[1])
            if math.hypot(*nu) > c['cand_max']: continue
            S = mm(mm(H, P), tr(H)); S = [[S[i][j] + Rb[i][j] for j in range(2)] for i in range(2)]
            Si = inv2(S); d2 = sum(nu[i] * Si[i][j] * nu[j] for i in range(2) for j in range(2))
            if d2 <= c['assoc']: cands.append((d2, idx, nu, H, S))
        cands.sort(key=lambda e: (e[0], e[1]))
        if cands: pts.append((b, Rb, cands[:4]))
    if not usable: return 'NO_POINTS', p, P, None
    if not pts: return 'NO_CANDIDATES', p, P, None
    I3 = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    if len(pts) == 1:
        b, Rb, cands = pts[0]
        if reloc: return 'RELOC_NEEDS_PAIR', p, P, None
        if len(cands) > 1: return 'AMBIGUOUS', p, P, None
        d2, idx, nu, H, S = cands[0]
        if d2 > c['point_chi2']: return 'GATE', p, P, None
        K = mm(mm(P, tr(H)), inv2(S)); delta = mv(K, nu)
        IKH = [[I3[i][j] - sum(K[i][k] * H[k][j] for k in range(2)) for j in range(3)] for i in range(3)]
        Pn = mm(mm(IKH, P), tr(IKH)); KR = mm(mm(K, Rb), tr(K)); Pn = [[Pn[i][j] + KR[i][j] for j in range(3)] for i in range(3)]
        return 'ACCEPTED_POINT', delta, Pn, None
    hyps = []
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            bi, bj = pts[i][0], pts[j][0]; base = math.hypot(bj[0] - bi[0], bj[1] - bi[1])
            if base < c['base']: continue
            head = math.atan2(bj[1] - bi[1], bj[0] - bi[0])
            for ca in pts[i][2]:
                for cb in pts[j][2]:
                    a, bidx = ca[1], cb[1]
                    if a == bidx: continue
                    La, Lb = LM[a][1:], LM[bidx][1:]; w = (Lb[0] - La[0], Lb[1] - La[1])
                    if abs(math.hypot(*w) - base) > c['pair_res']: continue
                    ph = wrap(math.atan2(w[1], w[0]) - head); dpsi = abs(wrap(ph - psi))
                    if dpsi > c['grad']: continue
                    rb = mv(R(ph), (bi[0] + bj[0], bi[1] + bj[1])); th = (0.5 * (La[0] + Lb[0] - rb[0]), 0.5 * (La[1] + Lb[1] - rb[1]))
                    shift = math.hypot(th[0] - t[0], th[1] - t[1])
                    if shift > c['gmm']: continue
                    ms = []
                    for k, (bk, Rk, ck) in enumerate(pts):
                        g = mv(R(ph), bk); g = (th[0] + g[0], th[1] + g[1]); best = None
                        for cd in ck:
                            e = math.hypot(g[0] - LM[cd[1]][1], g[1] - LM[cd[1]][2])
                            if e <= c['inl'] and (best is None or e < best[0]): best = (e, k, cd[1])
                        if best: ms.append(best)
                    ms.sort(); used = set(); uniq = []
                    for e, k, l in ms:
                        if l not in used: used.add(l); uniq.append((e, k, l))
                    if len(uniq) < 2: continue
                    if not any(math.hypot(LM[x[2]][1] - LM[y[2]][1], LM[x[2]][2] - LM[y[2]][2]) >= c['base'] for x in uniq for y in uniq if x is not y): continue
                    err = sum(e for e, _, _ in uniq) / len(uniq)
                    hyps.append((len(uniq), err + c['cpm'] * shift + c['cpr'] * dpsi, th, ph, uniq))
    if not hyps: return 'NO_CONSENSUS', p, P, None
    best = None
    for h in hyps:
        if best is None or h[0] > best[0] or (h[0] == best[0] and h[1] < best[1]): best = h
    for h in hyps:
        if h[0] == best[0] and h[1] - best[1] <= c['amb_cost'] and (math.hypot(h[2][0] - best[2][0], h[2][1] - best[2][1]) > c['amb_mm'] or abs(wrap(h[3] - best[3])) > c['amb_rad']):
            return 'AMBIGUOUS', p, P, None
    uniq = best[4]; n = len(uniq)
    bb = [pts[k][0] for _, k, _ in uniq]; LL = [LM[l][1:] for _, _, l in uniq]
    bm = (sum(q[0] for q in bb) / n, sum(q[1] for q in bb) / n); Lm = (sum(q[0] for q in LL) / n, sum(q[1] for q in LL) / n)
    A = sum((b[0] - bm[0]) * (L[0] - Lm[0]) + (b[1] - bm[1]) * (L[1] - Lm[1]) for b, L in zip(bb, LL))
    B = sum((b[0] - bm[0]) * (L[1] - Lm[1]) - (b[1] - bm[1]) * (L[0] - Lm[0]) for b, L in zip(bb, LL))
    pz = math.atan2(B, A); rbm = mv(R(pz), bm); tz = (Lm[0] - rbm[0], Lm[1] - rbm[1])
    Lam = [[0.0] * 3 for _ in range(3)]
    for (_, k, l) in uniq:
        _, H = Hmat(tz, pz, LM[l][1:]); Ri = inv2(pts[k][1]); HtRi = mm(tr(H), Ri); add = mm(HtRi, H)
        Lam = [[Lam[i][j] + add[i][j] for j in range(3)] for i in range(3)]
    Rz = inv3(Lam)
    nu = (tz[0] - t[0], tz[1] - t[1], wrap(pz - psi)); S = [[P[i][j] + Rz[i][j] for j in range(3)] for i in range(3)]; Si = inv3(S)
    d2 = sum(nu[i] * Si[i][j] * nu[j] for i in range(3) for j in range(3))
    if d2 > c['pose_chi2']: return 'GATE', p, P, None
    K = mm(P, Si); delta = mv(K, nu)
    IK = [[I3[i][j] - K[i][j] for j in range(3)] for i in range(3)]
    Pn = mm(mm(IK, P), tr(IK)); KR = mm(mm(K, Rz), tr(K)); Pn = [[Pn[i][j] + KR[i][j] for j in range(3)] for i in range(3)]
    return 'ACCEPTED_POSE', delta, Pn, (tz, pz, d2, n)

def apply(p, delta, q):
    tp = (p[0] + delta[0], p[1] + delta[1]); r = mv(R(delta[2]), (q[0] - p[0], q[1] - p[1]))
    return (tp[0] + r[0], tp[1] + r[1], wrap(q[2] + delta[2]))

if __name__ == '__main__':
    # numeric check of H
    t, psi, L = (1000.0, 700.0), 0.4, (1398.75, 551.25); z0, H = Hmat(t, psi, L); eps = 1e-4
    num = []
    for d in ((eps, 0, 0), (0, eps, 0), (0, 0, eps)):
        z1, _ = Hmat((t[0] + d[0], t[1] + d[1]), psi + d[2], L); num.append(((z1[0] - z0[0]) / eps, (z1[1] - z0[1]) / eps))
    print('H analytic', [[round(x, 4) for x in r] for r in H]); print('H numeric ', [[round(num[j][i], 4) for j in range(3)] for i in range(2)])
    rng = random.Random(7); stats = {}; improved = worse = 0; errs_before = []; errs_after = []; yaw_b = []; yaw_a = []
    P0 = [[20.0 ** 2, 0, 0], [0, 20.0 ** 2, 0], [0, 0, math.radians(2) ** 2]]
    n_scenes = 0
    while n_scenes < 4000:
        true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-3, 3)))
        obs = observe(true, noise_px=1.0, rng=rng)
        if not obs: continue
        n_scenes += 1
        prior = (true[0] + rng.gauss(0, 20), true[1] + rng.gauss(0, 20), true[2] + rng.gauss(0, math.radians(2)))
        st, delta, Pn, meas = update(obs, prior, P0)
        stats[st] = stats.get(st, 0) + 1
        if st.startswith('ACCEPTED'):
            post = apply(prior, delta, prior)
            eb = math.hypot(prior[0] - true[0], prior[1] - true[1]); ea = math.hypot(post[0] - true[0], post[1] - true[1])
            errs_before.append(eb); errs_after.append(ea); yaw_b.append(abs(wrap(prior[2] - true[2]))); yaw_a.append(abs(wrap(post[2] - true[2])))
            if st == 'ACCEPTED_POSE': stats['pose_err_mm_max'] = max(stats.get('pose_err_mm_max', 0), math.hypot(meas[0][0] - true[0], meas[0][1] - true[1]))
    q = lambda v, p: sorted(v)[int(p * (len(v) - 1))]
    print('scenes', n_scenes, stats)
    print('pos err mm  before median %.1f p95 %.1f | after median %.1f p95 %.1f max %.1f' % (q(errs_before, .5), q(errs_before, .95), q(errs_after, .5), q(errs_after, .95), max(errs_after)))
    print('yaw err deg before median %.2f p95 %.2f | after median %.2f p95 %.2f max %.2f' % tuple(math.degrees(x) for x in (q(yaw_b, .5), q(yaw_b, .95), q(yaw_a, .5), q(yaw_a, .95), max(yaw_a))))
    # correction composition check: a later pose keeps its relative motion to the corrected past pose
    p = (1000.0, 500.0, 0.3); qn = (1100.0, 520.0, 0.5); d = (5.0, -3.0, 0.02)
    p2 = apply(p, d, p); q2 = apply(p, d, qn)
    rel = lambda a, b: (mv(R(-a[2]), (b[0] - a[0], b[1] - a[1])), wrap(b[2] - a[2]))
    print('relative motion before', rel(p, qn), 'after', rel(p2, q2))
    # relocalisation: large prior error, inflated P
    rng = random.Random(11); st2 = {}; ok = bad = 0
    Pr = [[150.0 ** 2, 0, 0], [0, 150.0 ** 2, 0], [0, 0, math.radians(15) ** 2]]
    for _ in range(3000):
        true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-3, 3)))
        obs = observe(true, noise_px=1.0, rng=rng)
        if len(obs) < 2: continue
        prior = (true[0] + rng.uniform(-120, 120), true[1] + rng.uniform(-120, 120), true[2] + math.radians(rng.uniform(-10, 10)))
        st, delta, Pn, meas = update(obs, prior, Pr, reloc=True)
        st2[st] = st2.get(st, 0) + 1
        if st == 'ACCEPTED_POSE':
            post = apply(prior, delta, prior); e = math.hypot(post[0] - true[0], post[1] - true[1])
            if e < 15: ok += 1
            else: bad += 1
    print('reloc', st2, 'accepted within 15 mm:', ok, 'accepted but wrong:', bad)
