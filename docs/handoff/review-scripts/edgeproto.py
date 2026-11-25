# Prototype of the edge-observation update math (signs, Jacobians, gating, benefit) before writing the contract.
import json, math, random, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import camcheck_lib as cc
import locproto as lp
f = json.load(open('config/field.json'))
# map edges with explicit gray-side normal. Yellow-block loops are ordered with yellow on the left -> gray normal = right = (d.y, -d.x)
EDGES = []
for k, x1, y1, x2, y2 in f['map_edges_mm']['value']:
    if k != 0: continue
    L = math.hypot(x2 - x1, y2 - y1); d = ((x2 - x1) / L, (y2 - y1) / L)
    EDGES.append(dict(kind=k, e1=(x1, y1), d=d, L=L, n=(d[1], -d[0])))
CAM, ARM, TH, H = lp.CAM, lp.ARM, lp.TH, lp.HGT
wrap = lp.wrap
def body(p, q):
    c, s = math.cos(p[2]), math.sin(p[2]); dx, dy = q[0] - p[0], q[1] - p[1]; return (c * dx + s * dy, -s * dx + c * dy)
def nav(p, b):
    c, s = math.cos(p[2]), math.sin(p[2]); return (p[0] + c * b[0] - s * b[1], p[1] + s * b[0] + c * b[1])
def vis_px(b):
    if abs(b[0]) <= 150 and abs(b[1]) <= 157.5: return None
    uv = cc.b2p(CAM, ARM, TH, H, b[0], b[1], 0)
    if uv is None or not (4 <= uv[0] <= 635 and 4 <= uv[1] <= 355): return None
    return uv
def synth_edges(true, noise_px=0.0, rng=None, max_n=2, min_len=120.0):
    out = []
    for e in EDGES:
        run = best = None; step = 5.0; n = int(e['L'] / step)
        for i in range(n + 1):
            q = (e['e1'][0] + e['d'][0] * i * step, e['e1'][1] + e['d'][1] * i * step)
            uv = vis_px(body(true, q))
            if uv is not None:
                run = [i, i] if run is None else [run[0], i]
                if best is None or run[1] - run[0] > best[1] - best[0]: best = list(run)
            else: run = None
        if best is None or (best[1] - best[0]) * step < min_len: continue
        qa = (e['e1'][0] + e['d'][0] * best[0] * step, e['e1'][1] + e['d'][1] * best[0] * step)
        qb = (e['e1'][0] + e['d'][0] * best[1] * step, e['e1'][1] + e['d'][1] * best[1] * step)
        pa, pb = cc.b2p(CAM, ARM, TH, H, *body(true, qa), 0), cc.b2p(CAM, ARM, TH, H, *body(true, qb), 0)
        mid = ((qa[0] + qb[0]) / 2, (qa[1] + qb[1]) / 2); g = (mid[0] + 10 * e['n'][0], mid[1] + 10 * e['n'][1])
        pm, pg = cc.b2p(CAM, ARM, TH, H, *body(true, mid), 0), cc.b2p(CAM, ARM, TH, H, *body(true, g), 0)
        d = (pb[0] - pa[0], pb[1] - pa[1]); nimg = (d[1], -d[0])
        if nimg[0] * (pg[0] - pm[0]) + nimg[1] * (pg[1] - pm[1]) < 0: pa, pb = pb, pa      # image convention: gray on the n_img = (dv, -du) side
        if rng:
            dd = math.hypot(pb[0] - pa[0], pb[1] - pa[1]); nn = ((pb[1] - pa[1]) / dd, -(pb[0] - pa[0]) / dd)
            ea, eb = rng.gauss(0, noise_px), rng.gauss(0, noise_px)
            pa = (pa[0] + nn[0] * ea, pa[1] + nn[1] * ea); pb = (pb[0] + nn[0] * eb, pb[1] + nn[1] * eb)
        out.append(((best[1] - best[0]) * step, (0, round(pa[0] * 10), round(pa[1] * 10), round(pb[0] * 10), round(pb[1] * 10), 90)))
    out.sort(key=lambda t: -t[0]); return [o[1] for o in out[:max_n]]

CFG = dict(min_len=120.0, sigma_mm=5.0, sigma_rad=math.radians(0.5), gate_rad=math.radians(15), gate_mm=100.0, end_margin=40.0, chi2=9.21)
def jac(u, v):
    bp = [cc.p2b(CAM, ARM, TH, H, u + du, v + dv, 0) for du, dv in ((.5, 0), (-.5, 0), (0, .5), (0, -.5))]
    return [[bp[0][0] - bp[1][0], bp[2][0] - bp[3][0]], [bp[0][1] - bp[1][1], bp[2][1] - bp[3][1]]]
def edge_update(edge, p, P):
    k, U1, V1, U2, V2, sc = edge
    u1, v1, u2, v2 = U1 / 10, V1 / 10, U2 / 10, V2 / 10
    b1, b2 = cc.p2b(CAM, ARM, TH, H, u1, v1, 0), cc.p2b(CAM, ARM, TH, H, u2, v2, 0)
    if b1 is None or b2 is None: return 'PROJ', None, P
    ell = math.hypot(b2[0] - b1[0], b2[1] - b1[1])
    if ell < CFG['min_len']: return 'SHORT', None, P
    m = ((b1[0] + b2[0]) / 2, (b1[1] + b2[1]) / 2)
    if abs(m[0]) <= 150 and abs(m[1]) <= 157.5: return 'SHORT', None, P
    lens_xy = cc.lens(ARM, TH)
    if math.hypot(m[0] - lens_xy[0], m[1] - lens_xy[1]) > 480: return 'SHORT', None, P
    J = jac((u1 + u2) / 2, (v1 + v2) / 2); nimg = (v2 - v1, -(u2 - u1))
    g = (J[0][0] * nimg[0] + J[0][1] * nimg[1], J[1][0] * nimg[0] + J[1][1] * nimg[1])     # gray side on the ground
    d = ((b2[0] - b1[0]) / ell, (b2[1] - b1[1]) / ell); nobs = (-d[1], d[0])
    if nobs[0] * g[0] + nobs[1] * g[1] < 0: nobs = (-nobs[0], -nobs[1])
    a_obs = math.atan2(nobs[1], nobs[0])
    c, s = math.cos(p[2]), math.sin(p[2]); gm = (p[0] + c * m[0] - s * m[1], p[1] + s * m[0] + c * m[1])
    cands = []
    for e in EDGES:
        if e['kind'] != k: continue
        nu_a = wrap(a_obs - (math.atan2(e['n'][1], e['n'][0]) - p[2]))
        if abs(nu_a) > CFG['gate_rad']: continue
        along = (gm[0] - e['e1'][0]) * e['d'][0] + (gm[1] - e['e1'][1]) * e['d'][1]
        if along < -CFG['end_margin'] or along > e['L'] + CFG['end_margin']: continue
        hd = e['n'][0] * (gm[0] - e['e1'][0]) + e['n'][1] * (gm[1] - e['e1'][1])
        if abs(hd) > CFG['gate_mm']: continue
        cands.append((e, -hd, nu_a))
    if not cands: return 'NO_CAND', None, P
    if len(cands) > 1: return 'AMBIG', None, P
    e, nu_d, nu_a = cands[0]
    rm = (-s * m[0] - c * m[1], c * m[0] - s * m[1])
    Hm = [[e['n'][0], e['n'][1], e['n'][0] * rm[0] + e['n'][1] * rm[1]], [0.0, 0.0, -1.0]]
    R = [[CFG['sigma_mm'] ** 2, 0.0], [0.0, 2 * CFG['sigma_mm'] ** 2 / ell ** 2 + CFG['sigma_rad'] ** 2]]
    S = lp.mm(lp.mm(Hm, P), lp.tr(Hm)); S = [[S[i][j] + R[i][j] for j in range(2)] for i in range(2)]; Si = lp.inv2(S)
    nu = (nu_d, nu_a); d2 = sum(nu[i] * Si[i][j] * nu[j] for i in range(2) for j in range(2))
    if d2 > CFG['chi2']: return 'GATE', None, P
    K = lp.mm(lp.mm(P, lp.tr(Hm)), Si); delta = lp.mv(K, nu)
    I3 = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    IKH = [[I3[i][j] - sum(K[i][q] * Hm[q][j] for q in range(2)) for j in range(3)] for i in range(3)]
    Pn = lp.mm(lp.mm(IKH, P), lp.tr(IKH)); KR = lp.mm(lp.mm(K, R), lp.tr(K)); Pn = [[Pn[i][j] + KR[i][j] for j in range(3)] for i in range(3)]
    return 'ACCEPTED', (delta, e), Pn

if __name__ == '__main__':
    # numeric check of H_d: h_d(x) = n.(t + R(psi) m - e1)
    e = EDGES[1]; t, psi, m = (1100.0, 700.0), 0.35, (300.0, -120.0)
    def hd(t, psi):
        c, s = math.cos(psi), math.sin(psi); return e['n'][0] * (t[0] + c * m[0] - s * m[1] - e['e1'][0]) + e['n'][1] * (t[1] + s * m[0] + c * m[1] - e['e1'][1])
    c, s = math.cos(psi), math.sin(psi); rm = (-s * m[0] - c * m[1], c * m[0] - s * m[1])
    ana = (e['n'][0], e['n'][1], e['n'][0] * rm[0] + e['n'][1] * rm[1]); eps = 1e-5; h0 = hd(t, psi)
    num = ((hd((t[0] + eps, t[1]), psi) - h0) / eps, (hd((t[0], t[1] + eps), psi) - h0) / eps, (hd(t, psi + eps) - h0) / eps)
    print('H_d analytic', [round(x, 4) for x in ana], 'numeric', [round(x, 4) for x in num])
    rng = random.Random(3); stats = {}; n = 0; lat_b = []; lat_a = []; yaw_b = []; yaw_a = []; along_b = []; along_a = []; wrong = 0
    P0 = [[20.0 ** 2, 0, 0], [0, 20.0 ** 2, 0], [0, 0, math.radians(2) ** 2]]
    seen_frames = 0; total = 0
    while n < 4000:
        true = (rng.uniform(250, 2150), rng.uniform(250, 2150), math.radians(rng.choice((0, 90, 180, -90)) + rng.uniform(-3, 3)))
        total += 1
        edges = synth_edges(true, noise_px=1.5, rng=rng)
        if not edges: continue
        seen_frames += 1
        prior = (true[0] + rng.gauss(0, 20), true[1] + rng.gauss(0, 20), true[2] + rng.gauss(0, math.radians(2)))
        for ed in edges[:1]:
            n += 1
            st, res, Pn = edge_update(ed, prior, P0)
            stats[st] = stats.get(st, 0) + 1
            if st == 'ACCEPTED':
                delta, e = res; post = lp.apply(prior, delta, prior)
                # error along the edge normal (observable) and along the edge (unobservable)
                eb = (prior[0] - true[0], prior[1] - true[1]); ea = (post[0] - true[0], post[1] - true[1])
                lat_b.append(abs(eb[0] * e['n'][0] + eb[1] * e['n'][1])); lat_a.append(abs(ea[0] * e['n'][0] + ea[1] * e['n'][1]))
                along_b.append(abs(eb[0] * e['d'][0] + eb[1] * e['d'][1])); along_a.append(abs(ea[0] * e['d'][0] + ea[1] * e['d'][1]))
                yaw_b.append(abs(wrap(prior[2] - true[2]))); yaw_a.append(abs(wrap(post[2] - true[2])))
                if lat_a[-1] > lat_b[-1] + 25: wrong += 1
    q = lambda v, p: sorted(v)[int(p * (len(v) - 1))]
    print('poses tried', total, 'with >=1 synthesized edge', seen_frames, '(%.0f%%)' % (100 * seen_frames / total))
    print('edge updates', n, stats, 'accepted but lateral error grew by >25 mm:', wrong)
    print('normal-direction error mm before median %.1f p95 %.1f | after median %.1f p95 %.1f' % (q(lat_b, .5), q(lat_b, .95), q(lat_a, .5), q(lat_a, .95)))
    print('along-edge error mm    before median %.1f p95 %.1f | after median %.1f p95 %.1f' % (q(along_b, .5), q(along_b, .95), q(along_a, .5), q(along_a, .95)))
    print('yaw error deg          before median %.2f p95 %.2f | after median %.2f p95 %.2f' % tuple(math.degrees(x) for x in (q(yaw_b, .5), q(yaw_b, .95), q(yaw_a, .5), q(yaw_a, .95))))
