"""Python reference for the visual localizer update (docs/contracts/localizer-update.md).

Independent implementation, double precision, standard library only.
Pure functions: the caller supplies the K-frame point table, the frame-time
prior pose, the covariance P, the config and the camera; the result carries
the status, the applied delta, the new P and the matches. `apply_delta`
implements contract step 6 on a pose sequence.
"""
import math

from . import camera as camref

MAX_POINTS = 8
MAX_CANDIDATES = 4

# Status codes, same order as LocUpdateStatus in loc_update.h.
(ACCEPTED_POSE, ACCEPTED_POINT, STALE, NO_HISTORY, CAMERA_STATUS,
 NO_POINTS, NO_CANDIDATES, RELOC_NEEDS_PAIR, NO_CONSENSUS,
 AMBIGUOUS, GATE, PENDING) = range(12)
STATUS_NAMES = {
    ACCEPTED_POSE: "ACCEPTED_POSE", ACCEPTED_POINT: "ACCEPTED_POINT",
    STALE: "STALE", NO_HISTORY: "NO_HISTORY", CAMERA_STATUS: "CAMERA",
    NO_POINTS: "NO_POINTS", NO_CANDIDATES: "NO_CANDIDATES",
    RELOC_NEEDS_PAIR: "RELOC_NEEDS_PAIR", NO_CONSENSUS: "NO_CONSENSUS",
    AMBIGUOUS: "AMBIGUOUS", GATE: "GATE", PENDING: "PENDING",
}
VALID_REJECTIONS = (NO_CONSENSUS, AMBIGUOUS, GATE)


def wrap(a):
    return math.remainder(a, 2.0 * math.pi)


def _kind_enabled(cfg, kind):
    return kind in cfg["enabled_kinds"]


def _invert2(m, min_det=0.0):
    det = m[0] * m[3] - m[1] * m[2]
    if det <= min_det:
        return None
    return [m[3] / det, -m[1] / det, -m[2] / det, m[0] / det]


def _invert3(m):
    a = (m[0] * (m[4] * m[8] - m[5] * m[7])
         - m[1] * (m[3] * m[8] - m[5] * m[6])
         + m[2] * (m[3] * m[7] - m[4] * m[6]))
    if abs(a) <= 1e-12:
        return None
    return [
        (m[4] * m[8] - m[5] * m[7]) / a, (m[2] * m[7] - m[1] * m[8]) / a,
        (m[1] * m[5] - m[2] * m[4]) / a,
        (m[5] * m[6] - m[3] * m[8]) / a, (m[0] * m[8] - m[2] * m[6]) / a,
        (m[2] * m[3] - m[0] * m[5]) / a,
        (m[3] * m[7] - m[4] * m[6]) / a, (m[1] * m[6] - m[0] * m[7]) / a,
        (m[0] * m[4] - m[1] * m[3]) / a,
    ]


def _h_at(psi, zx, zy):
    c, s = math.cos(psi), math.sin(psi)
    return [-c, -s, zy, s, -c, -zx]


def _predict(p, lx, ly):
    dx, dy = lx - p[0], ly - p[1]
    c, s = math.cos(p[2]), math.sin(p[2])
    return (c * dx + s * dy, -s * dx + c * dy)


def _point_s(P, h, rb):
    hp = [[sum(h[r * 3 + m] * P[m][c] for m in range(3)) for c in range(3)]
          for r in range(2)]
    return [[sum(hp[r][m] * h[c * 3 + m] for m in range(3)) + rb[r * 2 + c]
             for c in range(2)] for r in range(2)]


def _candidate_add(pt, d2, lm):
    if (len(pt["cand"]) == MAX_CANDIDATES and
            (d2 > pt["cand"][-1][0] or
             (d2 == pt["cand"][-1][0] and lm >= pt["cand"][-1][1]))):
        return
    pt["cand"].append((d2, lm))
    pt["cand"].sort(key=lambda t: (t[0], t[1]))
    del pt["cand"][MAX_CANDIDATES:]


def _hyp_eval(cfg, pts, thx, thy, hpsi, shift, dpsi):
    """Match points to nearest inlier candidate; return (n, err, matches) or None."""
    cand = []
    c, s = math.cos(hpsi), math.sin(hpsi)
    for k, pt in enumerate(pts):
        gx = thx + c * pt["b"][0] - s * pt["b"][1]
        gy = thy + s * pt["b"][0] + c * pt["b"][1]
        best_e, best_l = cfg["inlier_mm"], None
        for d2, lm in pt["cand"]:
            L = cfg["landmarks"][lm]
            e = math.hypot(gx - L[0], gy - L[1])
            if e <= cfg["inlier_mm"] and (best_l is None or e < best_e):
                best_e, best_l = e, lm
        if best_l is not None:
            cand.append((best_e, k, best_l))
    cand.sort(key=lambda t: (t[0], t[1]))
    used, matches = set(), []
    for e, k, lm in cand:
        if lm in used:
            continue
        used.add(lm)
        matches.append((k, lm, e))
    if len(matches) < 2:
        return None
    spread = any(
        math.hypot(cfg["landmarks"][a[1]][0] - cfg["landmarks"][b[1]][0],
                   cfg["landmarks"][a[1]][1] - cfg["landmarks"][b[1]][1])
        >= cfg["baseline_mm"]
        for i, a in enumerate(matches) for b in matches[i + 1:])
    if not spread:
        return None
    err = sum(m[2] for m in matches) / len(matches)
    return len(matches), err, matches


def _enum_hyp(cfg, pts, prior, reloc, ref=None):
    """Contract step 4 enumeration. ref None -> return best dict or None;
    ref given -> return True when an ambiguous alternative exists."""
    g_mm = cfg["reloc_gate_mm"] if reloc else cfg["hyp_gate_mm"]
    g_rad = cfg["reloc_gate_rad"] if reloc else cfg["hyp_gate_rad"]
    best = None
    ambiguous = False
    order = 0
    npts = len(pts)
    for i in range(npts - 1):
        for j in range(i + 1, npts):
            pi, pj = pts[i], pts[j]
            base = math.hypot(pj["b"][0] - pi["b"][0], pj["b"][1] - pi["b"][1])
            if base < cfg["baseline_mm"]:
                continue
            head = math.atan2(pj["b"][1] - pi["b"][1], pj["b"][0] - pi["b"][0])
            for _, la in pi["cand"]:
                for _, lb in pj["cand"]:
                    order += 1
                    if la == lb:
                        continue
                    La, Lb = cfg["landmarks"][la], cfg["landmarks"][lb]
                    wx, wy = Lb[0] - La[0], Lb[1] - La[1]
                    if abs(math.hypot(wx, wy) - base) > cfg["pair_residual_mm"]:
                        continue
                    psi_h = wrap(math.atan2(wy, wx) - head)
                    dpsi = abs(wrap(psi_h - prior[2]))
                    if dpsi > g_rad:
                        continue
                    ch, sh = math.cos(psi_h), math.sin(psi_h)
                    sx, sy = pi["b"][0] + pj["b"][0], pi["b"][1] + pj["b"][1]
                    thx = 0.5 * (La[0] + Lb[0] - (ch * sx - sh * sy))
                    thy = 0.5 * (La[1] + Lb[1] - (sh * sx + ch * sy))
                    shift = math.hypot(thx - prior[0], thy - prior[1])
                    if shift > g_mm:
                        continue
                    ev = _hyp_eval(cfg, pts, thx, thy, psi_h, shift, dpsi)
                    if ev is None:
                        continue
                    n, err, matches = ev
                    cost = err + cfg["cost_per_mm"] * shift + cfg["cost_per_rad"] * dpsi
                    cur = {"tx": thx, "ty": thy, "psi": psi_h, "n": n, "err": err,
                           "cost": cost, "matches": matches, "order": order}
                    if ref is not None:
                        # M2-4c rule A: TRACK ignores the cost difference
                        # (periodic-alias hypotheses tie on n but differ in
                        # pose); RELOC keeps it.
                        if (cur["n"] == ref["n"]
                                and (not reloc
                                     or cur["cost"] - ref["cost"]
                                     <= cfg["ambiguity_cost"])
                                and (math.hypot(cur["tx"] - ref["tx"],
                                                cur["ty"] - ref["ty"]) > cfg["ambiguity_mm"]
                                     or abs(wrap(cur["psi"] - ref["psi"]))
                                     > cfg["ambiguity_rad"])):
                            ambiguous = True
                    elif (best is None or cur["n"] > best["n"]
                          or (cur["n"] == best["n"]
                              and (cur["cost"] < best["cost"]
                                   or (cur["cost"] == best["cost"]
                                       and cur["order"] < best["order"])))):
                        best = cur
    if ref is not None:
        return ambiguous
    return best


def _joseph(P, kh, gain, dim, rc):
    """P <- (I-KH)P(I-KH)' + K R K' then symmetrize.
    kh: flat 9 (3x3); gain: flat 3*dim; rc: flat dim*dim; P: nested 3x3."""
    ikh = [[(1.0 if r == c else 0.0) - kh[r * 3 + c] for c in range(3)]
           for r in range(3)]
    tmp = [[sum(ikh[r][k] * P[k][c] for k in range(3)) for c in range(3)]
           for r in range(3)]
    out = [[sum(tmp[r][k] * ikh[c][k] for k in range(3)) for c in range(3)]
           for r in range(3)]
    for r in range(3):
        for c in range(3):
            out[r][c] += sum(gain[r * dim + k] * rc[k * dim + m] * gain[c * dim + m]
                             for k in range(dim) for m in range(dim))
    for r in range(3):
        for c in range(r + 1, 3):
            v = 0.5 * (out[r][c] + out[c][r])
            out[r][c] = out[c][r] = v
    return out


def update(frame, prior, P, cfg, model, arm, view, now_ms, reloc,
           history=None, pending=None):
    """One K frame. frame: dict(received_ms, age_ms, points=[(kind,score,u,v)]).
    prior: (x, y, yaw) at frame time; P: 3x3 covariance (list of rows).
    history: optional list of poses the correction applies to (contract step 6);
    when given, poses are (x, y, yaw) tuples mutated in place is NOT done —
    returns new list. pending: contract 4.2 single-point confirm state —
    None or {"d": (dx, dy, dyaw), "tf": frame_time}; res["pending"] carries
    the state for the next frame (None = cleared). Returns dict(status,
    delta, P, matches, landmark, d2, usable, candidates, measured, pending)."""
    res = {"status": CAMERA_STATUS, "delta": (0.0, 0.0, 0.0), "P": P,
           "matches": [], "landmark": [], "d2": 0.0, "usable": 0,
           "candidates": 0, "measured": None, "pending": pending}
    if not camref.valid(model):
        return res
    t_f = (frame["received_ms"] - frame["age_ms"] - cfg["latency_ms"]) & 0xFFFFFFFF
    if (now_ms - t_f) & 0xFFFFFFFF > cfg["max_delay_ms"]:
        res["status"] = STALE
        return res
    # prior pose is supplied by the caller (Loc_PoseAt equivalent); when the
    # caller passes history=None it means "no history" -> NO_HISTORY.
    if prior is None:
        res["status"] = NO_HISTORY
        return res
    if history is None:
        history = []

    # Step 1: project and filter.
    pts = []
    lens = camref.lens_body(arm, view)
    s2 = cfg["sigma_px"] ** 2
    m2 = cfg["sigma_model_mm"] ** 2
    for kind, score, u_t, v_t in frame["points"][:MAX_POINTS * 4]:
        if len(pts) >= MAX_POINTS:
            break
        if not _kind_enabled(cfg, kind) or score < cfg["min_score"]:
            continue
        j = camref.pixel_to_body_jac(model, arm, view, u_t / 10.0, v_t / 10.0, 0.0)
        if j is None:
            continue
        bx, by, jxu, jxv, jyu, jyv = j
        if abs(bx) <= cfg["occlude_half_x_mm"] and abs(by) <= cfg["occlude_half_y_mm"]:
            continue
        if math.hypot(bx - lens[0], by - lens[1]) > cfg["trusted_radius_mm"]:
            continue
        rb = [s2 * (jxu * jxu + jxv * jxv) + m2,
              s2 * (jxu * jyu + jxv * jyv),
              s2 * (jxu * jyu + jxv * jyv),
              s2 * (jyu * jyu + jyv * jyv) + m2]
        pts.append({"b": (bx, by), "rb": rb, "kind": kind, "cand": []})
    res["usable"] = len(pts)
    if not pts:
        res["status"] = NO_POINTS
        return res

    # Step 2: candidates.
    for pt in pts:
        for li, L in enumerate(cfg["landmarks"]):
            if L[2] != pt["kind"]:
                continue
            z = _predict(prior, L[0], L[1])
            nux, nuy = pt["b"][0] - z[0], pt["b"][1] - z[1]
            if math.hypot(nux, nuy) > cfg["cand_max_mm"]:
                continue
            h = _h_at(prior[2], z[0], z[1])
            s = _point_s(P, h, pt["rb"])
            sinv = _invert2([s[0][0], s[0][1], s[1][0], s[1][1]], 1e-9)
            if sinv is None:
                continue
            d2 = nux * (sinv[0] * nux + sinv[1] * nuy) + nuy * (sinv[2] * nux + sinv[3] * nuy)
            if d2 <= cfg["assoc_chi2"]:
                _candidate_add(pt, d2, li)
        if pt["cand"]:
            lm = pt["cand"][0][1]
            L = cfg["landmarks"][lm]
            z = _predict(prior, L[0], L[1])
            pt["h"] = _h_at(prior[2], z[0], z[1])
            pt["nu"] = (pt["b"][0] - z[0], pt["b"][1] - z[1])
            s = _point_s(P, pt["h"], pt["rb"])
            sinv = _invert2([s[0][0], s[0][1], s[1][0], s[1][1]], 1e-9)
            pt["s_inv"] = sinv if sinv is not None else [0.0] * 4
    pts = [pt for pt in pts if pt["cand"]]
    res["candidates"] = len(pts)
    if not pts:
        res["status"] = NO_CANDIDATES
        return res

    # Step 3: single candidate point.
    if len(pts) == 1:
        pt = pts[0]
        if reloc:
            res["status"] = RELOC_NEEDS_PAIR
            return res
        if len(pt["cand"]) > 1:
            res["status"] = AMBIGUOUS
            return res
        if pt["cand"][0][0] > cfg["point_chi2"]:
            res["status"] = GATE
            return res
        h = pt["h"]
        # K = P H' S^-1 : pht is P H' (3x2); multiply by S^-1 (2x2).
        pht = [[sum(P[r][m] * h[c * 3 + m] for m in range(3)) for c in range(2)]
               for r in range(3)]
        si = pt["s_inv"]
        k = [[pht[r][0] * si[0 * 2 + c] + pht[r][1] * si[1 * 2 + c]
              for c in range(2)] for r in range(3)]
        delta = [k[r][0] * pt["nu"][0] + k[r][1] * pt["nu"][1] for r in range(3)]
        # M2-4c rule B (contract 4.2): a single-point correction beyond
        # point_confirm_* applies only when a second frame within
        # point_confirm_ms gives an agreeing delta; otherwise it is stored
        # as pending and the frame counts as not applied.
        needs_confirm = (math.hypot(delta[0], delta[1])
                         > cfg["point_confirm_mm"]
                         or abs(delta[2]) > cfg["point_confirm_rad"])
        if needs_confirm:
            confirm = (pending is not None
                       and (t_f - pending["tf"]) & 0xFFFFFFFF
                       <= cfg["point_confirm_ms"]
                       and math.hypot(delta[0] - pending["d"][0],
                                      delta[1] - pending["d"][1])
                       <= cfg["point_confirm_mm"]
                       and abs(wrap(delta[2] - pending["d"][2]))
                       <= cfg["point_confirm_rad"])
            if not confirm:
                res.update(status=PENDING, matches=[pt["cand"][0][1]],
                           landmark=[pt["cand"][0][1]],
                           d2=pt["cand"][0][0],
                           pending={"d": tuple(delta), "tf": t_f})
                return res
        kh = [k[r][0] * h[0 * 3 + c] + k[r][1] * h[1 * 3 + c]
              for r in range(3) for c in range(3)]
        kf = [k[r][c] for r in range(3) for c in range(2)]
        new_p = _joseph(P, kh, kf, 2, pt["rb"])
        res.update(status=ACCEPTED_POINT, delta=tuple(delta), P=new_p,
                   matches=[pt["cand"][0][1]], landmark=[pt["cand"][0][1]],
                   d2=pt["cand"][0][0])
        _apply(res, prior, history)
        return res

    # Step 4: hypotheses.
    best = _enum_hyp(cfg, pts, prior, reloc)
    if best is None:
        res["status"] = NO_CONSENSUS
        return res
    if _enum_hyp(cfg, pts, prior, reloc, ref=best):
        res["status"] = AMBIGUOUS
        return res

    # Step 5: LS pose measurement.
    n = best["n"]
    matches = best["matches"]
    bx = sum(pts[k]["b"][0] for k, _, _ in matches) / n
    by = sum(pts[k]["b"][1] for k, _, _ in matches) / n
    lx = sum(cfg["landmarks"][lm][0] for _, lm, _ in matches) / n
    ly = sum(cfg["landmarks"][lm][1] for _, lm, _ in matches) / n
    A = B = 0.0
    for k, lm, _ in matches:
        dbx, dby = pts[k]["b"][0] - bx, pts[k]["b"][1] - by
        dlx, dly = cfg["landmarks"][lm][0] - lx, cfg["landmarks"][lm][1] - ly
        A += dbx * dlx + dby * dly
        B += dbx * dly - dby * dlx
    psi_z = math.atan2(B, A)
    cz, sz = math.cos(psi_z), math.sin(psi_z)
    tzx = lx - (cz * bx - sz * by)
    tzy = ly - (sz * bx + cz * by)
    lam = [[0.0] * 3 for _ in range(3)]
    for k, lm, _ in matches:
        pt = pts[k]
        L = cfg["landmarks"][lm]
        z = _predict((tzx, tzy, psi_z), L[0], L[1])
        h = _h_at(psi_z, z[0], z[1])
        rb = pt["rb"]
        ri = _invert2(rb, 1e-9)
        if ri is None:
            continue
        w = [[ri[r * 2 + 0] * h[0 * 3 + c] + ri[r * 2 + 1] * h[1 * 3 + c]
              for c in range(3)] for r in range(2)]
        for r in range(3):
            for c in range(3):
                lam[r][c] += h[0 * 3 + r] * w[0][c] + h[1 * 3 + r] * w[1][c]
    rz = _invert3([lam[r][c] for r in range(3) for c in range(3)])
    if rz is None:
        res["status"] = NO_CONSENSUS
        return res
    rz = [rz[r * 3 + c] for r in range(3) for c in range(3)]
    nuv = [tzx - prior[0], tzy - prior[1], wrap(psi_z - prior[2])]
    s3 = [[P[r][c] + rz[r * 3 + c] for c in range(3)] for r in range(3)]
    sinv3 = _invert3([s3[r][c] for r in range(3) for c in range(3)])
    if sinv3 is None:
        res["status"] = GATE
        return res
    d2 = sum(nuv[r] * sinv3[r * 3 + c] * nuv[c]
             for r in range(3) for c in range(3))
    res["d2"] = d2
    if d2 > cfg["pose_chi2"]:
        res["status"] = GATE
        return res
    kg = [[sum(P[r][m] * sinv3[m * 3 + c] for m in range(3)) for c in range(3)]
          for r in range(3)]
    delta = [sum(kg[r][c] * nuv[c] for c in range(3)) for r in range(3)]
    kgf = [kg[r][c] for r in range(3) for c in range(3)]
    new_p = _joseph(P, kgf, kgf, 3, rz)
    res.update(status=ACCEPTED_POSE, delta=tuple(delta), P=new_p,
               matches=[lm for _, lm, _ in matches],
               landmark=[lm for _, lm, _ in matches], d2=d2,
               measured=(tzx, tzy, psi_z))
    _apply(res, prior, history)
    return res


def _apply(res, prior, history):
    res["pending"] = None        # any applied point update clears pending
    dx, dy, dpsi = res["delta"]
    c, s = math.cos(dpsi), math.sin(dpsi)
    ppx, ppy = prior[0] + dx, prior[1] + dy

    def fix(q):
        ox, oy = q[0] - prior[0], q[1] - prior[1]
        return (ppx + c * ox - s * oy, ppy + s * ox + c * oy,
                wrap(q[2] + dpsi))

    res["poses"] = [fix(q) for q in history]


def apply_delta(poses, prior, delta):
    """Contract step 6 on an explicit pose sequence: returns corrected poses.
    poses: list of (x, y, yaw); prior: frame-time pose the delta refers to."""
    dx, dy, dpsi = delta
    c, s = math.cos(dpsi), math.sin(dpsi)
    ppx, ppy = prior[0] + dx, prior[1] + dy
    out = []
    for q in poses:
        ox, oy = q[0] - prior[0], q[1] - prior[1]
        out.append((ppx + c * ox - s * oy, ppy + s * ox + c * oy,
                    wrap(q[2] + dpsi)))
    return out


def inflate(P, sigma_mm, sigma_rad):
    """Contract section 4: diagonal floor, off-diagonals cleared."""
    sx, sy = sigma_mm * sigma_mm, sigma_rad * sigma_rad
    return [[max(P[0][0], sx), 0.0, 0.0],
            [0.0, max(P[1][1], sx), 0.0],
            [0.0, 0.0, max(P[2][2], sy)]]


# ---------------- section 7: edge observations ----------------

(LOCE_ACCEPTED, LOCE_SKIPPED, LOCE_NO_CANDIDATE, LOCE_AMBIGUOUS,
 LOCE_GATE) = range(5)
LOCE_NAMES = {LOCE_ACCEPTED: "ACCEPTED", LOCE_SKIPPED: "SKIPPED",
              LOCE_NO_CANDIDATE: "NO_CANDIDATE", LOCE_AMBIGUOUS: "AMBIGUOUS",
              LOCE_GATE: "GATE"}


def _edge_kind_enabled(cfg, kind):
    return kind in cfg.get("enabled_edge_kinds", [])


def _edge_one(edge, prior, P, cfg, model, arm, view, lens):
    """Contract 7.3 E1-E6 for one K-frame edge.
    edge: (kind, score, u1, v1, u2, v2) with u,v in 0.1 px units.
    prior: (x, y, yaw) at frame time; P: 3x3 list of rows.
    Returns (status, map_edge_index, d2, delta, new_P)."""
    kind, score, u1t, v1t, u2t, v2t = edge
    if not _edge_kind_enabled(cfg, kind) or score < cfg["edge_min_score"]:
        return LOCE_SKIPPED, 255, 0.0, (0.0, 0.0, 0.0), P
    u1, v1, u2, v2 = u1t / 10.0, v1t / 10.0, u2t / 10.0, v2t / 10.0
    b1 = camref.pixel_to_body(model, arm, view, u1, v1, 0.0)
    b2 = camref.pixel_to_body(model, arm, view, u2, v2, 0.0)
    if b1 is None or b2 is None:
        return LOCE_SKIPPED, 255, 0.0, (0.0, 0.0, 0.0), P
    # E2
    ex, ey = b2[0] - b1[0], b2[1] - b1[1]
    ell = math.hypot(ex, ey)
    if ell < cfg["edge_min_len_mm"]:
        return LOCE_SKIPPED, 255, 0.0, (0.0, 0.0, 0.0), P
    mx, my = 0.5 * (b1[0] + b2[0]), 0.5 * (b1[1] + b2[1])
    if (abs(mx) <= cfg["occlude_half_x_mm"]
            and abs(my) <= cfg["occlude_half_y_mm"]):
        return LOCE_SKIPPED, 255, 0.0, (0.0, 0.0, 0.0), P
    if math.hypot(mx - lens[0], my - lens[1]) > cfg["trusted_radius_mm"]:
        return LOCE_SKIPPED, 255, 0.0, (0.0, 0.0, 0.0), P
    # E3: J at the midpoint pixel; n_img = (dv, -du) in px points to gray.
    j = camref.pixel_to_body_jac(model, arm, view,
                                 0.5 * (u1 + u2), 0.5 * (v1 + v2), 0.0)
    if j is None:
        return LOCE_SKIPPED, 255, 0.0, (0.0, 0.0, 0.0), P
    _, _, jxu, jxv, jyu, jyv = j
    ni_u, ni_v = v2 - v1, -(u2 - u1)
    gx = jxu * ni_u + jxv * ni_v
    gy = jyu * ni_u + jyv * ni_v
    dnx, dny = -ey / ell, ex / ell
    if dnx * gx + dny * gy < 0.0:
        dnx, dny = -dnx, -dny
    alpha_obs = math.atan2(dny, dnx)
    # E4: candidate map edges of the same kind.
    c, s = math.cos(prior[2]), math.sin(prior[2])
    gmx = prior[0] + c * mx - s * my
    gmy = prior[1] + s * mx + c * my
    cands = []
    for mi, me in enumerate(cfg["map_edges"]):
        mk, x1, y1, x2, y2 = me
        if mk != kind:
            continue
        mdx, mdy = x2 - x1, y2 - y1
        mL = math.hypot(mdx, mdy)
        if mL <= 0.0:
            continue
        dux, duy = mdx / mL, mdy / mL
        nmx, nmy = duy, -dux                     # n_N toward gray
        rx, ry = gmx - x1, gmy - y1
        along = rx * dux + ry * duy
        if (along < -cfg["edge_end_margin_mm"]
                or along > mL + cfg["edge_end_margin_mm"]):
            continue
        hd = rx * nmx + ry * nmy
        if abs(hd) > cfg["edge_gate_mm"]:
            continue
        alpha_map = wrap(math.atan2(nmy, nmx) - prior[2])
        nua = wrap(alpha_obs - alpha_map)
        if abs(nua) > cfg["edge_gate_rad"]:
            continue
        cands.append((mi, hd, nua, nmx, nmy))
    if not cands:
        return LOCE_NO_CANDIDATE, 255, 0.0, (0.0, 0.0, 0.0), P
    if len(cands) > 1:
        return LOCE_AMBIGUOUS, 255, 0.0, (0.0, 0.0, 0.0), P
    mi, hd, nua, nmx, nmy = cands[0]
    # E5: 2-DOF update, covariance algebra in double like the C side.
    rmx = -s * mx - c * my
    rmy = c * mx - s * my
    h = [float(nmx), float(nmy), float(nmx) * rmx + float(nmy) * rmy,
         0.0, 0.0, -1.0]
    nu = [-hd, nua]
    rd = cfg["edge_sigma_mm"]
    r00 = rd * rd
    r11 = (2.0 * rd * rd / (ell * ell)
           + cfg["edge_sigma_rad"] ** 2)
    Pd = [[float(v) for v in row] for row in P]
    ph = [[sum(Pd[r][cc] * h[j * 3 + cc] for cc in range(3)) for j in range(2)]
          for r in range(3)]
    S = [[sum(h[i * 3 + k] * ph[k][j] for k in range(3))
          + (r00 if i == j == 0 else r11 if i == j == 1 else 0.0)
          for j in range(2)] for i in range(2)]
    sinv = _invert2([S[0][0], S[0][1], S[1][0], S[1][1]], 1e-9)
    if sinv is None:
        return LOCE_GATE, 255, 0.0, (0.0, 0.0, 0.0), P
    d2 = nu[0] * (sinv[0] * nu[0] + sinv[1] * nu[1]) \
        + nu[1] * (sinv[2] * nu[0] + sinv[3] * nu[1])
    if d2 > cfg["edge_chi2"]:
        return LOCE_GATE, 255, d2, (0.0, 0.0, 0.0), P
    K = [[ph[r][0] * sinv[0 * 2 + j] + ph[r][1] * sinv[1 * 2 + j]
          for j in range(2)] for r in range(3)]
    delta = [K[r][0] * nu[0] + K[r][1] * nu[1] for r in range(3)]
    kh = [[K[r][0] * h[0 * 3 + c2] + K[r][1] * h[1 * 3 + c2]
           for c2 in range(3)] for r in range(3)]
    new_p = _joseph(P, [v for row in kh for v in row],
                    [v for row in K for v in row], 2,
                    [r00, 0.0, 0.0, r11])
    return LOCE_ACCEPTED, mi, d2, tuple(delta), new_p


def update_edges(edges, prior, P, cfg, model, arm, view, now_ms, reloc,
                 t_f=None):
    """Contract section 7 driver. edges: list of (kind,score,u1,v1,u2,v2)
    in 0.1 px units, max 2 used. prior: (x,y,yaw) at frame time; P: 3x3.
    Each accepted edge re-bases the next edge's prior on the corrected
    frame-time pose (contract: pose re-fetched per edge). Returns
    dict(count, status, map_edge, d2, delta, P)."""
    out = {"count": 0, "status": [LOCE_SKIPPED, LOCE_SKIPPED],
           "map_edge": [255, 255], "d2": [0.0, 0.0],
           "delta": (0.0, 0.0, 0.0), "P": P}
    if reloc or prior is None or not camref.valid(model) or not cfg.get("map_edges"):
        return out
    # Frame-time check mirrors the C driver (step 0); t_f passed by caller
    # when the frame dict is unavailable in this pure-function form.
    cur = prior
    cur_p = P
    n = min(len(edges), 2)
    out["count"] = n
    acc = [0.0, 0.0, 0.0]
    for i in range(n):
        st, mi, d2, delta, new_p = _edge_one(
            edges[i], cur, cur_p, cfg, model, arm, view,
            camref.lens_body(arm, view))
        out["status"][i] = st
        out["map_edge"][i] = mi
        out["d2"][i] = d2
        if st == LOCE_ACCEPTED:
            acc[0] += delta[0]
            acc[1] += delta[1]
            acc[2] += delta[2]
            # pose at t_f moves by the rigid delta (it IS the rotation centre)
            cur = (cur[0] + delta[0], cur[1] + delta[1],
                   wrap(cur[2] + delta[2]))
            cur_p = new_p
    out["delta"] = tuple(acc)
    out["P"] = cur_p
    return out
