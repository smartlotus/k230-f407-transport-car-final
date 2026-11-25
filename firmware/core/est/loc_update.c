#include "loc_update.h"
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846f
#define LOCU_MAX_LANDMARKS 64u

static float wrap(float a) { return remainderf(a, 2.0f * PI); }
static float norm2(float x, float y) { return hypotf(x, y); }

static bool kind_enabled(const LocUpdateConfig *cfg, uint8_t kind)
{
    for (uint8_t i = 0; i < cfg->enabled_kind_count; ++i)
        if (cfg->enabled_kinds[i] == kind) return true;
    return false;
}

static bool invert3(const double m[9], double inv[9])
{
    const double a = m[0] * (m[4] * m[8] - m[5] * m[7])
                  - m[1] * (m[3] * m[8] - m[5] * m[6])
                  + m[2] * (m[3] * m[7] - m[4] * m[6]);
    if (fabs(a) <= 1e-12) return false;
    inv[0] = (m[4] * m[8] - m[5] * m[7]) / a;
    inv[1] = (m[2] * m[7] - m[1] * m[8]) / a;
    inv[2] = (m[1] * m[5] - m[2] * m[4]) / a;
    inv[3] = (m[5] * m[6] - m[3] * m[8]) / a;
    inv[4] = (m[0] * m[8] - m[2] * m[6]) / a;
    inv[5] = (m[2] * m[3] - m[0] * m[5]) / a;
    inv[6] = (m[3] * m[7] - m[4] * m[6]) / a;
    inv[7] = (m[1] * m[6] - m[0] * m[7]) / a;
    inv[8] = (m[0] * m[4] - m[1] * m[3]) / a;
    return true;
}

typedef struct {
    float b[2];        /* body-frame ground point */
    float rb[4];       /* measurement covariance, row-major 2x2 */
    uint8_t kind;
    uint8_t ncand;
    float cand_d2[LOCU_MAX_CANDIDATES];
    uint16_t cand_lm[LOCU_MAX_CANDIDATES];
    /* filled during association, reused by hypothesis evaluation */
    float h[6];        /* H matrix 2x3 at the prior pose */
    float s_inv[4];    /* S inverse at the prior pose */
    float nu[2];
} LocPoint;

/* H rows: [-c, -s, z.y]; [s, -c, -z.x] with z the landmark in body frame. */
static void h_at(float psi, float zx, float zy, float h[6])
{
    const float c = cosf(psi), s = sinf(psi);
    h[0] = -c; h[1] = -s; h[2] = zy;
    h[3] = s;  h[4] = -c; h[5] = -zx;
}

/* Double-precision variant for the covariance-information accumulation in
 * step 5. psi_z arrives as float from the LS step; trig stays single
 * precision (F407 has no double FPU) and widens into the double algebra. */
static void h_at_d(float psi, double zx, double zy, double h[6])
{
    const float c = cosf(psi), s = sinf(psi);
    h[0] = -c; h[1] = -s; h[2] = zy;
    h[3] = s;  h[4] = -c; h[5] = -zx;
}

static void point_predict(const Pose2 *p, float lx, float ly, float z[2])
{
    const float dx = lx - p->x_mm, dy = ly - p->y_mm;
    const float c = cosf(p->yaw_rad), s = sinf(p->yaw_rad);
    z[0] = c * dx + s * dy;
    z[1] = -s * dx + c * dy;
}

/* S = H P H' + R_b for the 2x3 H. */
static void point_S(const Localizer *loc, const float h[6], const float rb[4],
                    float s[4])
{
    /* H P: rows of H dotted with columns of P. */
    float hp[6];
    for (int r = 0; r < 2; ++r) {
        for (int c = 0; c < 3; ++c) {
            hp[r * 3 + c] = h[r * 3 + 0] * loc->P[0][c]
                          + h[r * 3 + 1] * loc->P[1][c]
                          + h[r * 3 + 2] * loc->P[2][c];
        }
    }
    for (int r = 0; r < 2; ++r) {
        for (int c = 0; c < 2; ++c) {
            s[r * 2 + c] = hp[r * 3 + 0] * h[c * 3 + 0]
                         + hp[r * 3 + 1] * h[c * 3 + 1]
                         + hp[r * 3 + 2] * h[c * 3 + 2]
                         + rb[r * 2 + c];
        }
    }
}

static bool candidate_add(LocPoint *pt, float d2, uint16_t lm)
{
    /* Insert keeping (d2 asc, landmark index asc); cap at 4. */
    if (pt->ncand == LOCU_MAX_CANDIDATES &&
        (d2 > pt->cand_d2[LOCU_MAX_CANDIDATES - 1] ||
         (d2 == pt->cand_d2[LOCU_MAX_CANDIDATES - 1] && lm >= pt->cand_lm[LOCU_MAX_CANDIDATES - 1])))
        return false;
    uint8_t at = pt->ncand < LOCU_MAX_CANDIDATES ? pt->ncand++ : LOCU_MAX_CANDIDATES - 1;
    while (at > 0 && (d2 < pt->cand_d2[at - 1] ||
                      (d2 == pt->cand_d2[at - 1] && lm < pt->cand_lm[at - 1]))) {
        pt->cand_d2[at] = pt->cand_d2[at - 1];
        pt->cand_lm[at] = pt->cand_lm[at - 1];
        --at;
    }
    pt->cand_d2[at] = d2;
    pt->cand_lm[at] = lm;
    return true;
}

typedef struct {
    float tx, ty, psi;
    float shift, dpsi, cost, err;
    uint8_t n;
    uint8_t mk[LOCU_MAX_POINTS];   /* matched point table index */
    uint16_t ml[LOCU_MAX_POINTS];  /* matched landmark index */
    float me[LOCU_MAX_POINTS];     /* match residuals */
    uint32_t order;                /* enumeration order for tie-break */
} Hyp;

static float wrap_pi(float a)
{
    a = remainderf(a, 2.0f * PI);
    return a;
}

/* Evaluate one hypothesis: match every table point to its nearest inlier
 * candidate, resolve landmark conflicts by (e, k) order, cost it. */
static bool hyp_eval(const LocUpdateConfig *cfg, const LocPoint *pts, uint8_t npts,
                     float thx, float thy, float hpsi, float shift, float dpsi,
                     Hyp *out)
{
    /* Per point: nearest candidate landmark within inlier_mm. */
    float be[LOCU_MAX_POINTS];
    uint8_t bk[LOCU_MAX_POINTS], bl[LOCU_MAX_POINTS];
    uint8_t nm = 0;
    const float c = cosf(hpsi), s = sinf(hpsi);
    for (uint8_t k = 0; k < npts; ++k) {
        const float gx = thx + c * pts[k].b[0] - s * pts[k].b[1];
        const float gy = thy + s * pts[k].b[0] + c * pts[k].b[1];
        float best_e = cfg->inlier_mm;
        int best = -1;
        for (uint8_t j = 0; j < pts[k].ncand; ++j) {
            const LocLandmark *L = &cfg->landmarks[pts[k].cand_lm[j]];
            const float e = norm2(gx - L->x_mm, gy - L->y_mm);
            if (e <= cfg->inlier_mm && (best < 0 || e < best_e)) {
                best_e = e; best = (int)j;
            }
        }
        if (best >= 0) {
            be[nm] = best_e; bk[nm] = k; bl[nm] = pts[k].cand_lm[(uint8_t)best];
            ++nm;
        }
    }
    /* Order by (e, k); greedily claim landmarks. */
    for (uint8_t i = 1; i < nm; ++i) {
        const float e = be[i]; const uint8_t k = bk[i], l = bl[i];
        int j = (int)i - 1;
        while (j >= 0 && (be[j] > e || (be[j] == e && bk[j] > k))) {
            be[j + 1] = be[j]; bk[j + 1] = bk[j]; bl[j + 1] = bl[j]; --j;
        }
        be[j + 1] = e; bk[j + 1] = k; bl[j + 1] = l;
    }
    uint16_t used[LOCU_MAX_POINTS];
    uint8_t nu = 0;
    memset(out, 0, sizeof(*out));
    out->tx = thx; out->ty = thy; out->psi = hpsi;
    out->shift = shift; out->dpsi = dpsi;
    for (uint8_t i = 0; i < nm; ++i) {
        bool taken = false;
        for (uint8_t u = 0; u < nu; ++u) if (used[u] == bl[i]) { taken = true; break; }
        if (taken) continue;
        used[nu] = bl[i];
        out->mk[nu] = bk[i]; out->ml[nu] = bl[i]; out->me[nu] = be[i];
        ++nu;
    }
    if (nu < 2) return false;
    /* Need at least one matched-landmark pair >= baseline_mm apart. */
    bool spread = false;
    for (uint8_t i = 0; i < nu && !spread; ++i)
        for (uint8_t j = i + 1; j < nu; ++j) {
            const LocLandmark *a = &cfg->landmarks[out->ml[i]];
            const LocLandmark *b = &cfg->landmarks[out->ml[j]];
            if (norm2(a->x_mm - b->x_mm, a->y_mm - b->y_mm) >= cfg->baseline_mm) {
                spread = true; break;
            }
        }
    if (!spread) return false;
    float err = 0.0f;
    for (uint8_t i = 0; i < nu; ++i) err += out->me[i];
    out->n = nu;
    out->err = err / (float)nu;
    out->cost = out->err + cfg->cost_per_mm * shift + cfg->cost_per_rad * dpsi;
    return true;
}

/* Enumerate hypotheses in contract order. With ref == NULL track the best
 * (max n, min cost, earliest order). With ref set, only test whether any
 * valid hypothesis qualifies as an ambiguous alternative to *ref. */
static bool enum_hyp(const LocUpdateConfig *cfg, const LocPoint *pts, uint8_t npts,
                     const Pose2 *prior, bool reloc, Hyp *best, const Hyp *ref,
                     bool *ambiguous)
{
    const float g_mm = reloc ? cfg->reloc_gate_mm : cfg->hyp_gate_mm;
    const float g_rad = reloc ? cfg->reloc_gate_rad : cfg->hyp_gate_rad;
    Hyp cur;
    uint32_t order = 0;
    for (uint8_t i = 0; i < npts && i + 1 < npts; ++i) {
        for (uint8_t j = i + 1; j < npts; ++j) {
            const float base = norm2(pts[j].b[0] - pts[i].b[0], pts[j].b[1] - pts[i].b[1]);
            if (base < cfg->baseline_mm) continue;
            const float head = atan2f(pts[j].b[1] - pts[i].b[1], pts[j].b[0] - pts[i].b[0]);
            for (uint8_t ai = 0; ai < pts[i].ncand; ++ai) {
                for (uint8_t bi = 0; bi < pts[j].ncand; ++bi) {
                    const uint16_t la = pts[i].cand_lm[ai], lb = pts[j].cand_lm[bi];
                    ++order;
                    if (la == lb) continue;
                    const LocLandmark *La = &cfg->landmarks[la];
                    const LocLandmark *Lb = &cfg->landmarks[lb];
                    const float wx = Lb->x_mm - La->x_mm, wy = Lb->y_mm - La->y_mm;
                    const float wlen = norm2(wx, wy);
                    if (fabsf(wlen - base) > cfg->pair_residual_mm) continue;
                    const float psi_h = wrap_pi(atan2f(wy, wx) - head);
                    const float dpsi = fabsf(wrap_pi(psi_h - prior->yaw_rad));
                    if (dpsi > g_rad) continue;
                    const float ch = cosf(psi_h), sh = sinf(psi_h);
                    const float sx = pts[i].b[0] + pts[j].b[0];
                    const float sy = pts[i].b[1] + pts[j].b[1];
                    const float thx = 0.5f * (La->x_mm + Lb->x_mm - (ch * sx - sh * sy));
                    const float thy = 0.5f * (La->y_mm + Lb->y_mm - (sh * sx + ch * sy));
                    const float shift = norm2(thx - prior->x_mm, thy - prior->y_mm);
                    if (shift > g_mm) continue;
                    if (!hyp_eval(cfg, pts, npts, thx, thy, psi_h, shift, dpsi, &cur))
                        continue;
                    cur.order = order;
                    if (ref) {
                        /* M2-4c rule A: in TRACK the ambiguity check ignores
                         * the cost difference (periodic-alias hypotheses tie
                         * on n but differ in pose); RELOC keeps it. */
                        if (cur.n == ref->n &&
                            (!reloc || cur.cost - ref->cost <= cfg->ambiguity_cost) &&
                            (norm2(cur.tx - ref->tx, cur.ty - ref->ty) > cfg->ambiguity_mm ||
                             fabsf(wrap_pi(cur.psi - ref->psi)) > cfg->ambiguity_rad))
                            *ambiguous = true;
                    } else if (!best->n || cur.n > best->n ||
                               (cur.n == best->n && (cur.cost < best->cost ||
                                (cur.cost == best->cost && cur.order < best->order)))) {
                        *best = cur;
                    }
                }
            }
        }
    }
    return ref ? *ambiguous : best->n != 0;
}

static void sym3(float p[3][3])
{
    p[0][1] = p[1][0] = 0.5 * (p[0][1] + p[1][0]);
    p[0][2] = p[2][0] = 0.5 * (p[0][2] + p[2][0]);
    p[1][2] = p[2][1] = 0.5 * (p[1][2] + p[2][1]);
}

/* Joseph-form covariance update shared by the 2-DOF and 3-DOF cases.
 * gain: 3x2 (point) or 3x3 (pose); meas_cov: 2x2 or 3x3; h rows already folded
 * into `a` = K*H (3x3) — callers compute it. */
static void joseph(Localizer *loc, const double *kh, const double *gain,
                   int dim, const double *rc)
{
    /* P' = (I - KH) P (I - KH)' + K R K'. KH is 3x3 stored row-major in kh.
     * Accumulate in double: P shrinks by orders of magnitude here and f32
     * products of ~1e3 terms leave ~1e-3 relative error on the surviving
     * off-diagonals; the reference is f64. */
    double ikh[9], tmp[9], out[9];
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            ikh[r * 3 + c] = (r == c ? 1.0 : 0.0) - (double)kh[r * 3 + c];
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            double v = 0.0;
            for (int k = 0; k < 3; ++k) v += ikh[r * 3 + k] * loc->P[k][c];
            tmp[r * 3 + c] = v;
        }
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            double v = 0.0;
            for (int k = 0; k < 3; ++k) v += tmp[r * 3 + k] * ikh[c * 3 + k];
            out[r * 3 + c] = v;
        }
    /* K R K' : sum_k sum_m gain[r,k] rc[k,m] gain[c,m], one accumulator —
     * same operation order as the Python reference. */
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            double v = 0.0;
            for (int k = 0; k < dim; ++k)
                for (int m = 0; m < dim; ++m)
                    v += (double)gain[r * dim + k] * rc[k * dim + m] *
                         (double)gain[c * dim + m];
            out[r * 3 + c] += v;
        }
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) loc->P[r][c] = (double)out[r * 3 + c];
    sym3(loc->P);
}

/* Apply delta at frame time to current pose and whole history ring. */
static void apply_delta(Localizer *loc, const Pose2 *t_p, float dx, float dy, float dpsi)
{
    const float c = cosf(dpsi), s = sinf(dpsi);
    const float ppx = t_p->x_mm + dx, ppy = t_p->y_mm + dy;
    for (unsigned i = 0; i < loc->count; ++i) {
        Pose2 *q = &loc->history[i].pose;
        const float ox = q->x_mm - t_p->x_mm, oy = q->y_mm - t_p->y_mm;
        q->x_mm = ppx + c * ox - s * oy;
        q->y_mm = ppy + s * ox + c * oy;
        q->yaw_rad = wrap(q->yaw_rad + dpsi);
    }
    Pose2 *q = &loc->pose;
    const float ox = q->x_mm - t_p->x_mm, oy = q->y_mm - t_p->y_mm;
    q->x_mm = ppx + c * ox - s * oy;
    q->y_mm = ppy + s * ox + c * oy;
    q->yaw_rad = wrap(q->yaw_rad + dpsi);
}

void Loc_Inflate(Localizer *loc, float sigma_mm, float sigma_rad)
{
    const float sx = sigma_mm * sigma_mm, sy = sigma_rad * sigma_rad;
    loc->P[0][0] = fmaxf(loc->P[0][0], sx);
    loc->P[1][1] = fmaxf(loc->P[1][1], sx);
    loc->P[2][2] = fmaxf(loc->P[2][2], sy);
    loc->P[0][1] = loc->P[1][0] = loc->P[0][2] = loc->P[2][0] = 0.0;
    loc->P[1][2] = loc->P[2][1] = 0.0;
}

static LocUpdateStatus loc_update_impl(Localizer *loc, const LocUpdateConfig *cfg,
                                       const CameraModel *cam, const CameraArm *arm,
                                       const CameraView *view, const VisionFeatures *frame,
                                       uint32_t now_ms, bool reloc, bool commit,
                                       LocUpdateResult *out)
{
    memset(out, 0, sizeof(*out));
    for (uint8_t i = 0; i < LOCU_MAX_POINTS; ++i) out->landmark[i] = 255u;

    if (!cam || !Cam_Valid(cam)) { out->status = LOCU_CAMERA; return out->status; }
    if (!frame || !cfg) { out->status = LOCU_CAMERA; return out->status; }

    /* Step 0: frame time and history pose. */
    const uint32_t t_f = frame->received_ms - frame->age_ms - cfg->latency_ms;
    if (now_ms - t_f > cfg->max_delay_ms) { out->status = LOCU_STALE; return out->status; }
    Pose2 prior;
    if (!Loc_PoseAt(loc, t_f, &prior)) { out->status = LOCU_NO_HISTORY; return out->status; }

    /* Step 1: project and filter, at most 8 usable points. */
    LocPoint pts[LOCU_MAX_POINTS];
    uint8_t npts = 0;
    float lens[2];
    Cam_LensBody(arm, view, lens);
    for (uint8_t i = 0; i < frame->point_count && i < VISION_MAX_POINTS &&
                        npts < LOCU_MAX_POINTS; ++i) {
        const VisionPoint *vp = &frame->points[i];
        if (!kind_enabled(cfg, vp->kind) || vp->score < cfg->min_score) continue;
        float b[2], jac[4];
        const float u = vp->u * 0.1f, v = vp->v * 0.1f;
        if (!Cam_PixelToBodyJac(cam, arm, view, u, v, 0.0f, b, jac)) continue;
        if (fabsf(b[0]) <= cfg->occlude_half_x_mm && fabsf(b[1]) <= cfg->occlude_half_y_mm)
            continue;
        if (norm2(b[0] - lens[0], b[1] - lens[1]) > cfg->trusted_radius_mm) continue;
        LocPoint *pt = &pts[npts];
        memset(pt, 0, sizeof(*pt));
        pt->b[0] = b[0]; pt->b[1] = b[1];
        pt->kind = vp->kind;
        /* R_b = sigma_px^2 J J' + sigma_model^2 I; J row-major {x_u,x_v,y_u,y_v}. */
        const float s2 = cfg->sigma_px * cfg->sigma_px;
        const float m2 = cfg->sigma_model_mm * cfg->sigma_model_mm;
        pt->rb[0] = s2 * (jac[0] * jac[0] + jac[1] * jac[1]) + m2;
        pt->rb[1] = s2 * (jac[0] * jac[2] + jac[1] * jac[3]);
        pt->rb[2] = pt->rb[1];
        pt->rb[3] = s2 * (jac[2] * jac[2] + jac[3] * jac[3]) + m2;
        ++npts;
    }
    out->usable_points = npts;
    if (!npts) { out->status = LOCU_NO_POINTS; return out->status; }

    /* Step 2: candidates per point, deterministic table order. */
    for (uint8_t i = 0; i < npts; ++i) {
        LocPoint *pt = &pts[i];
        for (uint16_t li = 0; li < cfg->landmark_count && li < LOCU_MAX_LANDMARKS; ++li) {
            const LocLandmark *L = &cfg->landmarks[li];
            if (L->kind != pt->kind) continue;
            float z[2];
            point_predict(&prior, L->x_mm, L->y_mm, z);
            const float nux = pt->b[0] - z[0], nuy = pt->b[1] - z[1];
            if (norm2(nux, nuy) > cfg->cand_max_mm) continue;
            float h[6], s[4], sinv[4];
            h_at(prior.yaw_rad, z[0], z[1], h);
            point_S(loc, h, pt->rb, s);
            const float det = s[0] * s[3] - s[1] * s[2];
            if (det <= 1e-9f) continue;
            sinv[0] = s[3] / det; sinv[1] = -s[1] / det;
            sinv[2] = -s[2] / det; sinv[3] = s[0] / det;
            const float d2 = nux * (sinv[0] * nux + sinv[1] * nuy)
                           + nuy * (sinv[2] * nux + sinv[3] * nuy);
            if (d2 <= cfg->assoc_chi2) candidate_add(pt, d2, li);
        }
        /* Keep the association data of the best candidate for single-point use. */
        if (pt->ncand) {
            const LocLandmark *L = &cfg->landmarks[pt->cand_lm[0]];
            float z[2];
            point_predict(&prior, L->x_mm, L->y_mm, z);
            h_at(prior.yaw_rad, z[0], z[1], pt->h);
            pt->nu[0] = pt->b[0] - z[0];
            pt->nu[1] = pt->b[1] - z[1];
            float s[4];
            point_S(loc, pt->h, pt->rb, s);
            const float det = s[0] * s[3] - s[1] * s[2];
            if (det > 1e-9f) {
                pt->s_inv[0] = s[3] / det; pt->s_inv[1] = -s[1] / det;
                pt->s_inv[2] = -s[2] / det; pt->s_inv[3] = s[0] / det;
            }
        }
    }
    /* Compact: drop points without candidates. */
    uint8_t w = 0;
    for (uint8_t i = 0; i < npts; ++i)
        if (pts[i].ncand) pts[w++] = pts[i];
    npts = w;
    out->candidate_points = npts;
    if (!npts) { out->status = LOCU_NO_CANDIDATES; return out->status; }

    /* Step 3: single candidate point. */
    if (npts == 1) {
        LocPoint *pt = &pts[0];
        if (reloc) { out->status = LOCU_RELOC_NEEDS_PAIR; return out->status; }
        if (pt->ncand > 1) { out->status = LOCU_AMBIGUOUS; return out->status; }
        if (pt->cand_d2[0] > cfg->point_chi2) { out->status = LOCU_GATE; return out->status; }
        /* 2-DOF update: K = P H' S^-1 (3x2), delta = K nu. */
        double k[6], kh[9];
        double pht[6];
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 2; ++c)
                pht[r * 2 + c] = (double)loc->P[r][0] * pt->h[c * 3 + 0]
                               + (double)loc->P[r][1] * pt->h[c * 3 + 1]
                               + (double)loc->P[r][2] * pt->h[c * 3 + 2];
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 2; ++c)
                k[r * 2 + c] = pht[r * 2 + 0] * pt->s_inv[0 * 2 + c]
                             + pht[r * 2 + 1] * pt->s_inv[1 * 2 + c];
        double delta[3] = {0.0, 0.0, 0.0};
        for (int r = 0; r < 3; ++r)
            delta[r] = k[r * 2 + 0] * pt->nu[0] + k[r * 2 + 1] * pt->nu[1];
        /* M2-4c rule B (contract 4.2): a single-point correction beyond
         * point_confirm_* is applied only when a second frame within
         * point_confirm_ms produces an agreeing delta; otherwise it is
         * stored as pending and the frame counts as not applied. TRACK
         * and HOLD share this path (reloc returned above). */
        const bool needs_confirm =
            norm2((float)delta[0], (float)delta[1]) > cfg->point_confirm_mm ||
            fabsf((float)delta[2]) > cfg->point_confirm_rad;
        if (needs_confirm && commit) {
            const bool confirm = loc->pt_pending_valid &&
                (uint32_t)(t_f - loc->pt_pending_tf) <= cfg->point_confirm_ms &&
                norm2((float)delta[0] - loc->pt_pending_d[0],
                      (float)delta[1] - loc->pt_pending_d[1]) <=
                    cfg->point_confirm_mm &&
                fabsf(wrap_pi((float)delta[2] - loc->pt_pending_d[2])) <=
                    cfg->point_confirm_rad;
            if (!confirm) {
                loc->pt_pending_valid = true;
                loc->pt_pending_d[0] = (float)delta[0];
                loc->pt_pending_d[1] = (float)delta[1];
                loc->pt_pending_d[2] = (float)delta[2];
                loc->pt_pending_tf = t_f;
                out->status = LOCU_PENDING;
                out->matches = 1;
                out->landmark[0] = (uint8_t)pt->cand_lm[0];
                out->d2 = pt->cand_d2[0];
                return out->status;
            }
        }
        /* KH (3x3): K (3x2) times H (2x3). */
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                kh[r * 3 + c] = k[r * 2 + 0] * pt->h[0 * 3 + c]
                              + k[r * 2 + 1] * pt->h[1 * 3 + c];
        double rc[4] = {pt->rb[0], pt->rb[1], pt->rb[2], pt->rb[3]};
        if (commit) {
            joseph(loc, kh, (const double *)k, 2, rc);
            apply_delta(loc, &prior, delta[0], delta[1], delta[2]);
            loc->pt_pending_valid = false;   /* any applied point update clears */
        }
        out->status = LOCU_ACCEPTED_POINT;
        out->matches = 1;
        out->landmark[0] = (uint8_t)pt->cand_lm[0];
        out->d2 = pt->cand_d2[0];
        out->dx_mm = delta[0]; out->dy_mm = delta[1]; out->dyaw_rad = delta[2];
        return out->status;
    }

    /* Step 4: pair hypotheses — best first, then the contract's second
     * enumeration pass for the ambiguity check. */
    Hyp best;
    memset(&best, 0, sizeof(best));
    if (!enum_hyp(cfg, pts, npts, &prior, reloc, &best, NULL, NULL)) {
        out->status = LOCU_NO_CONSENSUS;
        return out->status;
    }
    bool ambiguous = false;
    enum_hyp(cfg, pts, npts, &prior, reloc, NULL, &best, &ambiguous);
    if (ambiguous) { out->status = LOCU_AMBIGUOUS; return out->status; }

    /* Step 5: least-squares pose measurement on the best matches. The
     * centroid/cross-product accumulation stays single precision; the three
     * solve outputs (psi_z, t_z) are kept in double because float psi_z
     * (~1e-7 rad) propagates through H into Lambda and breaks the 1e-3
     * covariance tolerance on ill-conditioned priors. Only ~3 double
     * transcendentals per accepted frame — the hot enumeration path stays
     * single precision. */
    const uint8_t n = best.n;
    float bx = 0.0f, by = 0.0f, lx = 0.0f, ly = 0.0f;
    for (uint8_t i = 0; i < n; ++i) {
        const LocPoint *pt = &pts[best.mk[i]];
        const LocLandmark *L = &cfg->landmarks[best.ml[i]];
        bx += pt->b[0]; by += pt->b[1];
        lx += L->x_mm; ly += L->y_mm;
    }
    bx /= n; by /= n; lx /= n; ly /= n;
    float A = 0.0f, B = 0.0f;
    for (uint8_t i = 0; i < n; ++i) {
        const LocPoint *pt = &pts[best.mk[i]];
        const LocLandmark *L = &cfg->landmarks[best.ml[i]];
        const float dbx = pt->b[0] - bx, dby = pt->b[1] - by;
        const float dlx = L->x_mm - lx, dly = L->y_mm - ly;
        A += dbx * dlx + dby * dly;
        B += dbx * dly - dby * dlx;
    }
    const float psi_z = atan2f(B, A);
    const float cz = cosf(psi_z), sz = sinf(psi_z);
    /* t_z = Lbar - R(psi_z) bbar */
    const float tzx = lx - (cz * bx - sz * by);
    const float tzy = ly - (sz * bx + cz * by);
    /* Lambda = sum H_k' R_k^-1 H_k with H_k at (t_z, psi_z). */
    double lam[9] = {0};
    for (uint8_t i = 0; i < n; ++i) {
        const LocPoint *pt = &pts[best.mk[i]];
        const LocLandmark *L = &cfg->landmarks[best.ml[i]];
        double z[2];
        { const double ddx = (double)L->x_mm - (double)tzx, ddy = (double)L->y_mm - (double)tzy;
          const float cc = cosf(psi_z), ss = sinf(psi_z);
          z[0] = cc * ddx + ss * ddy; z[1] = -ss * ddx + cc * ddy; }
        double h[6];
        h_at_d(psi_z, z[0], z[1], h);
        const double det = (double)pt->rb[0] * pt->rb[3] - (double)pt->rb[1] * pt->rb[2];
        if (det <= 1e-9) continue;
        const double ri[4] = {pt->rb[3] / det, -pt->rb[1] / det,
                             -pt->rb[2] / det, pt->rb[0] / det};
        /* W = R^-1 H (2x3) */
        double w[6];
        for (int r = 0; r < 2; ++r)
            for (int c = 0; c < 3; ++c)
                w[r * 3 + c] = ri[r * 2 + 0] * h[0 * 3 + c] + ri[r * 2 + 1] * h[1 * 3 + c];
        /* lam += H' W : H is 2x3, W = R^-1 H is 2x3 -> H'[3x2] * W[2x3] */
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                lam[r * 3 + c] += h[0 * 3 + r] * w[0 * 3 + c]
                                 + h[1 * 3 + r] * w[1 * 3 + c];
    }
    double rz[9];
    if (!invert3(lam, rz)) { out->status = LOCU_NO_CONSENSUS; return out->status; }
    /* nu = (tz - tp, wrap(psi_z - psi_p)); S = P + Rz; gate. */
    double nuv[3] = {tzx - prior.x_mm, tzy - prior.y_mm,
                    wrap_pi(psi_z - prior.yaw_rad)};
    double s3[9];
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) s3[r * 3 + c] = loc->P[r][c] + rz[r * 3 + c];
    double sinv3[9];
    if (!invert3(s3, sinv3)) { out->status = LOCU_GATE; return out->status; }
    double d2 = 0.0;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) d2 += nuv[r] * sinv3[r * 3 + c] * nuv[c];
    out->d2 = d2;
    if (d2 > cfg->pose_chi2) { out->status = LOCU_GATE; return out->status; }
    /* K = P S^-1 (3x3); delta = K nu. */
    double kg[9], delta[3] = {0, 0, 0};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            double v = 0.0;
            for (int m = 0; m < 3; ++m) v += loc->P[r][m] * sinv3[m * 3 + c];
            kg[r * 3 + c] = v;
        }
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) delta[r] += kg[r * 3 + c] * nuv[c];
    /* Joseph form with H = I: P <- (I-K)P(I-K)' + K R_z K'. */
    if (commit) {
        joseph(loc, kg, kg, 3, rz);
        apply_delta(loc, &prior, delta[0], delta[1], delta[2]);
        loc->pt_pending_valid = false;       /* any applied point update clears */
    }
    out->status = LOCU_ACCEPTED_POSE;
    out->matches = n;
    for (uint8_t i = 0; i < n; ++i) out->landmark[i] = (uint8_t)best.ml[i];
    out->dx_mm = delta[0]; out->dy_mm = delta[1]; out->dyaw_rad = delta[2];
    out->measured = (Pose2){tzx, tzy, psi_z};
    return out->status;
}

/* ---------------- section 7: edge observations ---------------- */

static bool edge_kind_enabled(const LocUpdateConfig *cfg, uint8_t kind)
{
    for (uint8_t i = 0; i < cfg->enabled_edge_kind_count; ++i)
        if (cfg->enabled_edge_kinds[i] == kind) return true;
    return false;
}

/* One edge of the frame, contract 7.3 E1-E6. Returns the status; on
 * LOCE_ACCEPTED loc/P/history are already updated. */
static LocEdgeStatus edge_one(Localizer *loc, const LocUpdateConfig *cfg,
                              const CameraModel *cam, const CameraArm *arm,
                              const CameraView *view,
                              const VisionEdge *ve, uint32_t t_f,
                              float lens[2], LocEdgeResult *out, uint8_t ei)
{
    if (!edge_kind_enabled(cfg, ve->kind) || ve->score < cfg->edge_min_score)
        return LOCE_SKIPPED;
    /* E1: endpoints to body frame. */
    const float u1 = ve->u1 * 0.1f, v1 = ve->v1 * 0.1f;
    const float u2 = ve->u2 * 0.1f, v2 = ve->v2 * 0.1f;
    float b1[2], b2[2];
    if (!Cam_PixelToBody(cam, arm, view, u1, v1, 0.0f, b1) ||
        !Cam_PixelToBody(cam, arm, view, u2, v2, 0.0f, b2))
        return LOCE_SKIPPED;
    /* E2: length and midpoint usability. */
    const float ex = b2[0] - b1[0], ey = b2[1] - b1[1];
    const float ell = hypotf(ex, ey);
    if (ell < cfg->edge_min_len_mm) return LOCE_SKIPPED;
    const float mx = 0.5f * (b1[0] + b2[0]), my = 0.5f * (b1[1] + b2[1]);
    if (fabsf(mx) <= cfg->occlude_half_x_mm && fabsf(my) <= cfg->occlude_half_y_mm)
        return LOCE_SKIPPED;
    if (norm2(mx - lens[0], my - lens[1]) > cfg->trusted_radius_mm)
        return LOCE_SKIPPED;
    /* E3: observed normal angle in the body frame. J maps pixel -> body;
     * n_img = (dv, -du) in pixel units points to the gray lane. */
    float bm[2], jac[4];
    if (!Cam_PixelToBodyJac(cam, arm, view, 0.5f * (u1 + u2),
                            0.5f * (v1 + v2), 0.0f, bm, jac))
        return LOCE_SKIPPED;
    const float ni_u = v2 - v1, ni_v = -(u2 - u1);
    const float gx = jac[0] * ni_u + jac[1] * ni_v;
    const float gy = jac[2] * ni_u + jac[3] * ni_v;
    float dnx = -ey / ell, dny = ex / ell;      /* left normal of d=(b2-b1) */
    if (dnx * gx + dny * gy < 0.0f) { dnx = -dnx; dny = -dny; }
    const float alpha_obs = atan2f(dny, dnx);
    /* E4: fresh prior at t_f (earlier edges this frame may have moved it). */
    Pose2 p;
    if (!Loc_PoseAt(loc, t_f, &p)) return LOCE_SKIPPED;
    const float c = cosf(p.yaw_rad), s = sinf(p.yaw_rad);
    const float gmx = p.x_mm + c * mx - s * my;
    const float gmy = p.y_mm + s * mx + c * my;
    /* Candidate map edges of the same kind. */
    int cand = -1, ncand = 0;
    float cand_hd = 0.0f, cand_nua = 0.0f;
    float cand_nmx = 0.0f, cand_nmy = 0.0f;
    for (uint16_t mi = 0; mi < cfg->map_edge_count && mi < 255u; ++mi) {
        const LocMapEdge *me = &cfg->map_edges[mi];
        if (me->kind != ve->kind) continue;
        const float mdx = me->x2_mm - me->x1_mm, mdy = me->y2_mm - me->y1_mm;
        const float mL = hypotf(mdx, mdy);
        if (mL <= 0.0f) continue;
        const float dux = mdx / mL, duy = mdy / mL;
        const float nmx = duy, nmy = -dux;    /* n_N toward gray */
        const float rx = gmx - me->x1_mm, ry = gmy - me->y1_mm;
        const float along = rx * dux + ry * duy;
        if (along < -cfg->edge_end_margin_mm || along > mL + cfg->edge_end_margin_mm)
            continue;
        const float hd = rx * nmx + ry * nmy;
        if (fabsf(hd) > cfg->edge_gate_mm) continue;
        const float alpha_map = wrap_pi(atan2f(nmy, nmx) - p.yaw_rad);
        const float nua = wrap_pi(alpha_obs - alpha_map);
        if (fabsf(nua) > cfg->edge_gate_rad) continue;
        ++ncand;
        cand = (int)mi; cand_hd = hd; cand_nua = nua;
        cand_nmx = nmx; cand_nmy = nmy;
    }
    if (!ncand) return LOCE_NO_CANDIDATE;
    if (ncand > 1) return LOCE_AMBIGUOUS;
    /* E5: 2-DOF update. r_m = R(psi) . (-m.y, m.x). */
    const float rmx = -s * mx - c * my;
    const float rmy = c * mx - s * my;
    const double h[6] = {(double)cand_nmx, (double)cand_nmy,
                         (double)cand_nmx * rmx + (double)cand_nmy * rmy,
                         0.0, 0.0, -1.0};
    const double nu[2] = {-(double)cand_hd, (double)cand_nua};
    const double rd = (double)cfg->edge_sigma_mm;
    const double ra2 = 2.0 * rd * rd / ((double)ell * ell) +
                       (double)cfg->edge_sigma_rad * cfg->edge_sigma_rad;
    const double r00 = rd * rd, r11 = ra2;
    /* S = H P H' + R in double. ph = P H' (3x2); S[i][j] = sum_k h[i][k] ph[k][j]. */
    double ph[6];
    for (int r = 0; r < 3; ++r) {
        ph[r * 2 + 0] = (double)loc->P[r][0] * h[0]
                      + (double)loc->P[r][1] * h[1]
                      + (double)loc->P[r][2] * h[2];
        ph[r * 2 + 1] = (double)loc->P[r][0] * h[3]
                      + (double)loc->P[r][1] * h[4]
                      + (double)loc->P[r][2] * h[5];
    }
    const double s00 = h[0] * ph[0] + h[1] * ph[2] + h[2] * ph[4] + r00;
    const double s01 = h[0] * ph[1] + h[1] * ph[3] + h[2] * ph[5];
    const double s10 = h[3] * ph[0] + h[4] * ph[2] + h[5] * ph[4];
    const double s11 = h[3] * ph[1] + h[4] * ph[3] + h[5] * ph[5] + r11;
    const double sdet = s00 * s11 - s01 * s10;
    if (sdet <= 1e-9) return LOCE_GATE;
    const double si00 = s11 / sdet, si01 = -s01 / sdet;
    const double si10 = -s10 / sdet, si11 = s00 / sdet;
    const double d2 = nu[0] * (si00 * nu[0] + si01 * nu[1])
                    + nu[1] * (si10 * nu[0] + si11 * nu[1]);
    out->d2[ei] = (float)d2;
    if (d2 > (double)cfg->edge_chi2) return LOCE_GATE;
    /* K = P H' S^-1 = ph S^-1 (3x2); delta = K nu. */
    double k[6];
    for (int r = 0; r < 3; ++r) {
        k[r * 2 + 0] = ph[r * 2 + 0] * si00 + ph[r * 2 + 1] * si10;
        k[r * 2 + 1] = ph[r * 2 + 0] * si01 + ph[r * 2 + 1] * si11;
    }
    double delta[3] = {0.0, 0.0, 0.0};
    for (int r = 0; r < 3; ++r)
        delta[r] = k[r * 2 + 0] * nu[0] + k[r * 2 + 1] * nu[1];
    double kh[9];
    for (int r = 0; r < 3; ++r)
        for (int c2 = 0; c2 < 3; ++c2)
            kh[r * 3 + c2] = k[r * 2 + 0] * h[0 * 3 + c2]
                           + k[r * 2 + 1] * h[1 * 3 + c2];
    const double rc[4] = {r00, 0.0, 0.0, r11};
    joseph(loc, kh, k, 2, rc);
    apply_delta(loc, &p, (float)delta[0], (float)delta[1], (float)delta[2]);
    out->map_edge[ei] = (uint8_t)cand;
    out->dx_mm += (float)delta[0];
    out->dy_mm += (float)delta[1];
    out->dyaw_rad += (float)delta[2];
    return LOCE_ACCEPTED;
}

void Loc_UpdateEdges(Localizer *loc, const LocUpdateConfig *cfg,
                     const CameraModel *cam, const CameraArm *arm,
                     const CameraView *view, const VisionFeatures *frame,
                     uint32_t now_ms, bool reloc, LocEdgeResult *out)
{
    memset(out, 0, sizeof(*out));
    for (uint8_t i = 0; i < 2u; ++i) {
        out->status[i] = LOCE_SKIPPED;
        out->map_edge[i] = 255u;
    }
    if (reloc || !cam || !Cam_Valid(cam) || !frame || !cfg ||
        !cfg->map_edges || !cfg->enabled_edge_kinds) return;
    /* Step 0 shared with the point update: frame time, staleness, history. */
    const uint32_t t_f = frame->received_ms - frame->age_ms - cfg->latency_ms;
    if (now_ms - t_f > cfg->max_delay_ms) return;
    Pose2 probe;
    if (!Loc_PoseAt(loc, t_f, &probe)) return;
    float lens[2];
    Cam_LensBody(arm, view, lens);
    const uint8_t n = frame->edge_count < 2u ? frame->edge_count : 2u;
    out->count = n;
    for (uint8_t i = 0; i < n; ++i)
        out->status[i] = edge_one(loc, cfg, cam, arm, view,
                                  &frame->edges[i], t_f, lens, out, i);
}

LocUpdateStatus Loc_Update(Localizer *loc, const LocUpdateConfig *cfg,
                           const CameraModel *cam, const CameraArm *arm,
                           const CameraView *view, const VisionFeatures *frame,
                           uint32_t now_ms, bool reloc, LocUpdateResult *out)
{
    return loc_update_impl(loc, cfg, cam, arm, view, frame, now_ms, reloc, true, out);
}

LocUpdateStatus Loc_Solve(Localizer *loc, const LocUpdateConfig *cfg,
                          const CameraModel *cam, const CameraArm *arm,
                          const CameraView *view, const VisionFeatures *frame,
                          uint32_t now_ms, bool reloc, LocUpdateResult *out)
{
    return loc_update_impl(loc, cfg, cam, arm, view, frame, now_ms, reloc, false, out);
}
