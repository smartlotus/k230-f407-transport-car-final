#include "site.h"
#include <math.h>
#include <string.h>

void Site_Init(Site *s, const SiteConfig *cfg)
{
    s->cfg = *cfg;
    s->raw_dock_dx_mm = Site_SetRawDockDx(s, cfg->raw_dock_dx_mm);
}

float Site_SetRawDockDx(Site *s, float dx_mm)
{
    const float range = s->cfg.search_half_range_mm;
    if (dx_mm > range) dx_mm = range;
    if (dx_mm < -range) dx_mm = -range;
    s->raw_dock_dx_mm = dx_mm;
    return dx_mm;
}

/* Angular coverage of the samples around a centre: 360 deg minus the
 * largest gap between consecutive bearings. Under 20 deg the arc cannot pin
 * a circle centre down. The centre is the fitted one — bearings around the
 * point centroid would fake coverage on shallow arcs. */
static bool spread_ok(const float (*pts)[2], unsigned n, float cx, float cy)
{
    /* Insertion sort of n bearings (n <= a few dozen; no dynamic memory). */
    float ang[64];
    if (n > 64u) return false;
    for (unsigned i = 0; i < n; ++i)
        ang[i] = atan2f(pts[i][1] - cy, pts[i][0] - cx);
    for (unsigned i = 1; i < n; ++i) {
        const float v = ang[i];
        unsigned j = i;
        while (j > 0u && ang[j - 1u] > v) {
            ang[j] = ang[j - 1u];
            --j;
        }
        ang[j] = v;
    }
    float gap = -1.0f;
    for (unsigned i = 0; i < n; ++i) {
        const float a = ang[i];
        const float b = ang[(i + 1u) % n] + (i + 1u == n ? 6.28318530717958647692f : 0.0f);
        if (b - a > gap) gap = b - a;
    }
    const float spread = 6.28318530717958647692f - gap;
    return spread >= 0.3490658503988659f;   /* 20 deg */
}

bool Site_FitCircleCenter(const float (*pts)[2], unsigned n, float radius_mm,
                          const float guess[2], float out_center[2],
                          float *rms_mm)
{
    if (!pts || !guess || !out_center || !rms_mm || n < 3u || n > 64u ||
        !(radius_mm > 0.0f) || !isfinite(radius_mm) ||
        !isfinite(guess[0]) || !isfinite(guess[1])) return false;

    float cx = guess[0], cy = guess[1];
    float cost0 = 0.0f, cost = 0.0f;
    bool have_cost0 = false;
    for (unsigned it = 0; it < 8u; ++it) {
        /* Normal equations for sum (|p_i - c| - R)^2: with u_i the unit
         * vector from c to p_i, H = sum u_i u_i^T and g = sum u_i r_i. */
        float h00 = 0.0f, h01 = 0.0f, h11 = 0.0f, g0 = 0.0f, g1 = 0.0f;
        cost = 0.0f;
        for (unsigned i = 0; i < n; ++i) {
            const float dx = pts[i][0] - cx, dy = pts[i][1] - cy;
            const float dist = sqrtf(dx * dx + dy * dy);
            if (!(dist > 0.0f) || !isfinite(dist)) return false;
            const float ux = dx / dist, uy = dy / dist;
            const float r = dist - radius_mm;
            cost += r * r;
            h00 += ux * ux; h01 += ux * uy; h11 += uy * uy;
            g0 += ux * r;  g1 += uy * r;
        }
        if (!isfinite(cost)) return false;
        if (!have_cost0) { cost0 = cost; have_cost0 = true; }
        const float det = h00 * h11 - h01 * h01;
        if (!isfinite(det) || fabsf(det) < 1e-12f) return false;
        const float sx = (h11 * g0 - h01 * g1) / det;
        const float sy = (h00 * g1 - h01 * g0) / det;
        if (!isfinite(sx) || !isfinite(sy) ||
            fabsf(sx) > 100000.0f || fabsf(sy) > 100000.0f) return false;
        cx += sx;
        cy += sy;
    }
    if (!isfinite(cx) || !isfinite(cy) || cost > cost0) return false;  /* diverged */
    if (!spread_ok(pts, n, cx, cy)) return false;   /* arc under 20 deg */

    float ss = 0.0f;
    for (unsigned i = 0; i < n; ++i) {
        const float dx = pts[i][0] - cx, dy = pts[i][1] - cy;
        const float r = sqrtf(dx * dx + dy * dy) - radius_mm;
        ss += r * r;
    }
    const float rms = sqrtf(ss / (float)n);
    if (!isfinite(rms) || rms > 15.0f) return false;
    out_center[0] = cx;
    out_center[1] = cy;
    *rms_mm = rms;
    return true;
}
