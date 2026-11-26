#include "localizer.h"
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846f

static float wrap(float angle)
{
    return remainderf(angle, 2.0f * PI);
}

void Loc_Init(Localizer *loc, const LocConfig *config)
{
    memset(loc, 0, sizeof(*loc));
    loc->cfg = *config;
}

static void remember(Localizer *loc, uint32_t ms)
{
    loc->newest = loc->count ? (uint8_t)((loc->newest + 1u) % LOC_HISTORY) : 0u;
    loc->history[loc->newest].ms = ms;
    loc->history[loc->newest].pose = loc->pose;
    if (loc->count < LOC_HISTORY) ++loc->count;
}

void Loc_Reset(Localizer *loc, Pose2 start, float sigma_mm, float sigma_rad, uint32_t now_ms)
{
    const LocConfig config = loc->cfg;
    const float bias = loc->gyro_bias;
    const uint32_t bias_learn = loc->bias_learn_ms;
    /* Sample freshness survives the reset: a channel whose last sample is still
     * inside sensor_timeout_ms keeps its have flag and timestamp, so Loc_State
     * does not report a spurious LOST while the next samples are in flight.
     * Channels without a fresh sample are re-armed and Loc_State reports INIT
     * until the first post-reset sample of each arrives. */
    const bool wheel_fresh = loc->have_wheel &&
        now_ms - loc->wheel_ms <= loc->cfg.sensor_timeout_ms;
    const bool gyro_fresh = loc->have_gyro &&
        now_ms - loc->gyro_ms <= loc->cfg.sensor_timeout_ms;
    const uint32_t wheel_ms = loc->wheel_ms, gyro_ms = loc->gyro_ms;
    Loc_Init(loc, &config);
    if (!isfinite(start.x_mm) || !isfinite(start.y_mm) || !isfinite(start.yaw_rad) ||
        !(sigma_mm >= 0.0f) || !(sigma_rad >= 0.0f)) return;
    loc->gyro_bias = bias;
    loc->bias_learn_ms = bias_learn;
    loc->have_wheel = wheel_fresh;
    loc->wheel_ms = wheel_fresh ? wheel_ms : 0u;
    loc->have_gyro = gyro_fresh;
    loc->gyro_ms = gyro_fresh ? gyro_ms : 0u;
    loc->await_samples = !(wheel_fresh && gyro_fresh);
    loc->pose = (Pose2){start.x_mm, start.y_mm, wrap(start.yaw_rad)};
    loc->P[0][0] = loc->P[1][1] = sigma_mm * sigma_mm;
    loc->P[2][2] = sigma_rad * sigma_rad;
    loc->initialised = true;
    loc->wheel_still_since_ms = now_ms;
    remember(loc, now_ms);
}

/* stationary = wheels still AND gyro steady, each sustained for still_ms; a gyro stream
 * older than sensor_timeout_ms is ignored and the wheels decide alone. */
static void update_stationary(Localizer *loc, uint32_t ms)
{
    bool gyro_steady = true;
    if (loc->have_gyro && ms - loc->gyro_ms <= loc->cfg.sensor_timeout_ms)
        gyro_steady = ms - loc->gyro_steady_since_ms >= loc->cfg.still_ms;
    loc->stationary = loc->wheels_still && gyro_steady;
}

void Loc_Gyro(Localizer *loc, uint32_t ms, float raw_rate)
{
    if (!isfinite(raw_rate)) return;
    if (!loc->have_gyro) {
        loc->rest_rate = raw_rate;
        loc->gyro_steady_since_ms = ms;
    } else {
        const uint32_t dt_ms = ms - loc->gyro_ms;
        if (dt_ms == 0u || dt_ms > UINT32_MAX / 2u) return;
        const bool in_window = fabsf(raw_rate - loc->rest_rate) < loc->cfg.still_rate_rad_s;
        if (!in_window) {
            /* A moving or noisy gyro breaks the steady window; the sample is integrated. */
            loc->rest_rate = raw_rate;
            loc->gyro_steady_since_ms = ms;
            loc->stationary = false;
        }
        /* A gap longer than the timeout is not integrated; Loc_State reports the loss. */
        if (dt_ms <= loc->cfg.sensor_timeout_ms && !loc->stationary)
            loc->pending_yaw += loc->cfg.gyro_scale * (raw_rate - loc->gyro_bias) * (float)dt_ms * 0.001f;
        /* Bias learns only from samples inside the steady window while stationary. */
        if (loc->stationary && in_window) {
            loc->gyro_bias += loc->cfg.bias_gain * (raw_rate - loc->gyro_bias);
            const uint32_t step = dt_ms > loc->cfg.sensor_timeout_ms
                                      ? loc->cfg.sensor_timeout_ms : dt_ms;
            loc->bias_learn_ms += step;
        }
    }
    loc->yaw_rate = raw_rate - loc->gyro_bias;
    loc->gyro_ms = ms;
    loc->have_gyro = true;
    update_stationary(loc, ms);
}

/* Grow the 1-sigma along unit vector (ux, uy) by delta, independent of the sample rate. */
static void grow(Localizer *loc, float ux, float uy, float delta)
{
    const float var = ux * ux * loc->P[0][0] + 2.0f * ux * uy * loc->P[0][1] + uy * uy * loc->P[1][1];
    const float sigma = sqrtf(fmaxf(var, 0.0f));
    const float add = (sigma + delta) * (sigma + delta) - sigma * sigma;
    loc->P[0][0] += add * ux * ux;
    loc->P[0][1] += add * ux * uy;
    loc->P[1][0] = loc->P[0][1];
    loc->P[1][1] += add * uy * uy;
}

void Loc_Predict(Localizer *loc, uint32_t ms, const BodyDelta *wheels)
{
    if (!loc->initialised) return;
    const uint32_t dt_ms = loc->have_wheel ? ms - loc->wheel_ms : 0u;
    loc->wheel_ms = ms;
    if (!loc->have_wheel) {
        loc->have_wheel = true;
        loc->pending_yaw = 0.0f;
        return;
    }
    if (dt_ms == 0u || dt_ms > UINT32_MAX / 2u) return;
    const float dt = (float)dt_ms * 0.001f;
    const float distance = hypotf(wheels->dx_mm, wheels->dy_mm);
    const bool gyro_live = loc->have_gyro && ms - loc->gyro_ms <= loc->cfg.sensor_timeout_ms;

    /* Wheel stillness is the chassis-at-rest proof; it ignores gyro noise on purpose. */
    if (distance == 0.0f && wheels->dyaw_rad == 0.0f) {
        if (!loc->wheel_resting) {
            loc->wheel_resting = true;
            loc->wheel_still_since_ms = ms;
        }
        loc->wheels_still = ms - loc->wheel_still_since_ms >= loc->cfg.still_ms;
    } else {
        loc->wheel_resting = false;
        loc->wheels_still = false;
    }
    update_stationary(loc, ms);
    if (loc->stationary) {
        /* Pose and covariance are frozen; only the gyro bias adapts (Loc_Gyro). */
        loc->pending_yaw = 0.0f;
        loc->slip = false;
        remember(loc, ms);
        return;
    }

    /* Heading from the gyro; wheels only when the gyro is absent (the state is LOST then). */
    const float dyaw = gyro_live ? loc->pending_yaw : wheels->dyaw_rad;
    loc->pending_yaw = 0.0f;
    loc->slip = gyro_live && fabsf(wheels->dyaw_rad - dyaw) > loc->cfg.slip_rad;
    const float scale = loc->slip ? loc->cfg.slip_scale : 1.0f;

    const float heading = loc->pose.yaw_rad + 0.5f * dyaw;
    const float c = cosf(heading), s = sinf(heading);
    const float dx = c * wheels->dx_mm - s * wheels->dy_mm;
    const float dy = s * wheels->dx_mm + c * wheels->dy_mm;

    /* P = F P F' with F = I + [[0,0,-dy],[0,0,dx],[0,0,0]]. */
    float (*P)[3] = loc->P;
    const float pxt = P[0][2], pyt = P[1][2], ptt = P[2][2];
    P[0][0] += -2.0f * dy * pxt + dy * dy * ptt;
    P[1][1] += 2.0f * dx * pyt + dx * dx * ptt;
    P[0][1] += dx * pxt - dy * pyt - dx * dy * ptt;
    P[1][0] = P[0][1];
    P[0][2] = P[2][0] = pxt - dy * ptt;
    P[1][2] = P[2][1] = pyt + dx * ptt;

    if (distance > 0.0f) {
        const float ux = dx / distance, uy = dy / distance;
        /* Along-motion growth splits by body-frame component: forward travel
         * keeps k_along, lateral (strafe) travel adds k_strafe. */
        grow(loc, ux, uy, scale * (loc->cfg.k_along * fabsf(wheels->dy_mm) +
                                   loc->cfg.k_strafe * fabsf(wheels->dx_mm)));
        grow(loc, -uy, ux, scale * loc->cfg.k_cross * distance);
    }
    const float walk = loc->cfg.q0_mm * loc->cfg.q0_mm * dt;
    P[0][0] += walk;
    P[1][1] += walk;
    const float sigma_yaw = sqrtf(fmaxf(P[2][2], 0.0f)) +
                            scale * loc->cfg.k_gyro * fabsf(dyaw) + loc->cfg.k_time_rad_s * dt;
    P[2][2] = sigma_yaw * sigma_yaw;

    loc->pose.x_mm += dx;
    loc->pose.y_mm += dy;
    loc->pose.yaw_rad = wrap(loc->pose.yaw_rad + dyaw);
    remember(loc, ms);
}

float Loc_Sigma(const Localizer *loc, float direction_rad)
{
    const float ux = cosf(direction_rad), uy = sinf(direction_rad);
    return sqrtf(fmaxf(ux * ux * loc->P[0][0] + 2.0f * ux * uy * loc->P[0][1] + uy * uy * loc->P[1][1], 0.0f));
}

LocState Loc_State(const Localizer *loc, uint32_t now_ms, float lane_normal_rad, float clearance_mm)
{
    if (!loc->initialised) return LOC_INIT;
    /* Right after a reset with no fresh samples a missing channel means "waiting
     * for the first sample", not "lost": report INIT until both have arrived. */
    if (loc->await_samples && (!loc->have_wheel || !loc->have_gyro)) return LOC_INIT;
    if (!Loc_SensorsFresh(loc, now_ms)) return LOC_LOST;
    const float three_sigma = 3.0f * Loc_Sigma(loc, lane_normal_rad);
    if (three_sigma <= loc->cfg.ok_fraction * clearance_mm) return LOC_OK;
    if (three_sigma <= loc->cfg.degraded_fraction * clearance_mm) return LOC_DEGRADED;
    return LOC_LOST;
}

bool Loc_WheelsStill(const Localizer *loc)
{
    return loc->wheels_still;
}

bool Loc_BiasReady(const Localizer *loc)
{
    return loc->bias_learn_ms >= loc->cfg.bias_ready_ms;
}

bool Loc_SensorsFresh(const Localizer *loc, uint32_t now_ms)
{
    return loc->have_wheel && loc->have_gyro &&
           now_ms - loc->wheel_ms <= loc->cfg.sensor_timeout_ms &&
           now_ms - loc->gyro_ms <= loc->cfg.sensor_timeout_ms;
}

bool Loc_PoseAt(const Localizer *loc, uint32_t ms, Pose2 *out)
{
    if (!loc->count) return false;
    const unsigned newest = loc->newest;
    if (ms - loc->history[newest].ms <= UINT32_MAX / 2u) { /* at or after the newest entry */
        if (ms != loc->history[newest].ms) return false;
        *out = loc->history[newest].pose;
        return true;
    }
    for (unsigned back = 1u; back < loc->count; ++back) {
        const unsigned older = (newest + LOC_HISTORY - back) % LOC_HISTORY;
        const unsigned newer = (older + 1u) % LOC_HISTORY;
        const uint32_t t0 = loc->history[older].ms, t1 = loc->history[newer].ms;
        if (ms - t0 > UINT32_MAX / 2u) continue; /* ms is before this entry */
        const float f = t1 == t0 ? 0.0f : (float)(ms - t0) / (float)(t1 - t0);
        const Pose2 a = loc->history[older].pose, b = loc->history[newer].pose;
        *out = (Pose2){a.x_mm + f * (b.x_mm - a.x_mm), a.y_mm + f * (b.y_mm - a.y_mm),
                       wrap(a.yaw_rad + f * wrap(b.yaw_rad - a.yaw_rad))};
        return true;
    }
    return false;
}
