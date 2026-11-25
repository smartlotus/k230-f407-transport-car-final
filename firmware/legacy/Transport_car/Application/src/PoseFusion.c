#include "PoseLink.h"
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846f

static float wrap(float radians)
{
    return remainderf(radians, 2.0f * PI);
}

static float clamp(float v, float limit)
{
    return fminf(limit, fmaxf(-limit, v));
}

void PoseFusion_Reset(PoseFusion *f, uint32_t ms, float x, float y, float yaw)
{
    memset(f, 0, sizeof(*f));
    if (!isfinite(x) || !isfinite(y) || !isfinite(yaw)) return;
    f->history[0] = (PoseState){.ms = ms, .x_m = x, .y_m = y, .yaw_rad = wrap(yaw)};
    f->count = 1;
}

bool PoseFusion_Predict(PoseFusion *f, const PoseImuSample *sample)
{
    if (!f->count || f->gap_fault) return false;
    PoseState p = f->history[f->newest];
    const uint32_t ms = sample->ms - p.ms;
    if (!ms || ms > UINT32_MAX / 2u) return false;
    if (ms > POSE_MAX_IMU_GAP_MS || !(fabsf(sample->ax_mps2) <= 12.0f &&
        fabsf(sample->ay_mps2) <= 12.0f && fabsf(sample->yaw_rate_rad_s) <= 8.0f)) {
        f->gap_fault = true;
        return false;
    }
    f->stationary = sample->stationary;
    if (sample->stationary) {
        p.vx_mps = 0.0f;
        p.vy_mps = 0.0f;
    } else {
        const float dt = (float)ms * .001f;
        const float half_turn = .5f * dt * sample->yaw_rate_rad_s;
        const float c = cosf(p.yaw_rad + half_turn);
        const float s = sinf(p.yaw_rad + half_turn);
        const float ax = c * sample->ax_mps2 - s * sample->ay_mps2;
        const float ay = s * sample->ax_mps2 + c * sample->ay_mps2;
        const float vx = p.vx_mps + ax * dt;
        const float vy = p.vy_mps + ay * dt;
        if (hypotf(vx, vy) > 1.20f) {
            f->gap_fault = true;
            return false;
        }
        p.x_m += .5f * (p.vx_mps + vx) * dt;
        p.y_m += .5f * (p.vy_mps + vy) * dt;
        p.vx_mps = vx;
        p.vy_mps = vy;
        p.yaw_rad = wrap(p.yaw_rad + 2.0f * half_turn);
    }
    p.ms = sample->ms;
    f->newest = (uint8_t)((f->newest + 1u) % POSE_HISTORY);
    f->history[f->newest] = p;
    if (f->count < POSE_HISTORY) ++f->count;
    return true;
}

bool PoseFusion_Correct(PoseFusion *f, const PoseVisionFix *fix)
{
    if (!f->count || f->gap_fault || (f->have_frame && fix->frame_id <= f->last_frame_id)) return false;
    f->have_frame = true;
    f->last_frame_id = fix->frame_id;
    PoseState *current = &f->history[f->newest];
    const uint32_t age = current->ms - fix->sample_ms;
    if (age > POSE_MAX_CAMERA_AGE_MS || !(fix->sigma_m >= .005f && fix->sigma_m <= .080f &&
        fix->sigma_yaw_rad >= .008f && fix->sigma_yaw_rad <= .17f &&
        fabsf(fix->x_m) <= 4.0f && fabsf(fix->y_m) <= 4.0f && fabsf(fix->yaw_rad) <= PI + .001f) ||
        (f->have_fix && ((fix->sample_ms - f->last_fix_ms) == 0u ||
                         (fix->sample_ms - f->last_fix_ms) > UINT32_MAX / 2u))) {
        ++f->rejected;
        return false;
    }
    uint8_t back = 0;
    while (back < f->count) {
        const unsigned i = (f->newest + POSE_HISTORY - back) % POSE_HISTORY;
        if (current->ms - f->history[i].ms >= age) break;
        ++back;
    }
    if (back == f->count) {
        ++f->rejected;
        return false;
    }

    const PoseState past = f->history[(f->newest + POSE_HISTORY - back) % POSE_HISTORY];
    const float dx = fix->x_m - past.x_m, dy = fix->y_m - past.y_m;
    const float dyaw = wrap(fix->yaw_rad - past.yaw_rad);
    const float gate_m = fminf(.22f, .08f + 2.5f * fix->sigma_m);
    const float gate_rad = fminf(.50f, .16f + 2.5f * fix->sigma_yaw_rad);
    if (hypotf(dx, dy) > gate_m || fabsf(dyaw) > gate_rad) {
        ++f->rejected;
        return false;
    }

    const float xy_gain = .026f / (.030f + fix->sigma_m);
    const float angle = .09f / (.10f + fix->sigma_yaw_rad) * dyaw;
    const float c = cosf(angle), s = sinf(angle);
    const float interval = f->have_fix ? .001f * (float)(fix->sample_ms - f->last_fix_ms) : .15f;
    const float dvx = clamp(.13f * dx / fmaxf(.10f, interval), .12f);
    const float dvy = clamp(.13f * dy / fmaxf(.10f, interval), .12f);
    for (unsigned n = 0; n <= back; ++n) {
        PoseState *p = &f->history[(f->newest + POSE_HISTORY - n) % POSE_HISTORY];
        const float tx = p->x_m - past.x_m, ty = p->y_m - past.y_m;
        const float vx = p->vx_mps, vy = p->vy_mps;
        const float dt = (float)(p->ms - past.ms) * .001f;
        p->x_m = past.x_m + c * tx - s * ty + xy_gain * dx + dvx * dt;
        p->y_m = past.y_m + s * tx + c * ty + xy_gain * dy + dvy * dt;
        p->yaw_rad = wrap(p->yaw_rad + angle);
        p->vx_mps = c * vx - s * vy + dvx;
        p->vy_mps = s * vx + c * vy + dvy;
    }
    if (f->stationary) {
        current->vx_mps = 0.0f;
        current->vy_mps = 0.0f;
    }
    f->have_fix = true;
    f->last_fix_ms = fix->sample_ms;
    ++f->accepted;
    return true;
}

bool PoseFusion_Get(const PoseFusion *f, uint32_t now, PoseState *out)
{
    if (!f->count || f->gap_fault || !f->have_fix || now - f->last_fix_ms > POSE_MAX_COAST_MS ||
        now - f->history[f->newest].ms > POSE_MAX_IMU_GAP_MS) return false;
    *out = f->history[f->newest];
    return true;
}

bool PoseFusion_FieldFix(PoseFusion *f, const VisionFieldPose *v, uint16_t profile, uint32_t now)
{
    const uint32_t wire_ms = 12u;
    const float deg_rad = PI / 180.0f;
    if (!profile || !v->valid || v->profile_id != profile ||
        now - v->received_ms > POSE_MAX_CAMERA_AGE_MS) return false;
    const PoseVisionFix fix = {.frame_id = v->frame_id,
        .sample_ms = v->received_ms - (uint32_t)v->age_ms - wire_ms,
        .x_m = v->x_mm * .001f, .y_m = v->y_mm * .001f,
        .yaw_rad = v->yaw_mdeg * .001f * deg_rad, .sigma_m = v->sigma_mm * .001f,
        .sigma_yaw_rad = v->sigma_mdeg * .001f * deg_rad};
    return PoseFusion_Correct(f, &fix);
}
