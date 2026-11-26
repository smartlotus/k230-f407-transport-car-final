#include "mecanum.h"
#include <math.h>

#define TWO_PI 6.28318530717958647692f

bool Mecanum_ConfigValid(const MecanumConfig *c)
{
    if (!c || !(c->radius_mm > 5.0f && c->radius_mm < 200.0f) ||
        !(c->half_span_mm > 20.0f && c->half_span_mm < 1000.0f) ||
        !(c->pulses_per_rev >= 200.0f && c->pulses_per_rev <= 1000000.0f) ||
        !(c->lateral_scale >= 0.5f && c->lateral_scale <= 1.5f)) return false;
    for (unsigned i = 0u; i < 4u; ++i) if (c->sign[i] != 1 && c->sign[i] != -1) return false;
    return true;
}

/* Rolling speed of each wheel for forward f, leftward l and counter-clockwise w. */
static void rolling(float f, float l, float kw, float wheel[4])
{
    wheel[0] = f - l - kw;
    wheel[1] = f + l + kw;
    wheel[2] = f + l - kw;
    wheel[3] = f - l + kw;
}

void Mecanum_Inverse(const MecanumConfig *c, const BodyTwist *twist, float rpm[4])
{
    float wheel[4];
    rolling(twist->vy_mm_s, -twist->vx_mm_s / c->lateral_scale, c->half_span_mm * twist->yaw_rate_rad_s, wheel);
    const float mm_s_to_rpm = 60.0f / (TWO_PI * c->radius_mm);
    for (unsigned i = 0u; i < 4u; ++i) rpm[i] = (float)c->sign[i] * wheel[i] * mm_s_to_rpm;
}

void Mecanum_Forward(const MecanumConfig *c, const int32_t delta_pulses[4], BodyDelta *out)
{
    const float mm_per_pulse = TWO_PI * c->radius_mm / c->pulses_per_rev;
    float w[4];
    for (unsigned i = 0u; i < 4u; ++i) w[i] = (float)c->sign[i] * (float)delta_pulses[i] * mm_per_pulse;
    const float forward = 0.25f * (w[0] + w[1] + w[2] + w[3]);
    const float left = 0.25f * (-w[0] + w[1] + w[2] - w[3]);
    out->dx_mm = -left * c->lateral_scale;
    out->dy_mm = forward;
    out->dyaw_rad = 0.25f * (-w[0] + w[1] - w[2] + w[3]) / c->half_span_mm;
}

void Mecanum_DeltaToPulses(const MecanumConfig *c, const BodyDelta *delta, int32_t pulses[4])
{
    float wheel[4];
    rolling(delta->dy_mm, -delta->dx_mm / c->lateral_scale, c->half_span_mm * delta->dyaw_rad, wheel);
    const float pulses_per_mm = c->pulses_per_rev / (TWO_PI * c->radius_mm);
    for (unsigned i = 0u; i < 4u; ++i) pulses[i] = (int32_t)lroundf((float)c->sign[i] * wheel[i] * pulses_per_mm);
}
