/* Host checks for the trapezoid speed profile. */
#include "profile.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DT 0.01f
#define K 6.0f

static void accel_cruise_brake(void)
{
    /* accel=500 mm/s^2, cap=250, end=0, long remaining: ramps at 5 mm/s per step. */
    float v = 0.0f;
    for (int i = 0; i < 50; ++i) {
        const float next = Profile_Speed(v, 5000.0f, 250.0f, 500.0f, 0.0f, 0.0f, DT);
        assert(fabsf(next - v - 5.0f) < 1e-4f);
        v = next;
    }
    /* cruise: capped at 250, never above previous + accel*dt. */
    v = Profile_Speed(250.0f, 5000.0f, 250.0f, 500.0f, 0.0f, 0.0f, DT);
    assert(fabsf(v - 250.0f) < 1e-4f);
    /* brake: with 100 mm left and end 0, speed <= sqrt(2*500*100) ~ 316 -> still cap;
     * tighter: 20 mm left -> sqrt(20000) ~ 141.4. */
    v = Profile_Speed(250.0f, 20.0f, 250.0f, 500.0f, 0.0f, 0.0f, DT);
    assert(v <= sqrtf(2.0f * 500.0f * 20.0f) + 1e-3f);
    assert(v < 250.0f);
    /* never further than remaining in one step when end_speed is 0. */
    v = Profile_Speed(10.0f, 0.05f, 250.0f, 500.0f, 0.0f, 0.0f, DT);
    assert(v <= 0.05f / DT + 1e-3f);
}

static void cap_drop_and_zero(void)
{
    /* cap drops 250 -> 100: decelerate at accel, not below prev - accel*dt,
     * unless the brake distance demands less. */
    float v = 250.0f;
    v = Profile_Speed(v, 5000.0f, 100.0f, 500.0f, 0.0f, 0.0f, DT);
    assert(v >= 250.0f - 5.0f - 1e-4f && v < 250.0f);
    /* converges to the new cap */
    for (int i = 0; i < 100 && v > 100.5f; ++i)
        v = Profile_Speed(v, 5000.0f, 100.0f, 500.0f, 0.0f, 0.0f, DT);
    assert(v <= 100.5f);
    /* brake distance wins over the decel floor: tiny remaining forces a slow speed
     * even though previous - accel*dt would allow more. */
    v = Profile_Speed(250.0f, 1.0f, 100.0f, 500.0f, 0.0f, 0.0f, DT);
    assert(v <= sqrtf(2.0f * 500.0f * 1.0f) + 1e-3f);
    /* cap 0 stops immediately regardless of previous speed. */
    assert(Profile_Speed(250.0f, 5000.0f, 0.0f, 500.0f, 0.0f, 0.0f, DT) == 0.0f);
}

static void end_speed(void)
{
    /* end_speed nonzero: profile settles at end_speed near the node. */
    float v = Profile_Speed(200.0f, 0.0f, 250.0f, 500.0f, 60.0f, 0.0f, DT);
    assert(fabsf(v - 60.0f) < 1e-3f);
    v = Profile_Speed(200.0f, 2.0f, 250.0f, 500.0f, 60.0f, 0.0f, DT);
    assert(v <= sqrtf(60.0f * 60.0f + 2.0f * 500.0f * 2.0f) + 1e-3f);
    /* accel from rest with a nonzero end speed still ramps. */
    v = Profile_Speed(0.0f, 10000.0f, 250.0f, 500.0f, 60.0f, 0.0f, DT);
    assert(fabsf(v - 5.0f) < 1e-4f);
}

static void stop_gain_curve(void)
{
    /* stop_k = 6 1/s, accel = 500: knee at accel/k^2 = 13.889 mm. */
    const float knee = 500.0f / (K * K);
    /* Inside the knee the brake speed is exactly k*rem (finite position gain).
     * previous is above the brake speed so the accel ramp does not mask it. */
    float v = Profile_Speed(250.0f, 2.0f, 250.0f, 500.0f, 0.0f, K, DT);
    assert(fabsf(v - K * 2.0f) < 1e-3f);
    v = Profile_Speed(250.0f, knee, 250.0f, 500.0f, 0.0f, K, DT);
    assert(fabsf(v - K * knee) < 1e-3f);
    /* Just outside the knee the sqrt branch gives the same value (C0). */
    v = Profile_Speed(250.0f, knee + 0.5f, 250.0f, 500.0f, 0.0f, K, DT);
    const float outer = sqrtf(2.0f * 500.0f * (knee + 0.5f) -
                              500.0f * 500.0f / (K * K));
    assert(fabsf(v - outer) < 1e-3f);
    /* The two branches meet at the knee: value continuity. */
    const float inner_at = K * knee;
    const float outer_at = sqrtf(2.0f * 500.0f * knee - 500.0f * 500.0f / (K * K));
    assert(fabsf(inner_at - outer_at) < 1e-2f);
    /* Slope continuity at the knee: outer derivative a/brake == k. */
    const float slope_outer = 500.0f / outer_at;
    assert(fabsf(slope_outer - K) < 0.05f);
    /* Deceleration along the curve never exceeds accel: walk the brake curve
     * inward at the curve speed and check |dv| <= accel*dt each step. The last
     * partial step that would cross rem = 0 is the node arrival, handled by
     * the follower, not the profile. */
    float rem = 200.0f, speed = 0.0f;
    for (int i = 0; i < 4000 && rem > 1e-4f; ++i) {
        speed = Profile_Speed(speed, rem, 250.0f, 500.0f, 0.0f, K, DT);
        rem -= speed * DT;              /* advance at the commanded speed */
        if (rem <= 0.0f) break;
        const float next = Profile_Speed(speed, rem, 250.0f, 500.0f, 0.0f, K, DT);
        /* The continuous curve decelerates at exactly accel; sampled-data
         * tracking overshoots by ~1%, inside the accel*dt*1.05 invariant. */
        assert(fabsf(next - speed) <= 500.0f * DT * 1.05f + 1e-3f);
    }
    assert(rem < 1.0f);
    /* end_speed > 0 keeps the legacy sqrt curve: stop_k is ignored there. */
    const float with_k = Profile_Speed(200.0f, 2.0f, 250.0f, 500.0f, 60.0f, K, DT);
    const float without_k = Profile_Speed(200.0f, 2.0f, 250.0f, 500.0f, 60.0f, 0.0f, DT);
    assert(fabsf(with_k - without_k) < 1e-6f);
    /* stop_k <= 0 is the legacy curve bit-for-bit at the same inputs. */
    const float legacy = sqrtf(2.0f * 500.0f * 1.4f);
    v = Profile_Speed(250.0f, 1.4f, 250.0f, 500.0f, 0.0f, 0.0f, DT);
    assert(fabsf(v - legacy) < 1e-3f);
}

int main(void)
{
    accel_cruise_brake();
    cap_drop_and_zero();
    end_speed();
    stop_gain_curve();
    puts("PASS profile speed");
    return 0;
}
