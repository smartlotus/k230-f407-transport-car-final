/* Host checks for the motor frame codec and the mecanum kinematics. */
#include "mecanum.h"
#include "zdt_frame.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const MecanumConfig car = {34.0f, 221.0f, 3200.0f, {1, -1, 1, -1}, 1.0f};

static void frames(void)
{
    uint8_t out[16];
    /* Golden bytes transmitted by the legacy firmware (tests/motor_uart_host.c). */
    const uint8_t wheel[] = {1, 0xF6, 0, 0, 100, 0, 0, 0x6B};
    const uint8_t yaw[] = {5, 0xFD, 1, 0, 150, 200, 0, 0, 0, 42, 1, 0, 0x6B};
    assert(Zdt_EncodeSpeed(1, -100.0f, 0, false, out, sizeof(out)) == sizeof(wheel) && !memcmp(out, wheel, sizeof(wheel)));
    assert(Zdt_EncodePosition(5, 42, 150, 200, true, false, out, sizeof(out)) == sizeof(yaw) && !memcmp(out, yaw, sizeof(yaw)));
    assert(Zdt_EncodeSpeed(2, 9000.0f, 7, true, out, sizeof(out)) == 8u);
    assert(out[2] == 1 && out[3] == (3000 >> 8) && out[4] == (3000 & 0xFF) && out[5] == 7 && out[6] == 1);
    assert(Zdt_EncodeSpeed(3, 0.4f, 0, false, out, sizeof(out)) == 8u && out[2] == 1 && out[4] == 0);
    assert(!Zdt_EncodeSpeed(0, 10.0f, 0, false, out, sizeof(out)));
    assert(!Zdt_EncodeSpeed(1, NAN, 0, false, out, sizeof(out)));
    assert(!Zdt_EncodeSpeed(1, 10.0f, 0, false, out, 7u));
    assert(Zdt_EncodePosition(6, -70000, 300, 0, false, true, out, sizeof(out)) == 13u);
    assert(out[2] == 0 && out[6] == 0 && out[7] == 1 && out[8] == 0x11 && out[9] == 0x70 && out[10] == 0 && out[11] == 1);
    assert(Zdt_EncodePosition(6, INT32_MIN, 300, 0, false, false, out, sizeof(out)) == 13u && out[6] == 0x80 && out[9] == 0);
    assert(!Zdt_EncodePosition(6, 1, 3001, 0, false, false, out, sizeof(out)));
    const uint8_t report[] = {0x11, 0x18, 0x36, 0, 20, 0x6B};
    assert(Zdt_EncodeAutoReport(20, out, sizeof(out)) == sizeof(report) && !memcmp(out, report, sizeof(report)));
    assert(!Zdt_EncodeAutoReport(0, out, sizeof(out)));
    int32_t pulses = 0;
    const uint8_t plus[] = {0x36, 0, 0x00, 0x01, 0x11, 0x70, 0x6B}, minus[] = {0x36, 1, 0, 0, 0, 42, 0x6B};
    assert(Zdt_ParsePositionReport(plus, sizeof(plus), &pulses) && pulses == 70000);
    assert(Zdt_ParsePositionReport(minus, sizeof(minus), &pulses) && pulses == -42);
    uint8_t bad[7];
    memcpy(bad, plus, 7); bad[6] = 0;    assert(!Zdt_ParsePositionReport(bad, 7, &pulses));
    memcpy(bad, plus, 7); bad[0] = 0x35; assert(!Zdt_ParsePositionReport(bad, 7, &pulses));
    memcpy(bad, plus, 7); bad[1] = 2;    assert(!Zdt_ParsePositionReport(bad, 7, &pulses));
    memcpy(bad, plus, 7); bad[2] = 0x80; assert(!Zdt_ParsePositionReport(bad, 7, &pulses));
    assert(!Zdt_ParsePositionReport(plus, 6, &pulses));
}

static void kinematics(void)
{
    float rpm[4];
    assert(Mecanum_ConfigValid(&car));
    MecanumConfig broken = car;
    broken.sign[2] = 0;
    assert(!Mecanum_ConfigValid(&broken));
    broken = car; broken.pulses_per_rev = 0.0f;
    assert(!Mecanum_ConfigValid(&broken));
    /* Forward: all wheels roll forward; right-side motors are mounted mirrored. */
    Mecanum_Inverse(&car, &(BodyTwist){0.0f, 100.0f, 0.0f}, rpm);
    const float expect = 100.0f * 60.0f / (6.2831853f * 34.0f);
    assert(fabsf(rpm[0] - expect) < 1e-3f && fabsf(rpm[1] + expect) < 1e-3f &&
           fabsf(rpm[2] - expect) < 1e-3f && fabsf(rpm[3] + expect) < 1e-3f);
    /* Same wheel pattern as the legacy Chassis.c (vx forward, vy left, vw counter-clockwise). */
    const float vf = 80.0f, vl = -30.0f, vw = 0.4f, k = car.half_span_mm, s = 60.0f / (6.2831853f * 34.0f);
    Mecanum_Inverse(&car, &(BodyTwist){-vl, vf, vw}, rpm);
    assert(fabsf(rpm[0] - (vf - vl - k * vw) * s) < 1e-2f && fabsf(rpm[1] + (vf + vl + k * vw) * s) < 1e-2f &&
           fabsf(rpm[2] - (vf + vl - k * vw) * s) < 1e-2f && fabsf(rpm[3] + (vf - vl + k * vw) * s) < 1e-2f);
    /* Strafe right: front-left and rear-right roll forward, the other two backward. */
    Mecanum_Inverse(&car, &(BodyTwist){100.0f, 0.0f, 0.0f}, rpm);
    assert(rpm[0] > 0 && rpm[1] > 0 && rpm[2] < 0 && rpm[3] < 0);
    /* Displacement -> pulses -> displacement returns the input. */
    const BodyDelta moves[] = {{0, 1000, 0}, {1000, 0, 0}, {0, 0, 1.5707963f}, {-37.5f, 12.25f, -0.31f}, {0, 0, 0}};
    for (unsigned i = 0u; i < sizeof(moves) / sizeof(moves[0]); ++i) {
        int32_t pulses[4];
        BodyDelta back;
        Mecanum_DeltaToPulses(&car, &moves[i], pulses);
        Mecanum_Forward(&car, pulses, &back);
        assert(fabsf(back.dx_mm - moves[i].dx_mm) < 0.1f && fabsf(back.dy_mm - moves[i].dy_mm) < 0.1f &&
               fabsf(back.dyaw_rad - moves[i].dyaw_rad) < 0.001f);
    }
    /* One wheel revolution forward on every wheel advances one circumference. */
    BodyDelta one;
    Mecanum_Forward(&car, (int32_t[4]){3200, -3200, 3200, -3200}, &one);
    assert(fabsf(one.dy_mm - 6.2831853f * 34.0f) < 0.01f && fabsf(one.dx_mm) < 1e-3f && fabsf(one.dyaw_rad) < 1e-6f);
    /* Integrating the commanded rpm for one second reproduces the commanded twist. */
    const BodyTwist twist = {60.0f, -140.0f, 0.35f};
    int32_t step[4];
    Mecanum_Inverse(&car, &twist, rpm);
    for (unsigned i = 0u; i < 4u; ++i) step[i] = (int32_t)lroundf(rpm[i] / 60.0f * car.pulses_per_rev);
    Mecanum_Forward(&car, step, &one);
    assert(fabsf(one.dx_mm - 60.0f) < 0.2f && fabsf(one.dy_mm + 140.0f) < 0.2f && fabsf(one.dyaw_rad - 0.35f) < 0.002f);

    /* RB-3 lateral scale: forward multiplies dx, inverse/delta divide the sideways term. */
    MecanumConfig lat = car;
    lat.lateral_scale = 0.9f;
    /* Hand-computed: strafe-right ideal 100 mm/s -> left = -vx/lat; wheel
     * frame rolls [+, -, -, +], the mirrored right side flips motor rpm. */
    Mecanum_Inverse(&lat, &(BodyTwist){100.0f, 0.0f, 0.0f}, rpm);
    const float lx = 100.0f / 0.9f * s;
    assert(fabsf(rpm[0] - lx) < 1e-2f && fabsf(rpm[1] - lx) < 1e-2f &&
           fabsf(rpm[2] + lx) < 1e-2f && fabsf(rpm[3] + lx) < 1e-2f);
    /* Forward: one signed revolution on every wheel decodes to one
     * circumference of sideways travel times the scale; dy unaffected. */
    Mecanum_Forward(&lat, (int32_t[4]){3200, 3200, -3200, -3200}, &one);
    assert(fabsf(one.dx_mm - 0.9f * 6.2831853f * 34.0f) < 0.02f && fabsf(one.dy_mm) < 1e-3f);
    /* Round trip at non-unit scale returns the input. */
    {
        int32_t pulses[4];
        BodyDelta back;
        const BodyDelta mv = {250.0f, 1000.0f, 0.0f};
        Mecanum_DeltaToPulses(&lat, &mv, pulses);
        Mecanum_Forward(&lat, pulses, &back);
        assert(fabsf(back.dx_mm - mv.dx_mm) < 0.2f && fabsf(back.dy_mm - mv.dy_mm) < 0.2f);
    }
    /* Range: 0.5..1.5 accepted, outside rejected. */
    broken = car; broken.lateral_scale = 0.5f;  assert(Mecanum_ConfigValid(&broken));
    broken = car; broken.lateral_scale = 1.5f;  assert(Mecanum_ConfigValid(&broken));
    broken = car; broken.lateral_scale = 0.49f; assert(!Mecanum_ConfigValid(&broken));
    broken = car; broken.lateral_scale = 1.51f; assert(!Mecanum_ConfigValid(&broken));
    broken = car; broken.lateral_scale = 0.0f;  assert(!Mecanum_ConfigValid(&broken));
}

int main(void)
{
    frames();
    kinematics();
    puts("PASS zdt frames and mecanum kinematics");
    return 0;
}
