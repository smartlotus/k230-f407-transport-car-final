/* Drive a Follower along one straight node with a perfect synthetic pose and a
 * scripted speed cap; prints "step,speed" per tick for the python checks. */
#include "follower.h"
#include <math.h>
#include <stdio.h>

int main(void)
{
    FollowConfig cfg = {
        .cruise_mm_s = 250.0f, .accel_mm_s2 = 500.0f,
        .turn_rad_s = 1.0471976f, .turn_accel_rad_s2 = 3.1415927f,
        .via_mm = 20.0f, .via_rad = 0.0523599f,
        .dock_mm = 8.0f, .dock_rad = 0.0261799f,
        .arrive_mm = 2.0f, .arrive_rad = 0.0087266f,
        .k_cross = 3.0f, .kd_cross = 0.05f, .k_heading = 3.0f, .kd_heading = 0.05f,
        .cross_cap_mm_s = 80.0f, .stop_gain = 6.0f, .turn_stop_gain = 6.0f,
        .fine_stop = false,
        .fine_min_mm = 1.0f, .fine_min_rad = 0.0034907f, .fine_timeout_ms = 1500u};
    Follower f;
    Follow_Init(&f, &cfg);
    const NavigationPose nodes[1] = {{0.0f, 1000.0f, 0.0f}};
    Follow_Begin(&f, nodes, 1u, (Pose2){0.0f, 0.0f, 0.0f});
    Pose2 est = {0.0f, 0.0f, 0.0f};
    uint32_t now = 0;
    for (int i = 0; i < 4000; ++i) {
        /* cap: 250 -> 100 at t=8 s -> 0 at t=13 s -> 250 at t=16 s */
        const float cap = i < 800 ? 250.0f : (i < 1300 ? 100.0f : (i < 1600 ? 0.0f : 250.0f));
        FollowOutput out;
        now += 10u;
        Follow_Step(&f, now, 0.01f, est, cap, true, false, false, &out);
        const float sp = hypotf(out.twist.vx_mm_s, out.twist.vy_mm_s);
        printf("%d,%.4f\n", i, (double)sp);
        est.x_mm += out.twist.vx_mm_s * 0.01f;
        est.y_mm += out.twist.vy_mm_s * 0.01f;
        est.yaw_rad += out.twist.yaw_rate_rad_s * 0.01f;
        if (Follow_State(&f) == FOLLOW_DONE) break;
    }
    printf("END %u %.4f %.4f %.6f\n", (unsigned)Follow_State(&f),
           (double)est.x_mm, (double)est.y_mm, (double)est.yaw_rad);

    /* Heading-only node at 270 deg == -90 deg: the turn must take the short way.
     * Integrate |yaw rate|*dt; a missing wrap() would spin 270 deg the long way. */
    const NavigationPose turn_node[1] = {{0.0f, 0.0f, 270.0f}};
    Follow_Begin(&f, turn_node, 1u, (Pose2){0.0f, 0.0f, 0.0f});
    est = (Pose2){0.0f, 0.0f, 0.0f};
    now = 0;
    float rot = 0.0f;
    for (int i = 0; i < 4000; ++i) {
        FollowOutput out2;
        now += 10u;
        Follow_Step(&f, now, 0.01f, est, 250.0f, true, false, false, &out2);
        rot += fabsf(out2.twist.yaw_rate_rad_s) * 0.01f;
        est.x_mm += out2.twist.vx_mm_s * 0.01f;
        est.y_mm += out2.twist.vy_mm_s * 0.01f;
        est.yaw_rad += out2.twist.yaw_rate_rad_s * 0.01f;
        if (Follow_State(&f) == FOLLOW_DONE) break;
    }
    printf("TURNROT %.2f %u\n", (double)(rot * 180.0 / 3.141592653589793),
           (unsigned)Follow_State(&f));

    /* TURN with revoked authority: cap 250 for 2 s (yaw rate spins up), then
     * cap 0 for 1 s — the yaw rate must decay at turn_accel, the state must
     * stay TURN, and cap 250 must resume the turn to DONE. A 180 deg node
     * keeps the turn in progress across the whole scripted window. */
    const NavigationPose turn180[1] = {{0.0f, 0.0f, 180.0f}};
    Follow_Begin(&f, turn180, 1u, (Pose2){0.0f, 0.0f, 0.0f});
    est = (Pose2){0.0f, 0.0f, 0.0f};
    now = 0;
    float w_prev_out = 0.0f, w_max_step = 0.0f, w_rev_end = -1.0f;
    int revoked_seen = 0, resumed = 0;
    for (int i = 0; i < 4000; ++i) {
        const float cap2 = i < 200 ? 250.0f : (i < 300 ? 0.0f : 250.0f);
        FollowOutput out5;
        now += 10u;
        Follow_Step(&f, now, 0.01f, est, cap2, true, false, false, &out5);
        const float w = out5.twist.yaw_rate_rad_s;
        const float dw = fabsf(w - w_prev_out);
        /* During the cap-0 window the decel is bounded by turn_accel*dt = 0.0314;
         * outside it the profile bounds |dw| the same way. */
        if (dw > w_max_step) w_max_step = dw;
        if (cap2 <= 0.0f) {
            ++revoked_seen;
            w_rev_end = fabsf(w);   /* last revoked step: must have burned to ~0 */
            if (Follow_State(&f) != FOLLOW_TURN) { w_max_step = -1.0f; break; }
        } else if (revoked_seen && w != 0.0f) ++resumed;
        w_prev_out = w;
        est.x_mm += out5.twist.vx_mm_s * 0.01f;
        est.y_mm += out5.twist.vy_mm_s * 0.01f;
        est.yaw_rad += w * 0.01f;
        if (Follow_State(&f) == FOLLOW_DONE) break;
    }
    printf("TURNREV %.5f %.4f %d %d %u\n", (double)w_max_step,
           (double)w_rev_end, revoked_seen, resumed,
           (unsigned)Follow_State(&f));

    /* Two collinear segments whose node headings differ by 2 deg: the middle node
     * is a pass-through, so the commanded speed must stay near cruise through it. */
    const NavigationPose coll[2] = {{0.0f, 500.0f, 2.0f}, {0.0f, 1000.0f, 0.0f}};
    Follow_Begin(&f, coll, 2u, (Pose2){0.0f, 0.0f, 0.0f});
    est = (Pose2){0.0f, 0.0f, 0.0f};
    now = 0;
    int via_step = -1;
    for (int i = 0; i < 4000; ++i) {
        FollowOutput out3;
        now += 10u;
        Follow_Step(&f, now, 0.01f, est, 250.0f, true, false, false, &out3);
        const float sp3 = hypotf(out3.twist.vx_mm_s, out3.twist.vy_mm_s);
        printf("PASS,%d,%.4f\n", i, (double)sp3);
        if (via_step < 0 && Follow_Reached(&f) >= 1u) via_step = i;
        est.x_mm += out3.twist.vx_mm_s * 0.01f;
        est.y_mm += out3.twist.vy_mm_s * 0.01f;
        est.yaw_rad += out3.twist.yaw_rate_rad_s * 0.01f;
        if (Follow_State(&f) == FOLLOW_DONE) break;
    }
    printf("PASSVIA %d %u\n", via_step, (unsigned)Follow_State(&f));

    /* Re-approach must hold at the dock point, not at the previous node: teleport
     * the estimate 20 mm short with a 5 deg heading error while settling. */
    Follow_Begin(&f, nodes, 1u, (Pose2){0.0f, 0.0f, 0.0f});
    est = (Pose2){0.0f, 0.0f, 0.0f};
    now = 0;
    int teleported = 0;
    float max_dev = 0.0f;
    for (int i = 0; i < 6000; ++i) {
        FollowOutput out4;
        now += 10u;
        Follow_Step(&f, now, 0.01f, est, 250.0f, true, false, false, &out4);
        if (!teleported && Follow_State(&f) == FOLLOW_SETTLE) {
            est = (Pose2){0.0f, 980.0f, 0.0872665f};   /* 20 mm short, 5 deg off */
            teleported = 1;
        }
        if (teleported) {
            const float dev = hypotf(est.x_mm - 0.0f, est.y_mm - 1000.0f);
            if (dev > max_dev) max_dev = dev;
        }
        est.x_mm += out4.twist.vx_mm_s * 0.01f;
        est.y_mm += out4.twist.vy_mm_s * 0.01f;
        est.yaw_rad += out4.twist.yaw_rate_rad_s * 0.01f;
        if (Follow_State(&f) == FOLLOW_DONE) break;
    }
    printf("REAP %.3f %u\n", (double)max_dev, (unsigned)Follow_State(&f));
    return 0;
}
