/* Build the planned path from the current board config and drive its return
 * commands through the ordinary follower with ideal host pose feedback. */
#include "car_config.h"
#include "follower.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEG 0.017453292519943295f

static NavigationRoute route;
static NavigationReturn home;
static CarConfig cfg;

static void print_pose(const char *kind, unsigned index, NavigationPose p)
{
    printf("%s %u %.5f %.5f %.5f\n", kind, index, (double)p.x_mm, (double)p.y_mm, (double)p.yaw_deg);
}

int main(int argc, char **argv)
{
    if (argc != 7) return 2;
    const int zone = atoi(argv[1]), stage = atoi(argv[2]), grid_count = atoi(argv[3]);
    const uint8_t grids[] = {3u, 7u};
    const float raw_dx = strtof(argv[4], NULL);
    const char *fault = argv[5];
    const bool simulate = atoi(argv[6]) != 0;
    if (zone < 1 || zone > 2 || stage < 0 || stage >= PP_MAX_STAGES - 1 ||
        grid_count < 0 || grid_count > 2) return 2;
    CarConfig_Default(&cfg);
    PathPlan_Config *field = &cfg.field[zone - 1];
    if (!strcmp(fault, "unaudited"))
        memset(field->turn_clearance_mm, 0, sizeof(field->turn_clearance_mm));
    if (!Navigation_Build(&route, field, true, grids, (uint8_t)grid_count, raw_dx)) return 3;
    NavigationPose stop = route.points[stage][route.count[stage] - 1u];
    NavigationReturnBudget budget = {
        .speed_mm_s = 200.0f, .accel_mm_s2 = 400.0f,
        .turn_deg_s = 45.0f, .turn_accel_deg_s2 = 135.0f,
        .waypoint_allowance_ms = 300u, .segment_allowance_ms = 2000u,
        .reserve_ms = 3000u
    };
    if (!strcmp(fault, "wrong-dock")) stop.x_mm += 100.0f;
    if (!strcmp(fault, "moving-heading")) stop.yaw_deg += 25.0f;
    if (!strcmp(fault, "nonfinite")) route.points[0][0].y_mm = NAN;
    if (!strcmp(fault, "missing-stage")) route.count[0] = 0u;
    if (!strcmp(fault, "distinct-park")) field->start.park_y_mm += 1.0f;
    if (!strcmp(fault, "wrong-zone")) field->start.zone = zone == 1 ? 2u : 1u;
    if (!strcmp(fault, "stale-route")) route.failed_stage = 7u;
    if (!strcmp(fault, "zero-speed")) budget.speed_mm_s = 0.0f;
    if (!strcmp(fault, "overflow")) budget.reserve_ms = UINT32_MAX;
    if (!strcmp(fault, "half-turn")) route.points[0][0].yaw_deg = 180.0f;
    const uint8_t completed = !strcmp(fault, "finished") ? PP_MAX_STAGES - 1u : (uint8_t)stage;

    home.count = 99u;
    home.eta_ms = 99u;
    if (!Navigation_BuildReturn(&home, &route, &field->start, completed, &stop, &budget)) {
        printf("REJECT %u %u %u\n", home.count, (unsigned)home.eta_ms, route.turn_fallbacks);
        return 0;
    }
    printf("BUDGET %u %u\n", home.count, (unsigned)home.eta_ms);
    print_pose("INITIAL", 0u, route.initial);
    for (uint8_t s = 0u; s <= completed; ++s)
        for (uint8_t n = 0u; n < route.count[s]; ++n)
            print_pose("FORWARD", s, route.points[s][n]);

    for (uint8_t i = 0u; i < home.count; ++i) {
        const NavigationReturnSegment *segment = &home.segments[i];
        print_pose("FROM", i, segment->start);
        for (uint8_t n = 0u; n < segment->count; ++n)
            print_pose("RETURN", i, segment->points[n]);
    }
    if (!simulate) return 0;

    Follower follower;
    cfg.follower.cruise_mm_s = budget.speed_mm_s;
    cfg.follower.accel_mm_s2 = budget.accel_mm_s2;
    cfg.follower.turn_rad_s = budget.turn_deg_s * DEG;
    cfg.follower.turn_accel_rad_s2 = budget.turn_accel_deg_s2 * DEG;
    cfg.follower.fine_stop = false; /* No motor-relative port in this fixture. */
    Follow_Init(&follower, &cfg.follower);
    Pose2 est = {stop.x_mm, stop.y_mm, stop.yaw_deg * DEG};
    uint32_t now = 0u;
    for (uint8_t i = 0u; i < home.count; ++i) {
        const NavigationReturnSegment *s = &home.segments[i];
        const Pose2 start = {s->start.x_mm, s->start.y_mm, s->start.yaw_deg * DEG};
        if (!Follow_Begin(&follower, s->points, s->count, start)) return 4;
        while (Follow_State(&follower) != FOLLOW_DONE && now <= home.eta_ms) {
            FollowOutput out;
            now += 10u;
            Follow_Step(&follower, now, 0.01f, est, budget.speed_mm_s, true, false, false, &out);
            const float c = cosf(est.yaw_rad), sn = sinf(est.yaw_rad);
            est.x_mm += 0.01f * (c * out.twist.vx_mm_s - sn * out.twist.vy_mm_s);
            est.y_mm += 0.01f * (sn * out.twist.vx_mm_s + c * out.twist.vy_mm_s);
            est.yaw_rad += 0.01f * out.twist.yaw_rate_rad_s;
            if (now % 50u == 0u || Follow_State(&follower) == FOLLOW_DONE)
                print_pose("TRACE", now, (NavigationPose){est.x_mm, est.y_mm, est.yaw_rad / DEG});
        }
        if (Follow_State(&follower) != FOLLOW_DONE) return 5;
    }
    print_pose("END", now, (NavigationPose){est.x_mm, est.y_mm, est.yaw_rad / DEG});
    return 0;
}
