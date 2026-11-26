/* Line-driven host for odometry + localizer prediction.
 * R x y yaw sigma_mm sigma_rad now   reset
 * G ms rate                          gyro sample (raw rad/s)
 * W ms p0 p1 p2 p3                   accumulated wheel pulses
 * S now normal clearance             validity state
 * P                                  pose, covariance diagonal, bias, flags
 * A ms                               pose at a past time
 * Y gyro_scale                       re-init with this gyro scale */
#include "localizer.h"
#include "odometry.h"
#include <stdio.h>

static const MecanumConfig wheels = {34.0f, 221.0f, 3200.0f, {1, -1, 1, -1}, 1.0f};
static const LocConfig config = {.k_along = .02f, .k_cross = .03f, .k_strafe = .10f, .k_gyro = .01f, .k_time_rad_s = .0005f,
    .q0_mm = .2f, .slip_rad = .02f, .slip_scale = 4.0f, .still_rate_rad_s = .01f, .still_ms = 200u,
    .bias_gain = .02f, .sensor_timeout_ms = 100u, .ok_fraction = .5f, .degraded_fraction = .85f,
    .gyro_scale = 1.0f};

int main(void)
{
    static Localizer loc;
    static Odometry odom;
    char line[256];
    Loc_Init(&loc, &config);
    Odom_Reset(&odom);
    while (fgets(line, sizeof(line), stdin)) {
        float a, b, c, d, e;
        unsigned ms;
        long p[4];
        if (sscanf(line, "Y %f", &a) == 1) {
            loc.cfg.gyro_scale = a;
            puts("ok");
        } else if (sscanf(line, "R %f %f %f %f %f %u", &a, &b, &c, &d, &e, &ms) == 6) {
            Loc_Reset(&loc, (Pose2){a, b, c}, d, e, ms);
            Odom_Reset(&odom);
            puts("ok");
        } else if (sscanf(line, "G %u %f", &ms, &a) == 2) {
            Loc_Gyro(&loc, ms, a);
            puts("ok");
        } else if (sscanf(line, "W %u %ld %ld %ld %ld", &ms, &p[0], &p[1], &p[2], &p[3]) == 5) {
            const int32_t pulses[4] = {(int32_t)p[0], (int32_t)p[1], (int32_t)p[2], (int32_t)p[3]};
            BodyDelta delta;
            const bool usable = Odom_Delta(&odom, &wheels, pulses, 4000, &delta);
            Loc_Predict(&loc, ms, &delta);
            printf("%d %lu\n", usable, (unsigned long)odom.jumps);
        } else if (sscanf(line, "S %u %f %f", &ms, &a, &b) == 3) {
            printf("%d\n", (int)Loc_State(&loc, ms, a, b));
        } else if (sscanf(line, "K %f", &a) == 1) {
            loc.cfg.k_strafe = a;
            puts("ok");
        } else if (line[0] == 'P') {
            printf("%.6f %.6f %.8f %.6f %.6f %.10f %.8f %d %d %d\n", (double)loc.pose.x_mm, (double)loc.pose.y_mm,
                   (double)loc.pose.yaw_rad, (double)loc.P[0][0], (double)loc.P[1][1], (double)loc.P[2][2],
                   (double)loc.gyro_bias, loc.stationary, loc.slip, loc.wheels_still);
        } else if (sscanf(line, "A %u", &ms) == 1) {
            Pose2 pose;
            if (Loc_PoseAt(&loc, ms, &pose)) printf("%.6f %.6f %.8f\n", (double)pose.x_mm, (double)pose.y_mm, (double)pose.yaw_rad);
            else puts("-");
        } else return 2;
        fflush(stdout);
    }
    return ferror(stdin) ? 1 : 0;
}
