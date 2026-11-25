#include "IMU.h"
#include "PoseLink.h"
#include <string.h>
#include <stdio.h>

typedef struct {
    PoseFusion filter;
    VisionLink link;
} TestRig;

static TestRig rigs[2];

int host_reset(unsigned id, uint32_t now, float x, float y, float yaw)
{
    TestRig *r = &rigs[id];
    VisionLink_Init(&r->link);
    PoseFusion_Reset(&r->filter, now, x, y, yaw);
    VisionControl command;
    if (!VisionLink_PrepareControl(&r->link, now, &command)) return 0;
    VisionLink_ControlStarted(&r->link, &command, now);
    return 1;
}

int host_imu(unsigned id, uint32_t now, float ax, float ay, float rate, int stationary)
{
    const PoseImuSample sample = {now, ax, ay, rate, stationary != 0};
    return PoseFusion_Predict(&rigs[id].filter, &sample);
}

int host_feed(unsigned id, uint32_t now, const char *frame)
{
    TestRig *r = &rigs[id];
    VisionLink_Feed(&r->link, (const uint8_t *)frame, strlen(frame), now);
    if (!r->link.diagnostics.peer_alive) return 0;
    return PoseFusion_FieldFix(&r->filter, &r->link.diagnostics.field_pose, 402u, now);
}

int host_read(unsigned id, uint32_t now, float out[5])
{
    const PoseFusion *f = &rigs[id].filter;
    const PoseState p = f->history[f->newest];
    out[0] = p.x_m;
    out[1] = p.y_m;
    out[2] = p.yaw_rad;
    out[3] = p.vx_mps;
    out[4] = p.vy_mps;
    PoseState valid;
    return PoseFusion_Get(f, now, &valid) ? 1 : 0;
}

int host_calibration(void)
{
    ImuCalibration cal = {{0.f, -1.f, 0.f, 1.f, 0.f, 0.f, 0.f, 0.f, 1.f}, {0.f, .04f, 0.f}, {0.f, 0.f, .02f}};
    const float accel[] = {1.0f, .04f, 9.80665f};
    const float gyro[] = {0.f, 0.f, .07f};
    const float gravity[] = {0.f, 0.f, 9.80665f};
    PoseImuSample sample;
    if (!IMU_Convert(&cal, 50u, accel, gyro, gravity, false, &sample) ||
        sample.ms != 50u || sample.ax_mps2 != 0.f || sample.ay_mps2 != 1.f ||
        !(sample.yaw_rate_rad_s > .049f && sample.yaw_rate_rad_s < .051f)) return 0;
    cal.body_from_sensor[8] = -1.f;
    return !IMU_Convert(&cal, 51u, accel, gyro, gravity, false, &sample);
}

int main(void)
{
    if (!host_calibration()) return 1;
    char line[768];
    while (fgets(line, sizeof(line), stdin)) {
        unsigned id, now;
        int offset = 0, stop;
        float x, y, yaw;
        if (sscanf(line + 1, "%u %u %n", &id, &now, &offset) != 2 || id > 1u) return 2;
        const char *data = line + 1 + offset;
        switch (line[0]) {
        case 'R':
            if (sscanf(data, "%f %f %f", &x, &y, &yaw) != 3) return 2;
            printf("%d\n", host_reset(id, now, x, y, yaw));
            break;
        case 'I':
            if (sscanf(data, "%f %f %f %d", &x, &y, &yaw, &stop) != 4) return 2;
            printf("%d\n", host_imu(id, now, x, y, yaw, stop));
            break;
        case 'F':
            printf("%d\n", host_feed(id, now, data));
            break;
        case 'G': {
            float state[5];
            const int valid = host_read(id, now, state);
            printf("%d %.9g %.9g %.9g %.9g %.9g\n", valid,
                   (double)state[0], (double)state[1], (double)state[2],
                   (double)state[3], (double)state[4]);
            break;
        }
        default:
            return 3;
        }
        fflush(stdout);
    }
    return ferror(stdin) ? 1 : 0;
}
