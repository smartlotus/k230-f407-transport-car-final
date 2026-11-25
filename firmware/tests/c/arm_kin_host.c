/* arm_kin_host.c — differential-test harness for manip/arm_kin.c.
 *
 * stdin: u32 n_cases, then per case:
 *   u8 op + 3 pad bytes
 *   6 f32 ArmGeom  (pivot_x,pivot_y,r_cam,tcp_out,tcp_lat,tcp_below)
 *   4 f32 ArmReach (yaw_min,yaw_max,slide_min,slide_max)
 *   15 f32 CameraModel (fx,fy,cx,cy,k1,k2,mount[9])
 *   4 f32 CameraArm  (pivot_x,pivot_y,radius,lateral)
 *   6 f32 inputs    (solve: tx,ty; tcp: theta,slide; pixel: theta,height,slide,plane_z)
 * ops: 0 tcp, 1 solve, 2 tcp_pixel
 * stdout per case: u32 ok, u32 inside, 6 f32 results.
 */
#include "arm_kin.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t ru32(void)
{
    uint32_t v;
    if (fread(&v, 4, 1, stdin) != 1) return 0;
    return v;
}

static float rf32(void)
{
    uint32_t v = ru32();
    float f;
    memcpy(&f, &v, 4);
    return f;
}

static void wf32(float f)
{
    uint32_t v;
    memcpy(&v, &f, 4);
    fwrite(&v, 4, 1, stdout);
}

int main(void)
{
    const uint32_t n = ru32();
    for (uint32_t i = 0; i < n; ++i) {
        uint8_t op[4];
        if (fread(op, 4, 1, stdin) != 1) return 2;
        ArmGeom g;
        ArmReach reach;
        CameraModel m;
        CameraArm cam_arm;
        float in[6];
        g.pivot_x_mm = rf32(); g.pivot_y_mm = rf32();
        g.r_cam_mm = rf32(); g.tcp_out_mm = rf32();
        g.tcp_lat_mm = rf32(); g.tcp_below_mm = rf32();
        reach.yaw_min_rad = rf32(); reach.yaw_max_rad = rf32();
        reach.slide_min_mm = rf32(); reach.slide_max_mm = rf32();
        m.fx = rf32(); m.fy = rf32(); m.cx = rf32(); m.cy = rf32();
        m.k1 = rf32(); m.k2 = rf32();
        for (unsigned k = 0; k < 9; ++k) m.mount[k] = rf32();
        cam_arm.pivot_x_mm = rf32(); cam_arm.pivot_y_mm = rf32();
        cam_arm.radius_mm = rf32(); cam_arm.lateral_mm = rf32();
        for (unsigned k = 0; k < 6; ++k) in[k] = rf32();

        uint32_t ok = 1, inside = 0;
        float r[6] = {0, 0, 0, 0, 0, 0};
        switch (op[0]) {
        case 0:
            Arm_Tcp(&g, in[0], in[1], r);
            break;
        case 1: {
            float target[2] = {in[0], in[1]};
            float theta, slide, base[2];
            r[0] = (float)Arm_Solve(&g, &reach, target, &theta, &slide, base);
            r[1] = theta; r[2] = slide; r[3] = base[0]; r[4] = base[1];
            break;
        }
        case 2: {
            float uv[2];
            bool in_flag = false;
            ok = Arm_TcpPixel(&g, &m, &cam_arm, in[0], in[1], in[2], in[3],
                              uv, &in_flag) ? 1u : 0u;
            inside = in_flag ? 1u : 0u;
            r[0] = uv[0]; r[1] = uv[1];
            break;
        }
        default:
            return 3;
        }
        fwrite(&ok, 4, 1, stdout);
        fwrite(&inside, 4, 1, stdout);
        for (unsigned k = 0; k < 6; ++k) wf32(r[k]);
    }
    return 0;
}
