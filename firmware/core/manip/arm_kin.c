#include "arm_kin.h"
#include <math.h>

void Arm_Tcp(const ArmGeom *g, float theta_rad, float slide_mm, float out_xy[2])
{
    const float r = g->r_cam_mm + g->tcp_out_mm + slide_mm;
    const float s = sinf(theta_rad), c = cosf(theta_rad);
    out_xy[0] = g->pivot_x_mm - r * s + g->tcp_lat_mm * c;
    out_xy[1] = g->pivot_y_mm + r * c + g->tcp_lat_mm * s;
}

ArmSolveStatus Arm_Solve(const ArmGeom *g, const ArmReach *reach,
                         const float target_xy[2], float *theta_rad,
                         float *slide_mm, float base_move_xy[2])
{
    const float dx = target_xy[0] - g->pivot_x_mm;
    const float dy = target_xy[1] - g->pivot_y_mm;
    const float rho2 = dx * dx + dy * dy;
    const float lat2 = g->tcp_lat_mm * g->tcp_lat_mm;
    const float r = sqrtf(fmaxf(0.0f, rho2 - lat2));
    const float theta = remainderf(atan2f(dy, dx) - atan2f(r, g->tcp_lat_mm),
                                   6.28318530717958647692f);
    const float slide = r - g->r_cam_mm - g->tcp_out_mm;
    ArmSolveStatus status;
    *theta_rad = theta;
    *slide_mm = slide;
    if (rho2 <= lat2) {
        status = ARM_TOO_CLOSE;
    } else if (theta < reach->yaw_min_rad || theta > reach->yaw_max_rad) {
        status = ARM_YAW_LIMIT;
    } else if (slide < reach->slide_min_mm) {
        status = ARM_SLIDE_SHORT;
    } else if (slide > reach->slide_max_mm) {
        status = ARM_SLIDE_LONG;
    } else {
        status = ARM_OK;
        base_move_xy[0] = 0.0f;
        base_move_xy[1] = 0.0f;
        return status;
    }
    {
        /* Clamp theta into travel, slide to mid-travel, q = TCP there;
         * moving the chassis by p - q lands the target mid-travel. */
        const float tc = fminf(reach->yaw_max_rad, fmaxf(reach->yaw_min_rad, theta));
        const float sm = 0.5f * (reach->slide_min_mm + reach->slide_max_mm);
        float q[2];
        Arm_Tcp(g, tc, sm, q);
        base_move_xy[0] = target_xy[0] - q[0];
        base_move_xy[1] = target_xy[1] - q[1];
    }
    return status;
}

bool Arm_TcpPixel(const ArmGeom *g, const CameraModel *cam,
                  const CameraArm *cam_arm, float theta_rad, float height_mm,
                  float slide_mm, float plane_z_mm, float out_uv[2],
                  bool *inside)
{
    CameraView view = {theta_rad, height_mm};
    float tcp[2];
    Arm_Tcp(g, theta_rad, slide_mm, tcp);
    return Cam_BodyToPixel(cam, cam_arm, &view, tcp[0], tcp[1], plane_z_mm,
                           out_uv, inside);
}
