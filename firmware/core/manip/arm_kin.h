#ifndef TRANSPORT_ARM_KIN_H
#define TRANSPORT_ARM_KIN_H

#include <stdbool.h>
#include "camera.h"

/* Arm kinematics contract: docs/contracts/arm-kinematics.md.
 * Body frame B: pivot is the turret axis; u(theta) = (-sin, cos) is the arm
 * direction, n(theta) = (cos, sin) the lateral. Lengths mm, angles rad.
 * Single precision, no dynamic memory, no HAL. */

typedef struct {
    float pivot_x_mm, pivot_y_mm;   /* turret axis in the body frame */
    float r_cam_mm;                 /* axis to lens along the arm */
    float tcp_out_mm;               /* lens to TCP along the arm at s = 0 */
    float tcp_lat_mm;               /* TCP offset from the arm centreline */
    float tcp_below_mm;             /* TCP below the lens (grip height only) */
} ArmGeom;

typedef struct {
    float yaw_min_rad, yaw_max_rad;
    float slide_min_mm, slide_max_mm;
} ArmReach;

typedef enum {
    ARM_OK, ARM_TOO_CLOSE, ARM_YAW_LIMIT, ARM_SLIDE_SHORT, ARM_SLIDE_LONG
} ArmSolveStatus;

/* tcp_B = pivot + (r_cam + tcp_out + s) * u(theta) + tcp_lat * n(theta). */
void Arm_Tcp(const ArmGeom *g, float theta_rad, float slide_mm, float out_xy[2]);

/* Inverse for a body-frame target: always writes theta/slide (r clamped at 0
 * for TOO_CLOSE so the outputs stay finite); base_move is the chassis
 * translation that puts the target mid-travel, zero when ARM_OK. */
ArmSolveStatus Arm_Solve(const ArmGeom *g, const ArmReach *reach,
                         const float target_xy[2], float *theta_rad,
                         float *slide_mm, float base_move_xy[2]);

/* Pixel of the TCP's vertical projection onto the plane z = plane_z_mm.
 * theta_rad is the current turret angle; tcp_below does not enter. */
bool Arm_TcpPixel(const ArmGeom *g, const CameraModel *cam,
                  const CameraArm *cam_arm, float theta_rad, float height_mm,
                  float slide_mm, float plane_z_mm, float out_uv[2],
                  bool *inside);

#endif
