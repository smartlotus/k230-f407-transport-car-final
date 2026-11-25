#ifndef TRANSPORT_CAMERA_H
#define TRANSPORT_CAMERA_H

#include <stdbool.h>

/* Camera model contract: docs/contracts/camera-model.md.
 * Frames: N field, B body, A arm (rotates with the turret), C camera.
 * Lengths mm, angles rad, pixels on the 640x360 source image. */
typedef struct { float fx, fy, cx, cy, k1, k2; float mount[9]; } CameraModel;
typedef struct { float pivot_x_mm, pivot_y_mm, radius_mm, lateral_mm; } CameraArm;
typedef struct { float theta_rad, height_mm; } CameraView;

bool Cam_Valid(const CameraModel *m);
bool Cam_Undistort(const CameraModel *m, float u, float v, float *xn, float *yn);
void Cam_Distort(const CameraModel *m, float xn, float yn, float *u, float *v);
void Cam_LensBody(const CameraArm *arm, const CameraView *view, float out_xy[2]);
bool Cam_PixelToBody(const CameraModel *m, const CameraArm *arm, const CameraView *view,
                     float u, float v, float plane_z_mm, float out_xy[2]);
bool Cam_PixelToBodyJac(const CameraModel *m, const CameraArm *arm, const CameraView *view,
                        float u, float v, float plane_z_mm, float out_xy[2], float jac[4]);
bool Cam_BodyToPixel(const CameraModel *m, const CameraArm *arm, const CameraView *view,
                     float x_mm, float y_mm, float plane_z_mm, float out_uv[2], bool *inside);

#endif
