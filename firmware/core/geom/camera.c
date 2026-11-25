#include "camera.h"
#include <math.h>

/* Contract docs/contracts/camera-model.md. Single precision, no dynamic
 * memory, no HAL. The mount matrix R_AC maps camera-frame vectors into the
 * arm frame (row-major 9 floats); it must be a rotation (rows orthonormal,
 * det +1, each within 1e-3). */

#define CAM_ROT_TOL 1e-3f
#define CAM_MIN_DOWN 0.2f     /* d_A.z must be < -0.2: the ray points down */
#define CAM_MIN_SCALE 0.2f    /* distortion scale must stay above this */
#define CAM_MIN_HEIGHT 20.0f  /* h - z_p >= 20 mm */
#define CAM_UNDISTORT_ITERS 8
#define CAM_UNDISTORT_RESID 1e-4f

static bool finite9(const float v[9])
{
    for (unsigned i = 0; i < 9; ++i)
        if (!isfinite(v[i])) return false;
    return true;
}

static float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static float det3(const float m[9])
{
    return m[0] * (m[4] * m[8] - m[5] * m[7])
         - m[1] * (m[3] * m[8] - m[5] * m[6])
         + m[2] * (m[3] * m[7] - m[4] * m[6]);
}

static bool mount_is_rotation(const float m[9])
{
    /* Rows pairwise orthogonal, unit length, determinant +1, all within
     * CAM_ROT_TOL of the ideal values. */
    for (unsigned i = 0; i < 3; ++i) {
        const float *ri = m + 3 * i;
        if (fabsf(sqrtf(dot3(ri, ri)) - 1.0f) > CAM_ROT_TOL) return false;
        for (unsigned j = i + 1; j < 3; ++j) {
            if (fabsf(dot3(ri, m + 3 * j)) > CAM_ROT_TOL) return false;
        }
    }
    return fabsf(det3(m) - 1.0f) <= CAM_ROT_TOL;
}

bool Cam_Valid(const CameraModel *m)
{
    if (!isfinite(m->fx) || !isfinite(m->fy) || m->fx <= 0.0f || m->fy <= 0.0f)
        return false;
    if (!isfinite(m->cx) || !isfinite(m->cy) || !isfinite(m->k1) || !isfinite(m->k2))
        return false;
    return finite9(m->mount) && mount_is_rotation(m->mount);
}

static float distort_scale(const CameraModel *m, float xn, float yn)
{
    const float r2 = xn * xn + yn * yn;
    return 1.0f + m->k1 * r2 + m->k2 * r2 * r2;
}

bool Cam_Undistort(const CameraModel *m, float u, float v, float *xn, float *yn)
{
    const float xd = (u - m->cx) / m->fx;
    const float yd = (v - m->cy) / m->fy;
    float x = xd, y = yd;
    for (unsigned i = 0; i < CAM_UNDISTORT_ITERS; ++i) {
        const float s = distort_scale(m, x, y);
        if (s <= CAM_MIN_SCALE) return false;
        x = xd / s;
        y = yd / s;
    }
    const float s = distort_scale(m, x, y);
    if (fabsf(x * s - xd) > CAM_UNDISTORT_RESID ||
        fabsf(y * s - yd) > CAM_UNDISTORT_RESID)
        return false;
    *xn = x;
    *yn = y;
    return true;
}

void Cam_Distort(const CameraModel *m, float xn, float yn, float *u, float *v)
{
    const float s = distort_scale(m, xn, yn);
    *u = m->fx * (xn * s) + m->cx;
    *v = m->fy * (yn * s) + m->cy;
}

void Cam_LensBody(const CameraArm *arm, const CameraView *view, float out_xy[2])
{
    const float ct = cosf(view->theta_rad), st = sinf(view->theta_rad);
    /* c_B = pivot + r_cam * u(theta) + e_lat * (cos, sin), u = (-sin, cos). */
    out_xy[0] = arm->pivot_x_mm - arm->radius_mm * st + arm->lateral_mm * ct;
    out_xy[1] = arm->pivot_y_mm + arm->radius_mm * ct + arm->lateral_mm * st;
}

static bool ray_to_plane(const CameraModel *m, const CameraArm *arm,
                         const CameraView *view, float u, float v,
                         float plane_z_mm, float out_xy[2])
{
    float xn, yn;
    if (!Cam_Undistort(m, u, v, &xn, &yn)) return false;
    /* d_A = R_AC * (xn, yn, 1). */
    const float *r = m->mount;
    const float dax = r[0] * xn + r[1] * yn + r[2];
    const float day = r[3] * xn + r[4] * yn + r[5];
    const float daz = r[6] * xn + r[7] * yn + r[8];
    if (daz >= -CAM_MIN_DOWN) return false;
    const float clearance = view->height_mm - plane_z_mm;
    if (clearance < CAM_MIN_HEIGHT) return false;
    const float t = clearance / (-daz);
    float c[2];
    Cam_LensBody(arm, view, c);
    const float ct = cosf(view->theta_rad), st = sinf(view->theta_rad);
    const float ax = t * dax, ay = t * day;
    out_xy[0] = c[0] + ct * ax - st * ay;
    out_xy[1] = c[1] + st * ax + ct * ay;
    return true;
}

bool Cam_PixelToBody(const CameraModel *m, const CameraArm *arm,
                     const CameraView *view, float u, float v,
                     float plane_z_mm, float out_xy[2])
{
    return ray_to_plane(m, arm, view, u, v, plane_z_mm, out_xy);
}

bool Cam_PixelToBodyJac(const CameraModel *m, const CameraArm *arm,
                        const CameraView *view, float u, float v,
                        float plane_z_mm, float out_xy[2], float jac[4])
{
    float x0[2], xp[2], xm[2];
    if (!ray_to_plane(m, arm, view, u, v, plane_z_mm, x0)) return false;
    if (!ray_to_plane(m, arm, view, u + 0.5f, v, plane_z_mm, xp) ||
        !ray_to_plane(m, arm, view, u - 0.5f, v, plane_z_mm, xm)) return false;
    jac[0] = xp[0] - xm[0];   /* d x / d u, step 1.0 px */
    jac[2] = xp[1] - xm[1];   /* d y / d u */
    if (!ray_to_plane(m, arm, view, u, v + 0.5f, plane_z_mm, xp) ||
        !ray_to_plane(m, arm, view, u, v - 0.5f, plane_z_mm, xm)) return false;
    jac[1] = xp[0] - xm[0];   /* d x / d v */
    jac[3] = xp[1] - xm[1];   /* d y / d v */
    out_xy[0] = x0[0];
    out_xy[1] = x0[1];
    return true;
}

bool Cam_BodyToPixel(const CameraModel *m, const CameraArm *arm,
                     const CameraView *view, float x_mm, float y_mm,
                     float plane_z_mm, float out_uv[2], bool *inside)
{
    float c[2];
    Cam_LensBody(arm, view, c);
    const float dx = x_mm - c[0], dy = y_mm - c[1];
    const float ct = cosf(view->theta_rad), st = sinf(view->theta_rad);
    /* a = R(theta)^T * (p_B - c_B). */
    const float ax = ct * dx + st * dy;
    const float ay = -st * dx + ct * dy;
    /* w = (a.x, a.y, -(h - z_p)); d_C = R_AC^T * w. */
    const float *r = m->mount;
    const float wx = ax, wy = ay, wz = -(view->height_mm - plane_z_mm);
    const float dcx = r[0] * wx + r[3] * wy + r[6] * wz;
    const float dcy = r[1] * wx + r[4] * wy + r[7] * wz;
    const float dcz = r[2] * wx + r[5] * wy + r[8] * wz;
    if (dcz <= 0.0f) return false;
    const float xn = dcx / dcz, yn = dcy / dcz;
    /* (xd, yd) per section 2's distortion model, then u = fx*xd + cx. */
    const float s = distort_scale(m, xn, yn);
    out_uv[0] = m->fx * (xn * s) + m->cx;
    out_uv[1] = m->fy * (yn * s) + m->cy;
    *inside = out_uv[0] >= 0.0f && out_uv[0] <= 639.0f &&
              out_uv[1] >= 0.0f && out_uv[1] <= 359.0f;
    return true;
}
