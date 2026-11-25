/* camera_host.c — differential-test harness for geom/camera.c.
 *
 * stdin: u32 n_cases, then per case:
 *   u8 op + 3 pad bytes
 *   15 f32  CameraModel (fx,fy,cx,cy,k1,k2,mount[9])
 *   4  f32  CameraArm (pivot_x,pivot_y,radius,lateral)
 *   2  f32  CameraView (theta_rad,height_mm)
 *   1  f32  plane_z_mm
 *   2  f32  inputs (u,v for pixel ops; xn,yn for distort; x,y for body op)
 * ops: 0 undistort, 1 distort, 2 pixel_to_body, 3 pixel_to_body_jac,
 *       4 body_to_pixel
 * stdout per case: u32 ok, u32 inside, 6 f32 results (unused slots = 0).
 */
#include "camera.h"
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
        CameraModel m;
        CameraArm arm;
        CameraView view;
        float plane_z, in0, in1;
        m.fx = rf32(); m.fy = rf32(); m.cx = rf32(); m.cy = rf32();
        m.k1 = rf32(); m.k2 = rf32();
        for (unsigned k = 0; k < 9; ++k) m.mount[k] = rf32();
        arm.pivot_x_mm = rf32(); arm.pivot_y_mm = rf32();
        arm.radius_mm = rf32(); arm.lateral_mm = rf32();
        view.theta_rad = rf32();
        view.height_mm = rf32();
        plane_z = rf32();
        in0 = rf32();
        in1 = rf32();

        uint32_t ok = 0, inside = 0;
        float r[6] = {0, 0, 0, 0, 0, 0};
        switch (op[0]) {
        case 0: {
            float xn, yn;
            ok = Cam_Undistort(&m, in0, in1, &xn, &yn);
            r[0] = xn; r[1] = yn;
            break;
        }
        case 1:
            Cam_Distort(&m, in0, in1, &r[0], &r[1]);
            ok = 1;
            break;
        case 2: {
            float xy[2];
            ok = Cam_PixelToBody(&m, &arm, &view, in0, in1, plane_z, xy);
            r[0] = xy[0]; r[1] = xy[1];
            break;
        }
        case 3: {
            float xy[2], jac[4];
            ok = Cam_PixelToBodyJac(&m, &arm, &view, in0, in1, plane_z, xy, jac);
            r[0] = xy[0]; r[1] = xy[1];
            for (unsigned k = 0; k < 4; ++k) r[2 + k] = jac[k];
            break;
        }
        case 4: {
            float uv[2];
            bool in = false;
            ok = Cam_BodyToPixel(&m, &arm, &view, in0, in1, plane_z, uv, &in);
            inside = in ? 1u : 0u;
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
