/* camera_valid_host.c — Cam_Valid differential harness.
 *
 * stdin: u32 n_cases, then per case 15 f32 CameraModel fields
 * (fx,fy,cx,cy,k1,k2,mount[9]). stdout: u32 per case = Cam_Valid result.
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

int main(void)
{
    const uint32_t n = ru32();
    for (uint32_t i = 0; i < n; ++i) {
        CameraModel m;
        m.fx = rf32(); m.fy = rf32(); m.cx = rf32(); m.cy = rf32();
        m.k1 = rf32(); m.k2 = rf32();
        for (unsigned k = 0; k < 9; ++k) m.mount[k] = rf32();
        const uint32_t ok = Cam_Valid(&m) ? 1u : 0u;
        fwrite(&ok, 4, 1, stdout);
    }
    return 0;
}
