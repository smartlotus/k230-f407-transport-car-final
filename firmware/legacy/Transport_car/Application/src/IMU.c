#include "IMU.h"
#include <math.h>

INS_t INS;


static float project(const float *row, const float *vector, const float *bias)
{
    return row[0] * (vector[0] - bias[0]) + row[1] * (vector[1] - bias[1]) +
           row[2] * (vector[2] - bias[2]);
}

bool IMU_Convert(const ImuCalibration *cal, uint32_t sample_ms,
                 const float accel[3], const float gyro[3],
                 const float gravity[3], bool stationary, PoseImuSample *out)
{
    if (!cal || !accel || !gyro || !gravity || !out) return false;
    const float g = hypotf(hypotf(gravity[0], gravity[1]), gravity[2]);
    if (!(g >= 9.5f && g <= 10.1f)) return false;
    const float *r = cal->body_from_sensor;
    for (unsigned a = 0u; a < 3u; ++a) {
        for (unsigned b = a; b < 3u; ++b) {
            float dot = 0.f;
            for (unsigned i = 0u; i < 3u; ++i) dot += r[a * 3u + i] * r[b * 3u + i];
            if (!(fabsf(dot - (a == b ? 1.f : 0.f)) <= .02f)) return false;
        }
    }
    const float det = r[0] * (r[4] * r[8] - r[5] * r[7]) -
                      r[1] * (r[3] * r[8] - r[5] * r[6]) +
                      r[2] * (r[3] * r[7] - r[4] * r[6]);
    if (!(det >= .98f && det <= 1.02f)) return false;
    const float ax = project(r, accel, cal->accel_bias_mps2) - gravity[0];
    const float ay = project(r + 3, accel, cal->accel_bias_mps2) - gravity[1];
    const float rate = project(r + 6, gyro, cal->gyro_bias_rad_s);
    if (!isfinite(ax) || !isfinite(ay) || !isfinite(rate)) return false;
    *out = (PoseImuSample){sample_ms, ax, ay, rate, stationary};
    return true;
}
