/* ctypes glue over drivers/yahboom_imu.c for tests and the bench probe. */
#include "drivers/yahboom_imu.h"
#include <string.h>

static YahboomImu imu;
static ImuCalibration cal;

void Imu_Begin(const float body_from_sensor[9], const float accel_bias[3],
               const float gyro_bias[3])
{
    memset(&imu, 0, sizeof(imu));
    memset(&cal, 0, sizeof(cal));
    for (int i = 0; i < 9; ++i)
        cal.body_from_sensor[i] = body_from_sensor ? body_from_sensor[i]
                                                   : (i % 4 == 0 ? 1.0f : 0.0f);
    if (accel_bias) memcpy(cal.accel_bias_mps2, accel_bias, sizeof(cal.accel_bias_mps2));
    if (gyro_bias) memcpy(cal.gyro_bias_rad_s, gyro_bias, sizeof(cal.gyro_bias_rad_s));
}

void Imu_Feed(const uint8_t *data, size_t n, uint32_t ms, int stopped)
{
    for (size_t i = 0; i < n; ++i)
        YahboomImu_Feed(&imu, &cal, data[i], ms, stopped != 0);
}

int Imu_Take(uint32_t now_ms, float out[4])
{
    PoseImuSample s;
    if (!YahboomImu_Take(&imu, now_ms, &s)) return 0;
    out[0] = s.ax_mps2; out[1] = s.ay_mps2; out[2] = s.yaw_rate_rad_s;
    out[3] = s.stationary ? 1.0f : 0.0f;
    return 1;
}

void Imu_Stats(uint32_t out[3], float accel[3], float gyro[3], float rpy[2])
{
    out[0] = imu.groups; out[1] = imu.bad_checksum; out[2] = imu.incomplete;
    memcpy(accel, imu.accel, sizeof(imu.accel));
    memcpy(gyro, imu.gyro, sizeof(imu.gyro));
    rpy[0] = imu.roll_rad; rpy[1] = imu.pitch_rad;
}
