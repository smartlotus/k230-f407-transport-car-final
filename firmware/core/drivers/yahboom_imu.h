#ifndef YAHBOOM_IMU_H
#define YAHBOOM_IMU_H

#include "imu_convert.h"

/* Single-owner, bounded UART stream parser. Run Feed/Take in one context. */
typedef struct {
    uint8_t bytes[11], count, phase;
    uint32_t last_byte_ms, acceleration_ms;
    float accel[3], gyro[3], roll_rad, pitch_rad;
    bool ready;
    PoseImuSample newest;
    uint32_t groups, bad_checksum, incomplete;
} YahboomImu;

void YahboomImu_Feed(YahboomImu *receiver, const ImuCalibration *cal, uint8_t byte,
                     uint32_t receive_ms, bool chassis_stopped);
bool YahboomImu_Take(YahboomImu *receiver, uint32_t now_ms, PoseImuSample *out);

#endif
