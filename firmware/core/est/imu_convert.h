#ifndef TRANSPORT_IMU_CONVERT_H
#define TRANSPORT_IMU_CONVERT_H

#include "imu_sample.h"

/* Sensor driver supplies SI calibrated acceleration/gyro and stationary proof.
 * body_from_sensor is a row-major right-handed rotation. gravity_body_mps2
 * is the gravity component in the measured accelerometer convention. */
typedef struct {
    float body_from_sensor[9];
    float accel_bias_mps2[3], gyro_bias_rad_s[3];
} ImuCalibration;

bool IMU_Convert(const ImuCalibration *cal, uint32_t sample_ms,
                 const float accel_mps2[3], const float gyro_rad_s[3],
                 const float gravity_body_mps2[3], bool stationary,
                 PoseImuSample *out);

#endif
