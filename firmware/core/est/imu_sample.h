#ifndef TRANSPORT_IMU_SAMPLE_H
#define TRANSPORT_IMU_SAMPLE_H

#include <stdbool.h>
#include <stdint.h>

/* A receiver hands out a sample only while it is at most this old. */
#define POSE_MAX_IMU_GAP_MS 45u

/* Planar body axes +X/+Y align with map +X/+Y at zero yaw.
 * Acceleration is gravity compensated at the chassis reference point. */
typedef struct {
    uint32_t ms;
    float ax_mps2, ay_mps2, yaw_rate_rad_s;
    bool stationary; /* Independently confirmed. No inference from small acceleration alone. */
} PoseImuSample;

#endif
