#ifndef TRANSPORT_POSE_FUSION_H
#define TRANSPORT_POSE_FUSION_H

#include <stdbool.h>
#include <stdint.h>

#define POSE_HISTORY 48u
#define POSE_MAX_CAMERA_AGE_MS 180u
#define POSE_MAX_IMU_GAP_MS 45u
#define POSE_MAX_COAST_MS 600u

/* Planar body axes +X/+Y align with map +X/+Y at zero yaw.
 * Provide gravity-compensated linear acceleration at the chassis reference point. */
typedef struct {
    uint32_t ms;
    float ax_mps2, ay_mps2, yaw_rate_rad_s;
    bool stationary; /* Independently confirmed. No inference from small acceleration alone. */
} PoseImuSample;

typedef struct {
    uint32_t frame_id, sample_ms;
    float x_m, y_m, yaw_rad;
    float sigma_m, sigma_yaw_rad;
} PoseVisionFix;

typedef struct {
    uint32_t ms;
    float x_m, y_m, yaw_rad, vx_mps, vy_mps;
} PoseState;

typedef struct {
    PoseState history[POSE_HISTORY];
    uint32_t last_fix_ms, last_frame_id, accepted, rejected;
    uint8_t newest, count;
    bool have_fix, have_frame, gap_fault, stationary;
} PoseFusion;

void PoseFusion_Reset(PoseFusion *fusion, uint32_t ms, float x_m, float y_m, float yaw_rad);
bool PoseFusion_Predict(PoseFusion *fusion, const PoseImuSample *sample);
bool PoseFusion_Correct(PoseFusion *fusion, const PoseVisionFix *fix);
bool PoseFusion_Get(const PoseFusion *fusion, uint32_t now_ms, PoseState *out);

#endif
