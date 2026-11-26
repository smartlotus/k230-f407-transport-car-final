#ifndef TRANSPORT_LOCALIZER_H
#define TRANSPORT_LOCALIZER_H

#include "mecanum.h"

/* Pose in the navigation frame N (docs/plan/02-architecture.md section 3): millimetres,
 * yaw counter-clockwise positive, zero when body +X/+Y align with field +X/+Y.
 * Wheel odometry gives translation, the gyro gives heading. This file holds the prediction,
 * the pose history and the validity state; feature updates join in task M2-3. */
#define LOC_HISTORY 64u

typedef struct { float x_mm, y_mm, yaw_rad; } Pose2;
typedef enum { LOC_INIT, LOC_OK, LOC_DEGRADED, LOC_LOST } LocState;

typedef struct {
    float k_along, k_cross;   /* 1-sigma growth per millimetre travelled, along and across the motion */
    float k_strafe;           /* extra along-motion growth per millimetre of body-frame lateral travel */
    float k_gyro;             /* 1-sigma heading growth per radian turned */
    float k_time_rad_s;       /* 1-sigma heading growth per second */
    float q0_mm;              /* position random walk, mm per sqrt(second) */
    float slip_rad;           /* wheel-vs-gyro heading disagreement in one step that flags slip */
    float slip_scale;         /* growth multiplier for a slipping step */
    float still_rate_rad_s;   /* bias-corrected rate below which the chassis may be at rest */
    uint32_t still_ms;        /* time at rest before the pose freezes and the bias adapts */
    float bias_gain;          /* low-pass gain of the gyro bias per sample at rest */
    float gyro_scale;         /* multiplier on the bias-corrected rate when integrating yaw (RB-3 step 4); 1.0 ideal */
    uint32_t sensor_timeout_ms;
    float ok_fraction, degraded_fraction; /* of the lane clearance, compared with 3 sigma */
    uint32_t bias_ready_ms;      /* accumulated bias-learning time required before READY (M1-9) */
} LocConfig;

typedef struct {
    LocConfig cfg;
    Pose2 pose;
    float P[3][3];
    float gyro_bias, yaw_rate, pending_yaw;
    struct { uint32_t ms; Pose2 pose; } history[LOC_HISTORY];
    uint8_t newest, count;
    uint32_t wheel_ms, gyro_ms;
    /* Stillness is tracked per sensor: the wheel side needs zero increments for still_ms,
     * the gyro side needs readings steady within still_rate_rad_s of the window start for
     * still_ms. `stationary` (pose freeze + bias learning) needs both; a dead gyro stream
     * leaves the wheels as the only authority. `wheels_still` is the chassis-at-rest proof
     * the mission and gripper use: arm vibration must not clear it. */
    float rest_rate;
    uint32_t gyro_steady_since_ms, wheel_still_since_ms;
    bool initialised, have_wheel, have_gyro, wheel_resting, wheels_still, stationary, slip;
    /* Set by Loc_Reset when a sensor channel had no fresh sample: Loc_State reports
     * INIT (not LOST) until the first post-reset sample of each channel arrives. */
    bool await_samples;
    /* Milliseconds of stationary gyro-bias learning accumulated so far. A physical
     * quantity like gyro_bias: Loc_Reset does not clear it (M1-9). */
    uint32_t bias_learn_ms;
    /* M2-4c contract 4.2: a large single-point correction awaiting a
     * confirming second frame. Cleared by Loc_Init/Loc_Reset, by any applied
     * point update, and by the caller on HOLD/RELOC transitions; edge
     * updates never touch it. */
    bool pt_pending_valid;
    float pt_pending_d[3];      /* dx_mm, dy_mm, dyaw_rad of the pending frame */
    uint32_t pt_pending_tf;     /* frame time t_f of the pending frame */
} Localizer;

void Loc_Init(Localizer *loc, const LocConfig *config);
void Loc_Reset(Localizer *loc, Pose2 start, float sigma_mm, float sigma_rad, uint32_t now_ms);
/* Every IMU sample: raw yaw rate about +Z. */
void Loc_Gyro(Localizer *loc, uint32_t ms, float yaw_rate_rad_s);
/* Every wheel sample: body displacement since the previous one. */
void Loc_Predict(Localizer *loc, uint32_t ms, const BodyDelta *wheels);
/* 1-sigma position uncertainty along a field direction. */
float Loc_Sigma(const Localizer *loc, float direction_rad);
/* lane_normal_rad: field direction across the current lane; clearance_mm: free width on one side. */
LocState Loc_State(const Localizer *loc, uint32_t now_ms, float lane_normal_rad, float clearance_mm);
/* Pose at a past time by interpolation. False when the history does not cover it. */
bool Loc_PoseAt(const Localizer *loc, uint32_t ms, Pose2 *out);
/* Wheel and gyro samples both inside sensor_timeout_ms (the sensor half of
 * the LOST check in Loc_State, shared with the vision update). */
bool Loc_SensorsFresh(const Localizer *loc, uint32_t now_ms);
/* Wheel increments have been zero for at least still_ms, independent of the gyro. */
bool Loc_WheelsStill(const Localizer *loc);
/* Accumulated stationary bias learning reached bias_ready_ms (M1-9). */
bool Loc_BiasReady(const Localizer *loc);

#endif
