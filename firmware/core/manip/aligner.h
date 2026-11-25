#ifndef TRANSPORT_ALIGNER_H
#define TRANSPORT_ALIGNER_H

#include <stdbool.h>
#include <stdint.h>
#include "camera.h"
#include "arm_kin.h"
#include "Gripper.h"
#include "ports.h"
#include "vision_link.h"

/* Aligner contract: docs/contracts/aligner.md. Pure evidence module: each
 * cycle turns the newest arm-camera observation into an arm target and a
 * streak-based aligned verdict. Single precision, no dynamic memory, no HAL. */

typedef struct {
    uint32_t transfer_id;      /* this pick/place id */
    VisionMode mode;           /* expected observation mode */
    VisionStation station;
    uint8_t target_id;         /* expected target (colour/slot); 0 = any */
    float plane_z_mm;          /* target plane height above ground */
    float grip_lift_mm;        /* lens height while lowering */
    float gap_mm;              /* jaw opening before lowering */
    float planar_tol_mm;       /* positive: use a physical plane tolerance; zero: use tol_px */
} AlignTask;

typedef struct {
    float tol_px;              /* default 2.5 */
    uint8_t frames;            /* consecutive hits required, default 3 */
    uint32_t max_age_ms;       /* observation max age, default 175 */
    float max_step_px;         /* max pixel jump between counted frames, 40 */
} AlignConfig;

typedef struct {
    ArmSolveStatus reach;      /* Arm_Solve status for this cycle */
    GripperPose target;        /* yaw = theta* deg, slide = s*, lift/gap from task */
    float base_move_mm[2];     /* chassis shift suggestion when reach != OK */
    float error_px[2];         /* observed pixel minus TCP pixel */
    uint8_t streak;            /* current consecutive count */
    bool within_tolerance;     /* this observation's residual, before streak/reach checks */
    bool aligned;              /* reach OK and streak >= cfg->frames */
    uint32_t target_frame_id;  /* observation frame the target came from */
    uint32_t alignment_frame_id; /* last frame counted into the streak, 0 none */
    uint8_t camera_id;
} AlignResult;

typedef struct {
    uint8_t streak;
    uint32_t last_frame_id;      /* last distinct frame counted */
    uint32_t alignment_frame_id; /* last frame that left streak >= 1 */
    uint32_t transfer_id;
    float last_u_px, last_v_px;  /* target pixel of last_frame_id */
    bool have_last, have_transfer;
} Aligner;

void Aligner_Reset(Aligner *a);

/* False (and streak cleared) when the observation or feedback is unusable;
 * true with AlignResult filled otherwise. */
bool Aligner_Step(Aligner *a, const AlignConfig *cfg, const AlignTask *task,
                  const VisionObservation *obs, const ArmFeedback *arm,
                  uint32_t now_ms, const CameraModel *cam,
                  const CameraArm *cam_arm, const ArmGeom *geom,
                  const ArmReach *reach, AlignResult *out);

#endif
