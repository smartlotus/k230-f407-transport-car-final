#ifndef TRANSPORT_LOC_UPDATE_H
#define TRANSPORT_LOC_UPDATE_H

#include "localizer.h"
#include "vision_link.h"
#include "camera.h"

/* Visual pose update contract: docs/contracts/localizer-update.md.
 * One K frame in, accepted correction (pose, covariance, history) or a
 * rejection status out. Pure math on the localizer state; no hardware. */

#define LOCU_MAX_POINTS 8u
#define LOCU_MAX_CANDIDATES 4u

typedef struct {
    uint8_t kind;
    float x_mm, y_mm;
} LocLandmark;

/* Map edge for the section-7 edge update: endpoints in field mm; the
 * gray lane lies on the n_N = (d_N.y, -d_N.x) side of E1->E2. */
typedef struct {
    uint8_t kind;
    float x1_mm, y1_mm, x2_mm, y2_mm;
} LocMapEdge;

typedef struct {
    /* Landmark table and the kinds allowed to update (field.json). */
    const LocLandmark *landmarks;
    uint8_t landmark_count;
    const uint8_t *enabled_kinds;
    uint8_t enabled_kind_count;
    /* Filtering. */
    uint8_t min_score;
    float sigma_px, sigma_model_mm;
    float trusted_radius_mm;
    float occlude_half_x_mm, occlude_half_y_mm;
    /* Association. */
    float cand_max_mm, assoc_chi2;
    /* Pair hypotheses. */
    float baseline_mm, pair_residual_mm, inlier_mm;
    float cost_per_mm, cost_per_rad;
    float ambiguity_cost, ambiguity_mm, ambiguity_rad;
    float hyp_gate_mm, hyp_gate_rad;
    float reloc_gate_mm, reloc_gate_rad;
    /* Gates. */
    float pose_chi2, point_chi2;
    /* Single-point confirm (contract 4.2, M2-4c). */
    float point_confirm_mm, point_confirm_rad;
    uint32_t point_confirm_ms;
    /* Timing. */
    uint32_t max_delay_ms, latency_ms;
    /* Relocation covariance floor. */
    float reloc_sigma_mm, reloc_sigma_rad;
    /* Edge observations (contract section 7). */
    const LocMapEdge *map_edges;
    uint8_t map_edge_count;
    const uint8_t *enabled_edge_kinds;
    uint8_t enabled_edge_kind_count;
    uint8_t edge_min_score;
    float edge_min_len_mm, edge_sigma_mm, edge_sigma_rad;
    float edge_gate_rad, edge_gate_mm, edge_end_margin_mm, edge_chi2;
} LocUpdateConfig;

typedef enum {
    LOCU_ACCEPTED_POSE,
    LOCU_ACCEPTED_POINT,
    LOCU_STALE,
    LOCU_NO_HISTORY,
    LOCU_CAMERA,
    LOCU_NO_POINTS,
    LOCU_NO_CANDIDATES,
    LOCU_RELOC_NEEDS_PAIR,
    LOCU_NO_CONSENSUS,
    LOCU_AMBIGUOUS,
    LOCU_GATE,
    LOCU_PENDING               /* M2-4c: large single-point delta awaiting confirm */
} LocUpdateStatus;

typedef struct {
    LocUpdateStatus status;
    uint8_t usable_points;      /* after step 1 */
    uint8_t candidate_points;   /* after step 2 */
    uint8_t matches;            /* points used by an accepted update */
    uint8_t landmark[LOCU_MAX_POINTS]; /* matched landmark indices, 255 unused */
    float d2;                   /* innovation Mahalanobis squared; 0 when not computed */
    float dx_mm, dy_mm, dyaw_rad; /* applied delta; 0 on rejection */
    Pose2 measured;             /* (t_z, yaw_z) on ACCEPTED_POSE */
} LocUpdateResult;

LocUpdateStatus Loc_Update(Localizer *loc, const LocUpdateConfig *cfg,
                           const CameraModel *cam, const CameraArm *arm,
                           const CameraView *view, const VisionFeatures *frame,
                           uint32_t now_ms, bool reloc, LocUpdateResult *out);
/* Solve-only variant for the two-frame relocation confirmation (M2-4b):
 * runs the full pipeline and fills *out but never mutates loc. */
LocUpdateStatus Loc_Solve(Localizer *loc, const LocUpdateConfig *cfg,
                          const CameraModel *cam, const CameraArm *arm,
                          const CameraView *view, const VisionFeatures *frame,
                          uint32_t now_ms, bool reloc, LocUpdateResult *out);

/* P <- diag(max(Pii, sigma^2)), off-diagonals cleared (contract section 4). */
void Loc_Inflate(Localizer *loc, float sigma_mm, float sigma_rad);

/* Edge observations (contract section 7): one 2-DOF update per K-frame
 * edge, applied to pose, covariance and history like a point update. */
typedef enum {
    LOCE_ACCEPTED, LOCE_SKIPPED,
    LOCE_NO_CANDIDATE, LOCE_AMBIGUOUS, LOCE_GATE
} LocEdgeStatus;

typedef struct {
    uint8_t count;                 /* edges examined, 0-2 */
    LocEdgeStatus status[2];
    uint8_t map_edge[2];           /* accepted map-edge index, else 255 */
    float d2[2];
    float dx_mm, dy_mm, dyaw_rad;  /* summed applied deltas this frame */
} LocEdgeResult;

void Loc_UpdateEdges(Localizer *loc, const LocUpdateConfig *cfg,
                     const CameraModel *cam, const CameraArm *arm,
                     const CameraView *view, const VisionFeatures *frame,
                     uint32_t now_ms, bool reloc, LocEdgeResult *out);

#endif
