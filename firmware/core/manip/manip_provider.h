#ifndef TRANSPORT_MANIP_PROVIDER_H
#define TRANSPORT_MANIP_PROVIDER_H

#include "Gripper.h"
#include "TransportMission.h"
#include "ports.h"
#include "vision_link.h"

/* Until the aligner (M4-3) exists nothing inside the core can turn an observation into an
 * actuator target. This explicit injection point lets the host fixture and the future aligner
 * each provide one implementation (no weak symbols, no link-time substitution). */
typedef struct {
    uint32_t target_id;                 /* MissionTransfer.id this belongs to */
    uint32_t target_frame_id, alignment_frame_id;
    uint8_t target_camera_id, alignment_camera_id;
    GripperPose target;
    uint32_t checked_transfer;
    bool aligned, placement_confirmed;
} ManipEvidence;

typedef struct {
    void *context;
    /* Called once per cycle while the mission is in MISSION_TARGET or MISSION_GRIP.
     * observation is the newest V observation (may be invalid). False: no evidence this cycle. */
    bool (*sense)(void *context, const MissionTransfer *transfer, const VisionObservation *observation,
                  const ArmFeedback *arm, uint32_t now_ms, ManipEvidence *out);
} ManipProvider;
#endif
