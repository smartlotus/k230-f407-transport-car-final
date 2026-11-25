#ifndef TRANSPORT_BOARD_H
#define TRANSPORT_BOARD_H

#include "Radar.h"
#include "PoseFusion.h"
#include "TransportMission.h"

/* A board port provides calibrated feedback and owns the actuator transport.
 * apply(NULL, NULL) stops the chassis and keeps jaw retention where applicable.
 * Repeated GripperCommand IDs are a hold/continue request, never a new action.
 */
typedef struct {
    RadarProfile radar;
    PathPlan_Config field;
    GripperLimits tool;
    bool publish_visual_prior; /* sample() supplies independent calibrated wheel/IMU odometry. */
    uint16_t localization_profile; /* Zero uses the original board pose provider. */
    bool (*read_imu)(PoseImuSample *sample); /* Nonblocking; returns each calibrated sample once. */
    bool (*sample)(const MissionTransfer *transfer, const VisionDiagnostics *vision,
                   MissionFeedback *feedback);
    void (*apply)(const NavigationPose *drive_target, const GripperCommand *grip_command);
} TransportBoardBindings;

typedef struct {
    RadarState radar;
    MissionState mission;
    MissionFault mission_fault;
    GripperFault gripper_fault;
    uint32_t radar_rejected, scan_sequence;
    uint8_t failed_stage, stage, grid_count;
    bool route_ready, may_hold, pose_valid, imu_fault;
    uint32_t vision_fixes, vision_rejected;
} TransportBoardStatus;

/* Override in the board-specific build after validating the installed hardware. */
const TransportBoardBindings *TransportBoard_GetBindings(void);
void TransportBoard_GetStatus(TransportBoardStatus *out);
void RadarBoard_UartError(void);

#endif
