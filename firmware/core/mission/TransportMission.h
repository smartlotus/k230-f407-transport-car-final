#ifndef TRANSPORT_MISSION_H
#define TRANSPORT_MISSION_H

#include "Gripper.h"
#include "Navigation.h"
#include "vision_link.h"

typedef enum {MISSION_IDLE, MISSION_DRIVE, MISSION_QR, MISSION_TARGET, MISSION_GRIP,
              MISSION_DONE, MISSION_FAULT, MISSION_DOCK} MissionState;
typedef enum {MISSION_LINK, MISSION_POSE, MISSION_TIMEOUT, MISSION_TOOL, MISSION_INVENTORY} MissionFault;

typedef struct {
    uint32_t id;
    VisionStation station;
    uint8_t batch, color, slot, layer; /* Slot is zero at the raw tray. */
    bool pick, carrier;
} MissionTransfer;

typedef struct {
    NavigationPose base;
    uint32_t base_sample_ms;
    bool enabled, base_valid, base_stopped;
    bool tool_clear_for_drive;
    uint32_t target_id, target_frame_id, alignment_frame_id;
    uint8_t target_camera_id, alignment_camera_id;
    GripperPose target;
    GripperFeedback gripper;
    uint8_t path_reached;   /* follower nodes reached on the current stage path */
    bool path_done;         /* follower reports DONE on the current stage path */
    bool qr_search;         /* M3-2: QR scan search/return motion in progress */
} MissionFeedback;

typedef struct {
    float dx_mm, dy_mm, dyaw_deg;     /* field-frame offset from the nominal dock */
    float sweep_clearance_mm;         /* zero uses the nominal dock */
} ProcessDock;

typedef struct {
    ProcessDock slots[3];
    float speed_mm_s;
    uint32_t timeout_ms;             /* zero disables ring-specific moves */
} ProcessDockProfile;

typedef struct {
    MissionState state;
    MissionFault fault;
    const NavigationRoute *route;
    Gripper gripper;
    NavigationPose base_target;
    const ProcessDockProfile *process_docks, *buffer_docks;
    NavigationPose dock_start, dock_path[2];
    float dock_clearance_mm, dock_speed_mm_s;
    uint32_t dock_move_id, dock_timeout_ms;
    uint8_t dock_slot, dock_goal;
    MissionTransfer transfer;
    VisionScan scan;
    uint32_t since_ms;
    uint8_t batch_colors[2][3], process_slots[2][3], cargo[3];
    uint8_t stage, waypoint, operation;
    uint8_t process[3], buffer[3], buffer_layers[3];
    bool drive;
    bool qr_code;               /* M3-2: valid task code latched, awaiting return */
    uint32_t qr_timeout_ms;     /* M3-2: QR-stage timeout (default 12 s) */
} TransportMission;

bool Mission_Start(TransportMission *m, const NavigationRoute *route,
                   const GripperLimits *limits, uint32_t now);
void Mission_Tick(TransportMission *m, const MissionFeedback *fb,
                  const VisionDiagnostics *vision, uint32_t now);
void Mission_Stop(TransportMission *m, MissionFault fault);

#endif
