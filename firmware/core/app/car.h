#ifndef TRANSPORT_CAR_H
#define TRANSPORT_CAR_H

#include "manip_provider.h"
#include "mecanum.h"
#include "follower.h"
#include "localizer.h"
#include "Navigation.h"
#include "path_plan.h"
#include "ports.h"
#include "Radar.h"
#include "vision_link.h"
#include "camera.h"
#include "arm_kin.h"
#include "aligner.h"
#include "loc_update.h"
#include "site.h"

/* The core is a static singleton: no dynamic memory, no HAL, no config_gen.h. */
typedef enum { CAR_BOOT, CAR_READY, CAR_RUN, CAR_DONE, CAR_FAULT } CarState;
typedef enum { STOP_NONE, STOP_CONFIG, STOP_NOT_STARTED, STOP_ESTOP, STOP_ROUTE, STOP_POSE,
               STOP_ARM, STOP_MISSION } StopReason;

#define CAR_LANE_MAX 12u
typedef struct { float ax_mm, ay_mm, bx_mm, by_mm, clearance_mm; } LaneSegment;
typedef struct { LaneSegment v[CAR_LANE_MAX]; uint8_t count; } LaneTable;

/* M3-4 launch: expand the arm to the drive view, then (when the camera is
 * valid) wait for one accepted visual update before Mission_Start.
 * M3-1: a fresh grid scan may also run concurrently; the launch then waits in
 * phase 3 until the result or radar_scan_timeout_ms arrives. */
typedef struct {
    uint32_t expand_timeout_ms;
    uint32_t start_fix_timeout_ms;
    uint8_t start_fix_required;         /* 1 faults NO_FIX instead of departing */
    uint8_t radar_rescan;               /* nonzero: rescan when the start button is accepted */
    uint32_t radar_scan_timeout_ms;     /* launch keeps the old route past this */
} LaunchConfig;

typedef struct {
    float top_z_mm, grasp_z_mm;      /* observed top face and closed-jaw centre above ground */
    float clamp_tol_mm;             /* optional residual bound after descent, zero selects pixels */
    float close_reaim_limit_mm;     /* maximum close-view disagreement for one retry, zero disables */
    float aim_view_mm;              /* optional lift-only alignment view before descent */
    uint32_t settle_ms;             /* drain in-flight images after the arm comes to rest */
    bool enabled;
} VisualPickupConfig;

typedef struct {
    float bay_mm[3][3];                   /* bay floor centers in body coordinates */
    float pick_grip_mm, raw_grip_mm, process_grip_mm;
    float release_clearance_mm;
    bool enabled;
} CarrierConfig;

typedef struct {
    uint32_t transfer_ms;             /* work budget before starting another transfer, zero disables */
    uint32_t reserve_ms;              /* safety reserve included in the estimated return */
    float speed_mm_s;                 /* maximum return speed */
} MissionTimeBudget;

typedef struct {
    float slot_mm[3][2];           /* process slots relative to the nominal dock pose */
    float top_z_mm, inspect_lift_mm, tolerance_mm;
    float ring_z_mm, release_lift_mm;
    float pick_lift_mm, pick_clamp_mm;  /* zero pick lift disables visual retrieval */
    float pick_aim_mm, pick_reaim_mm;   /* high-plane tolerance and optional close-view retry */
    float inspect_alt_mm, support_survey_mm;  /* loaded view for upper-layer support */
    float pick_survey_mm[3];          /* fallback acquisition height by ring, zero disables */
    float pick_ladder_mm[3];          /* further acquisition heights tried in order after the ring's fallback, zero ends */
    float pick_aim_view_mm[3];        /* alignment height after aiming at travel, zero disables */
    uint32_t view_retry_ms;            /* one alternate lift-only view, within the existing timeouts */
    uint32_t settle_ms;             /* camera pipeline drain after the inspection lift */
    uint8_t frames, pick_aim_prefer_travel; /* ring bitmask for trying the travel-height view first */
    bool enabled, ring_aim, pick_keep_close_target;
} VisualPlacementConfig;

typedef struct {
    uint32_t config_id;
    MecanumConfig wheels;
    int32_t wheel_jump_pulses;          /* Odom_Delta limit per sample */
    LocConfig localizer;
    float start_sigma_mm, start_sigma_rad;
    float lane_clearance_mm;            /* narrowest one-sided clearance */
    bool ignore_lane_clearance;         /* dead reckoning before feature updates exist */
    PathPlan_Config field[2];           /* start zone 1, start zone 2 */
    RadarProfile radar;                 /* .zone is overwritten from the start-zone port */
    GripperLimits tool;
    const ManipProvider *manip;
    float cruise_mm_s, degraded_mm_s, turn_rad_s;
    uint32_t idle_limit_ms, time_limit_ms;
    FollowConfig follower;
    LaneTable lanes;
    uint8_t drill;                      /* 0 mission, 1-7 chassis drill paths */
    uint8_t telemetry_level;            /* 0 none, 1 H+S, 2 all frames (M1-7) */
    CameraModel camera;                 /* arm camera model (M2-2) */
    CameraArm camera_arm;               /* pivot/radius/lateral for the arm camera */
    CameraView drive_view;              /* drive-position theta/height for the camera */
    ArmGeom arm_geom;                   /* TCP geometry (M4-2) */
    ArmReach arm_reach;                 /* yaw/slide travel limits (M4-2) */
    LocUpdateConfig locu;               /* K-frame visual update (M2-3) */
    float view_yaw_tol_deg;             /* drive-view gimbal tolerance */
    float view_lift_tol_mm;             /* drive-view lift tolerance */
    uint32_t view_settle_ms;            /* view must be ready this long before t_f */
    uint32_t hold_timeout_ms, reloc_timeout_ms;
    uint8_t reloc_reject_count;
    float reloc_reject_mm;
    float reloc_confirm_mm, reloc_confirm_rad;  /* two-frame relocation agreement (M2-4b) */
    uint32_t reloc_confirm_ms;
    LaunchConfig launch;
    SiteConfig site;                    /* survey values + QR search (M3-2) */
    AlignConfig align;                  /* aligner thresholds (M4-3) */
    VisualPickupConfig raw_pickup;      /* opt-in geometry for the raw station */
    CarrierConfig carrier;             /* optional carrier target geometry */
    MissionTimeBudget time_budget;     /* opt-in bounded mission return */
    VisualPlacementConfig process_place; /* opt-in visual proof for first-layer process placements */
    ProcessDockProfile process_docks;    /* audited short offsets at the processing station */
    VisualPlacementConfig buffer_place; /* optional flat and stacked placement verification */
    ProcessDockProfile buffer_docks;     /* audited short offsets at BUFFER */
} CarConfig;

typedef struct {
    CarState state;
    StopReason stop;
    uint8_t zone;
    uint16_t round_id;
    uint32_t now_ms, elapsed_ms, idle_ms;
    bool time_up;
    LocState loc;
    Pose2 pose;
    float sigma_major_mm, sigma_yaw_rad, gyro_bias;
    bool bias_ready;                    /* gyro bias learned >= bias_ready_ms (M1-9) */
    bool stationary, wheels_still, slip;
    bool motion_allowed, motors_enabled;
    float speed_limit_mm_s;
    BodyTwist twist;
    RadarState radar;
    bool route_ready;
    uint8_t failed_stage, grid_count;
    uint8_t turn_fallbacks;             /* stages that turned at the dock for lack of an allowed node */
    bool vision_alive, vision_mode_confirmed;
    VisionScan scan;
    uint32_t vision_accepted, vision_rejected, feature_frames;
    MissionState mission;
    MissionFault mission_fault;
    uint8_t stage, waypoint, operation;
    MissionTransfer transfer;
    NavigationPose base_target;
    GripperStage grip_stage;
    GripperFault grip_fault;
    bool may_hold, holding;
    uint8_t cargo[3], process[3], buffer[3], buffer_layers[3];
    char task[16];
    float lane_clearance_mm;            /* clearance the lane gate is using this step */
    uint8_t drill;                      /* active drill path, 0 in mission mode */
    FollowState follow_state;           /* follower state this step (IDLE when not driving) */
    uint8_t follow_reached;             /* path nodes reached so far */
    uint8_t loc_mode;                   /* 0 TRACK, 1 HOLD, 2 RELOC (M2-3) */
    uint32_t fix_pose, fix_point;       /* accepted visual updates */
    uint32_t fix_rejected, fix_dropped; /* rejected updates / frames never updated */
    float fix_shift_mm;                 /* sum of |(dx,dy)| over accepted updates */
    uint32_t fix_edge;                  /* accepted edge observations (M2-6a) */
    uint8_t picks, places;              /* display counters (M3-3, 02 section 5.9) */
    uint8_t selfcheck;                  /* first failed READY check, SELF_OK when clear */
    uint8_t launch;                     /* 0 none, 1 expand, 2 wait-fix (M3-4), 3 radar scan wait (M3-1) */
    uint8_t qr_search;                  /* 0 not searching, else QR offset index + 1 (M3-2) */
    uint16_t radar_scans;               /* accepted grid scans since Radar_Begin (M3-1) */
    uint16_t route_scan;                /* radar_scans value the current route was built from, 0 none */
} CarStatus;

void Car_Init(const CarConfig *config, const CarPorts *ports);
void Car_Step(void);                    /* every 10 ms, never blocks */
void Car_GetStatus(CarStatus *out);
const NavigationRoute *Car_Route(void); /* planned route once route_ready, else NULL */
float Car_SiteRawDockDx(void);          /* effective raw-dock offset, mm (M3-2) */
float Car_SetSiteRawDockDx(float dx_mm); /* override, clamped; route unaffected (M3-2) */

#endif
