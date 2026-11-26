#include "car_config.h"
#include "config_gen.h"
#include <string.h>

/* M2-3 landmark table and enabled kinds come from field.json (config_gen.h). */
static const LocLandmark loc_landmarks[CFG_FIELD_LANDMARKS_MM_COUNT] =
    CFG_FIELD_LANDMARKS_MM;
static const uint8_t loc_kinds[CFG_FIELD_ENABLED_LANDMARK_KINDS_COUNT] =
    CFG_FIELD_ENABLED_LANDMARK_KINDS;
/* M2-6a edge table from field.json map_edges_mm; enabled kinds from
 * mission.json vision_update (contract localizer-update.md section 7.2). */
static const LocMapEdge loc_edges[CFG_FIELD_MAP_EDGES_MM_COUNT] =
    CFG_FIELD_MAP_EDGES_MM;
static const uint8_t loc_edge_kinds[
    CFG_MISSION_VISION_UPDATE_ENABLED_EDGE_KINDS_COUNT] =
    CFG_MISSION_VISION_UPDATE_ENABLED_EDGE_KINDS;

#define DEG (3.14159265358979323846f / 180.0f)

static PathPlan_StartProfile_t start_profile(uint8_t zone, int route_node,
                                             const float initial[3], const float exit_[3],
                                             const float park[3])
{
    return (PathPlan_StartProfile_t){
        .zone = zone, .route_node = route_node,
        .initial_x_mm = initial[0], .initial_y_mm = initial[1], .initial_yaw_deg = initial[2],
        .exit_x_mm = exit_[0], .exit_y_mm = exit_[1], .exit_yaw_deg = exit_[2],
        .park_x_mm = park[0], .park_y_mm = park[1], .park_yaw_deg = park[2],
        .final_parking_required = 1};
}

static PathPlan_Config field_config(uint8_t zone, int route_node,
                                    const float initial[3], const float exit_[3],
                                    const float park[3])
{
    static const float transit[] = CFG_FIELD_START_ZONES_ZONE1_TRANSIT_MM;
    static const int nodes[CFG_FIELD_NODES_MM_COUNT][2] = CFG_FIELD_NODES_MM;
    static const float turn_clearance[CFG_FIELD_TURN_CLEARANCE_MM_COUNT] =
        CFG_FIELD_TURN_CLEARANCE_MM;
    PathPlan_Config cfg = {
        .start = start_profile(zone, route_node, initial, exit_, park),
        .zone1_transit_x_mm = transit[0], .zone1_transit_y_mm = transit[1],
        .turn_ignore_deg = CFG_FIELD_PLANNER_TURN_IGNORE_DEG,
        .turn_start_cost_mm = CFG_FIELD_PLANNER_TURN_START_COST_MM,
        .turn_90_cost_mm = CFG_FIELD_PLANNER_TURN_90_COST_MM,
        .turn_min_clearance_mm = CFG_FIELD_TURN_MIN_CLEARANCE_MM};
    for (unsigned i = 0; i < CFG_FIELD_NODES_MM_COUNT && i < PP_MAX_NODES; ++i) {
        cfg.node_x_mm[i] = nodes[i][0];
        cfg.node_y_mm[i] = nodes[i][1];
    }
    for (unsigned i = 0; i < CFG_FIELD_TURN_CLEARANCE_MM_COUNT && i < PP_MAX_NODES; ++i)
        cfg.turn_clearance_mm[i] = turn_clearance[i];
    return cfg;
}

void CarConfig_Default(CarConfig *out)
{
    static const float zone1_initial[] = CFG_FIELD_START_ZONES_ZONE1_INITIAL;
    static const float zone1_exit[] = CFG_FIELD_START_ZONES_ZONE1_EXIT;
    static const float zone1_park[] = CFG_FIELD_START_ZONES_ZONE1_PARK;
    static const float zone2_initial[] = CFG_FIELD_START_ZONES_ZONE2_INITIAL;
    static const float zone2_exit[] = CFG_FIELD_START_ZONES_ZONE2_EXIT;
    static const float zone2_park[] = CFG_FIELD_START_ZONES_ZONE2_PARK;
    static const int8_t signs[4] = CFG_VEHICLE_WHEELS_SIGN;
    static const float lane_clearances[CFG_FIELD_LANE_CLEARANCE_MM_COUNT] =
        CFG_FIELD_LANE_CLEARANCE_MM;
    float lane_clearance = 1e9f;
#ifdef CFG_VEHICLE_WHEELS_PULSES_PER_REV
    const float pulses_per_rev = CFG_VEHICLE_WHEELS_PULSES_PER_REV;
#else
    const float pulses_per_rev = 0.0f; /* UNKNOWN: validation refuses motion */
#endif
    for (unsigned i = 0; i < CFG_FIELD_LANE_CLEARANCE_MM_COUNT; ++i) {
        if (lane_clearances[i] < lane_clearance) {
            lane_clearance = lane_clearances[i];
        }
    }

    memset(out, 0, sizeof(*out));
    out->config_id = CFG_CONFIG_ID;
    out->wheels = (MecanumConfig){
        .radius_mm = CFG_VEHICLE_WHEELS_RADIUS_MM,
        .half_span_mm = ((float)CFG_VEHICLE_WHEELS_TRACK_MM +
                         (float)CFG_VEHICLE_WHEELS_WHEELBASE_MM) * 0.5f,
        .pulses_per_rev = pulses_per_rev,
        .sign = {signs[0], signs[1], signs[2], signs[3]},
        .lateral_scale = CFG_VEHICLE_WHEELS_LATERAL_SCALE};
    out->wheel_jump_pulses = CFG_MISSION_LOCALIZER_WHEEL_JUMP_PULSES;
    out->localizer = (LocConfig){
        .k_along = CFG_MISSION_LOCALIZER_K_ALONG,
        .k_cross = CFG_MISSION_LOCALIZER_K_CROSS,
        .k_strafe = CFG_MISSION_LOCALIZER_K_STRAFE,
        .k_gyro = CFG_MISSION_LOCALIZER_K_GYRO,
        .k_time_rad_s = CFG_MISSION_LOCALIZER_K_TIME_RAD_S,
        .q0_mm = CFG_MISSION_LOCALIZER_Q0_MM,
        .slip_rad = CFG_MISSION_LOCALIZER_SLIP_RAD,
        .slip_scale = CFG_MISSION_LOCALIZER_SLIP_SCALE,
        .still_rate_rad_s = CFG_MISSION_LOCALIZER_STILL_RATE_RAD_S,
        .still_ms = CFG_MISSION_LOCALIZER_STILL_MS,
        .bias_gain = CFG_MISSION_LOCALIZER_BIAS_GAIN,
        .sensor_timeout_ms = CFG_MISSION_LOCALIZER_SENSOR_TIMEOUT_MS,
        .ok_fraction = CFG_MISSION_LOCALIZER_OK_FRACTION,
        .degraded_fraction = CFG_MISSION_LOCALIZER_DEGRADED_FRACTION,
        .bias_ready_ms = CFG_MISSION_LOCALIZER_BIAS_READY_MS,
        .gyro_scale = CFG_VEHICLE_IMU_GYRO_SCALE};
    out->start_sigma_mm = CFG_MISSION_LOCALIZER_START_SIGMA_MM;
    out->start_sigma_rad = (float)CFG_MISSION_LOCALIZER_START_SIGMA_DEG * DEG;
    out->lane_clearance_mm = lane_clearance;
    out->ignore_lane_clearance = false;
    out->field[0] = field_config(1, 0, zone1_initial, zone1_exit, zone1_park);
    out->field[1] = field_config(2, 2, zone2_initial, zone2_exit, zone2_park);
    /* The radar peer is confirmed once the RB-1 UART pinout is known. */
#ifdef CFG_BOARD_RADAR_UART_UNKNOWN
    memset(&out->radar, 0, sizeof(out->radar));
    out->radar.confirmed = false;
#else
    out->radar = (RadarProfile){.confirmed = true, .node = CFG_BOARD_RADAR_NODE,
                                .zone = 1};
#endif
    out->tool = (GripperLimits){
        .yaw_min_deg = CFG_VEHICLE_ARM_YAW_MIN_DEG,
        .yaw_max_deg = CFG_VEHICLE_ARM_YAW_MAX_DEG,
        .lift_min_mm = CFG_VEHICLE_ARM_HEIGHT_MIN_MM,
        .lift_max_mm = CFG_VEHICLE_ARM_HEIGHT_MAX_MM,
        .travel_mm = CFG_VEHICLE_ARM_DRIVE_HEIGHT_MM,
        .slide_min_mm = CFG_VEHICLE_ARM_SLIDE_MIN_MM,
        .slide_max_mm = CFG_VEHICLE_ARM_SLIDE_MAX_MM,
        .stow_slide_mm = CFG_VEHICLE_ARM_STOW_SLIDE_MM,
        .open_mm = CFG_VEHICLE_ARM_JAW_OPEN_MM,
        .proof_mm = CFG_VEHICLE_ARM_PROOF_LIFT_MM,
        .drive_yaw_deg = (float)CFG_VEHICLE_ARM_DRIVE_THETA_DEG};
    out->manip = NULL;
    out->cruise_mm_s = CFG_MISSION_CRUISE_MM_S;
    out->degraded_mm_s = CFG_MISSION_DEGRADED_MM_S;
    out->turn_rad_s = (float)CFG_MISSION_TURN_DEG_S * DEG;
    out->idle_limit_ms = (uint32_t)CFG_MISSION_IDLE_LIMIT_S * 1000u;
    out->time_limit_ms = (uint32_t)CFG_MISSION_TIME_LIMIT_S * 1000u;
    out->follower = (FollowConfig){
        .cruise_mm_s = CFG_MISSION_CRUISE_MM_S,
        .accel_mm_s2 = CFG_MISSION_ACCEL_MM_S2,
        .turn_rad_s = (float)CFG_MISSION_TURN_DEG_S * DEG,
        .turn_accel_rad_s2 = (float)CFG_MISSION_FOLLOWER_TURN_ACCEL_DEG_S2 * DEG,
        .via_mm = CFG_MISSION_WAYPOINT_TOLERANCE_MM,
        .via_rad = (float)CFG_MISSION_WAYPOINT_TOLERANCE_DEG * DEG,
        .dock_mm = CFG_MISSION_DOCK_TOLERANCE_MM,
        .dock_rad = (float)CFG_MISSION_DOCK_TOLERANCE_DEG * DEG,
        .arrive_mm = CFG_MISSION_FOLLOWER_ARRIVE_MM,
        .arrive_rad = (float)CFG_MISSION_FOLLOWER_ARRIVE_DEG * DEG,
        .k_cross = CFG_MISSION_FOLLOWER_K_CROSS,
        .kd_cross = CFG_MISSION_FOLLOWER_KD_CROSS,
        .k_heading = CFG_MISSION_FOLLOWER_K_HEADING,
        .kd_heading = CFG_MISSION_FOLLOWER_KD_HEADING,
        .cross_cap_mm_s = CFG_MISSION_FOLLOWER_CROSS_CAP_MM_S,
        .stop_gain = CFG_MISSION_FOLLOWER_STOP_GAIN,
        .turn_stop_gain = CFG_MISSION_FOLLOWER_TURN_STOP_GAIN,
        .fine_stop = CFG_MISSION_FOLLOWER_FINE_STOP != 0,
        .fine_min_mm = CFG_MISSION_FOLLOWER_FINE_MIN_MM,
        .fine_min_rad = (float)CFG_MISSION_FOLLOWER_FINE_MIN_DEG * DEG,
        .fine_timeout_ms = CFG_MISSION_FOLLOWER_FINE_TIMEOUT_MS};
    /* Lane table: one entry per field path edge, endpoints from the node table,
     * one-sided clearance measured on the field map (M1-9 lane_clearance_mm). */
    static const float nodes[CFG_FIELD_NODES_MM_COUNT][2] = CFG_FIELD_NODES_MM;
    static const int edges[CFG_FIELD_PATH_EDGES_COUNT][2] = CFG_FIELD_PATH_EDGES;
    out->lanes.count = 0u;
    for (unsigned e = 0u; e < CFG_FIELD_PATH_EDGES_COUNT && out->lanes.count < CAR_LANE_MAX; ++e) {
        const int a = edges[e][0], b = edges[e][1];
        if (a < 0 || b < 0 || a >= (int)CFG_FIELD_NODES_MM_COUNT ||
            b >= (int)CFG_FIELD_NODES_MM_COUNT || e >= CFG_FIELD_LANE_CLEARANCE_MM_COUNT)
            continue;
        LaneSegment *lane = &out->lanes.v[out->lanes.count++];
        lane->ax_mm = nodes[a][0]; lane->ay_mm = nodes[a][1];
        lane->bx_mm = nodes[b][0]; lane->by_mm = nodes[b][1];
        lane->clearance_mm = lane_clearances[e];
    }
    out->drill = (uint8_t)CFG_MISSION_DRILL;
    out->telemetry_level = (uint8_t)CFG_MISSION_TELEMETRY_LEVEL;
    /* Arm camera (M2-2, docs/contracts/camera-model.md section 5): while any
     * intrinsic, mount or latency value is UNKNOWN the model stays all-zero
     * and Cam_Valid reports false, so no visual updates run (M2-3). */
    out->camera = (CameraModel){0};
#if defined(CFG_CAMERA_ARM_FX_PX) && defined(CFG_CAMERA_ARM_FY_PX) && \
    defined(CFG_CAMERA_ARM_CX_PX) && defined(CFG_CAMERA_ARM_CY_PX) && \
    defined(CFG_CAMERA_ARM_K1) && defined(CFG_CAMERA_ARM_K2) && \
    defined(CFG_CAMERA_ARM_MOUNT) && defined(CFG_CAMERA_ARM_LATENCY_MS)
    /* latency_ms UNKNOWN means the board camera cannot timestamp frames:
     * the model stays all-zero and Cam_Valid reports false (M2-3 ruling). */
    out->camera.fx = CFG_CAMERA_ARM_FX_PX;
    out->camera.fy = CFG_CAMERA_ARM_FY_PX;
    out->camera.cx = CFG_CAMERA_ARM_CX_PX;
    out->camera.cy = CFG_CAMERA_ARM_CY_PX;
    out->camera.k1 = CFG_CAMERA_ARM_K1;
    out->camera.k2 = CFG_CAMERA_ARM_K2;
    {
        static const float mount[9] = CFG_CAMERA_ARM_MOUNT;
        memcpy(out->camera.mount, mount, sizeof(mount));
    }
#endif
    out->camera_arm = (CameraArm){
        .pivot_x_mm = CFG_VEHICLE_ARM_PIVOT_X_MM,
        .pivot_y_mm = CFG_VEHICLE_ARM_PIVOT_Y_MM,
        .radius_mm = CFG_VEHICLE_ARM_CAMERA_RADIUS_MM,
        .lateral_mm = CFG_VEHICLE_ARM_CAMERA_LATERAL_MM};
    out->drive_view = (CameraView){
        .theta_rad = (float)CFG_VEHICLE_ARM_DRIVE_THETA_DEG * DEG,
        .height_mm = CFG_VEHICLE_ARM_DRIVE_HEIGHT_MM};
    /* Arm kinematics (M4-2, docs/contracts/arm-kinematics.md): geometry and
     * travel limits; the core does not consume them until M4-3. */
    out->arm_geom = (ArmGeom){
        .pivot_x_mm = CFG_VEHICLE_ARM_PIVOT_X_MM,
        .pivot_y_mm = CFG_VEHICLE_ARM_PIVOT_Y_MM,
        .r_cam_mm = CFG_VEHICLE_ARM_CAMERA_RADIUS_MM,
        .tcp_out_mm = CFG_VEHICLE_ARM_TCP_OUTWARD_MM,
        .tcp_lat_mm = CFG_VEHICLE_ARM_TCP_LATERAL_MM,
        .tcp_below_mm = CFG_VEHICLE_ARM_TCP_BELOW_LENS_MM};
    out->arm_reach = (ArmReach){
        .yaw_min_rad = (float)CFG_VEHICLE_ARM_YAW_MIN_DEG * DEG,
        .yaw_max_rad = (float)CFG_VEHICLE_ARM_YAW_MAX_DEG * DEG,
        .slide_min_mm = CFG_VEHICLE_ARM_SLIDE_MIN_MM,
        .slide_max_mm = CFG_VEHICLE_ARM_SLIDE_MAX_MM};
    /* Visual update (M2-3, docs/contracts/localizer-update.md section 1). */
    out->locu = (LocUpdateConfig){
        .landmarks = loc_landmarks,
        .landmark_count = (uint8_t)CFG_FIELD_LANDMARKS_MM_COUNT,
        .enabled_kinds = loc_kinds,
        .enabled_kind_count = (uint8_t)CFG_FIELD_ENABLED_LANDMARK_KINDS_COUNT,
        .min_score = (uint8_t)CFG_MISSION_VISION_UPDATE_MIN_SCORE,
        .sigma_px = CFG_MISSION_VISION_UPDATE_SIGMA_PX,
        .sigma_model_mm = CFG_MISSION_VISION_UPDATE_SIGMA_MODEL_MM,
        .trusted_radius_mm = CFG_MISSION_VISION_UPDATE_TRUSTED_RADIUS_MM,
        .occlude_half_x_mm = CFG_MISSION_VISION_UPDATE_OCCLUDE_HALF_X_MM,
        .occlude_half_y_mm = CFG_MISSION_VISION_UPDATE_OCCLUDE_HALF_Y_MM,
        .cand_max_mm = CFG_MISSION_VISION_UPDATE_CAND_MAX_MM,
        .assoc_chi2 = CFG_MISSION_VISION_UPDATE_ASSOC_CHI2,
        .baseline_mm = CFG_MISSION_VISION_UPDATE_BASELINE_MM,
        .pair_residual_mm = CFG_MISSION_VISION_UPDATE_PAIR_RESIDUAL_MM,
        .inlier_mm = CFG_MISSION_VISION_UPDATE_INLIER_MM,
        .cost_per_mm = CFG_MISSION_VISION_UPDATE_COST_PER_MM,
        .cost_per_rad = CFG_MISSION_VISION_UPDATE_COST_PER_RAD,
        .ambiguity_cost = CFG_MISSION_VISION_UPDATE_AMBIGUITY_COST,
        .ambiguity_mm = CFG_MISSION_VISION_UPDATE_AMBIGUITY_MM,
        .ambiguity_rad = CFG_MISSION_VISION_UPDATE_AMBIGUITY_RAD,
        .hyp_gate_mm = CFG_MISSION_VISION_UPDATE_HYP_GATE_MM,
        .hyp_gate_rad = CFG_MISSION_VISION_UPDATE_HYP_GATE_RAD,
        .reloc_gate_mm = CFG_MISSION_VISION_UPDATE_RELOC_GATE_MM,
        .reloc_gate_rad = CFG_MISSION_VISION_UPDATE_RELOC_GATE_RAD,
        .pose_chi2 = CFG_MISSION_VISION_UPDATE_POSE_CHI2,
        .point_chi2 = CFG_MISSION_VISION_UPDATE_POINT_CHI2,
        .point_confirm_mm = CFG_MISSION_VISION_UPDATE_POINT_CONFIRM_MM,
        .point_confirm_rad = CFG_MISSION_VISION_UPDATE_POINT_CONFIRM_RAD,
        .point_confirm_ms = CFG_MISSION_VISION_UPDATE_POINT_CONFIRM_MS,
        .max_delay_ms = CFG_MISSION_VISION_UPDATE_MAX_DELAY_MS,
#ifdef CFG_CAMERA_ARM_LATENCY_MS
        .latency_ms = CFG_CAMERA_ARM_LATENCY_MS,
#else
        .latency_ms = 0u, /* UNKNOWN: camera invalid above, updates never run */
#endif
        .reloc_sigma_mm = CFG_MISSION_VISION_UPDATE_RELOC_SIGMA_MM,
        .reloc_sigma_rad = CFG_MISSION_VISION_UPDATE_RELOC_SIGMA_RAD,
        .map_edges = loc_edges,
        .map_edge_count = (uint8_t)CFG_FIELD_MAP_EDGES_MM_COUNT,
        .enabled_edge_kinds = loc_edge_kinds,
        .enabled_edge_kind_count =
            (uint8_t)CFG_MISSION_VISION_UPDATE_ENABLED_EDGE_KINDS_COUNT,
        .edge_min_score =
            (uint8_t)CFG_MISSION_VISION_UPDATE_EDGE_MIN_SCORE,
        .edge_min_len_mm = CFG_MISSION_VISION_UPDATE_EDGE_MIN_LEN_MM,
        .edge_sigma_mm = CFG_MISSION_VISION_UPDATE_EDGE_SIGMA_MM,
        .edge_sigma_rad = CFG_MISSION_VISION_UPDATE_EDGE_SIGMA_RAD,
        .edge_gate_rad = CFG_MISSION_VISION_UPDATE_EDGE_GATE_RAD,
        .edge_gate_mm = CFG_MISSION_VISION_UPDATE_EDGE_GATE_MM,
        .edge_end_margin_mm = CFG_MISSION_VISION_UPDATE_EDGE_END_MARGIN_MM,
        .edge_chi2 = CFG_MISSION_VISION_UPDATE_EDGE_CHI2};
    out->view_yaw_tol_deg = CFG_MISSION_VISION_UPDATE_VIEW_YAW_TOL_DEG;
    out->view_lift_tol_mm = CFG_MISSION_VISION_UPDATE_VIEW_LIFT_TOL_MM;
    out->view_settle_ms = CFG_MISSION_VISION_UPDATE_VIEW_SETTLE_MS;
    out->hold_timeout_ms = CFG_MISSION_VISION_UPDATE_HOLD_TIMEOUT_MS;
    out->reloc_timeout_ms = CFG_MISSION_VISION_UPDATE_RELOC_TIMEOUT_MS;
    out->reloc_reject_count = (uint8_t)CFG_MISSION_VISION_UPDATE_RELOC_REJECT_COUNT;
    out->reloc_reject_mm = CFG_MISSION_VISION_UPDATE_RELOC_REJECT_MM;
    out->reloc_confirm_mm = CFG_MISSION_VISION_UPDATE_RELOC_CONFIRM_MM;
    out->reloc_confirm_rad = CFG_MISSION_VISION_UPDATE_RELOC_CONFIRM_RAD;
    out->reloc_confirm_ms = CFG_MISSION_VISION_UPDATE_RELOC_CONFIRM_MS;
    /* Launch flow (M3-4): expand, then wait for a fix when the camera is valid. */
    out->launch = (LaunchConfig){
        .expand_timeout_ms = CFG_MISSION_LAUNCH_EXPAND_TIMEOUT_MS,
        .start_fix_timeout_ms = CFG_MISSION_LAUNCH_START_FIX_TIMEOUT_MS,
        .start_fix_required = (uint8_t)CFG_MISSION_LAUNCH_START_FIX_REQUIRED,
        .radar_rescan = (uint8_t)CFG_MISSION_LAUNCH_RADAR_RESCAN,
        .radar_scan_timeout_ms = CFG_MISSION_LAUNCH_RADAR_SCAN_TIMEOUT_MS};
    /* Site survey values and QR search / raw-dock behaviour (M3-2). */
    out->site = (SiteConfig){
        .turntable_center_mm = CFG_SITE_TURNTABLE_CENTER_MM,
        .qr_board_y_mm = CFG_SITE_QR_BOARD_Y_MM,
        .search_half_range_mm = CFG_SITE_SEARCH_HALF_RANGE_MM,
        .qr_dwell_ms = CFG_SITE_QR_DWELL_MS,
        .qr_step_mm = CFG_SITE_QR_STEP_MM,
        .qr_search_speed_mm_s = CFG_SITE_QR_SEARCH_SPEED_MM_S,
        .qr_timeout_ms = CFG_SITE_QR_TIMEOUT_MS,
        .raw_dock_dx_mm = CFG_SITE_RAW_DOCK_DX_MM};
    /* Aligner thresholds (M4-3); the core does not call the aligner until M5-1. */
    out->align = (AlignConfig){
        .tol_px = CFG_MISSION_MANIP_ALIGN_TOL_PX,
        .frames = (uint8_t)CFG_MISSION_MANIP_ALIGN_FRAMES,
        .max_age_ms = CFG_MISSION_MANIP_OBS_MAX_AGE_MS,
        .max_step_px = CFG_MISSION_MANIP_ALIGN_MAX_STEP_PX};
}
