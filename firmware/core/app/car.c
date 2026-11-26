#include "car.h"
#include "odometry.h"
#include "status.h"
#include "supervisor.h"
#include "telemetry.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Static singletons: the control task has a 2 KB stack, so every large object lives here. */
static CarConfig config;
static CarPorts ports;
static Localizer loc;
static Odometry odom;
static NavigationRoute route;
static bool route_ready, loc_route_reset;
static RadarStartup radar;
static bool radar_started;
/* M3-1: route is rebuilt for every accepted scan. route_scan is the radar.scans
 * value the current route was built from (0 = none); route_attempt_scan is the
 * last scans value a build was tried for. route_scratch holds a candidate route
 * until a build succeeds. */
static uint16_t route_scan;
static uint16_t route_attempt_scan;
static NavigationRoute route_scratch;
static VisionLink vision;
static TransportMission mission;
static NavigationReturn return_plan;
static uint8_t return_segment, return_checked_stage;
static bool returning;
static Aligner station_aligner;
static uint32_t station_command_id, station_still_ms;
static bool station_still;
static uint32_t target_survey_transfer;
static ArmCommand target_survey;
static uint8_t target_survey_rung;      /* next pick_ladder_mm entry */
static bool target_survey_settled;
static uint32_t target_survey_at_ms;    /* arrival at the current survey height */
static struct {
    uint32_t transfer_id, frame_id;
    unsigned matches;
} ring_votes;
static struct {
    uint32_t command_id, transfer_id, still_ms, frame_id;
    uint8_t matches;
} placement;
static CarState state = CAR_BOOT;
static StopReason stop = STOP_NONE;
static uint16_t round_id;
static uint32_t run_start_ms, last_step_ms;
static uint32_t idle_ms, last_wheel_ms, last_gyro_ms;
static bool have_wheel, have_gyro;
static uint8_t zone = 1;
static bool zone_known;
static bool start_prev, start_consumed;
static bool motors_on, fault_estop;
static BodyTwist twist;
/* M2-3 visual update state: loc_mode 0 TRACK / 1 HOLD / 2 RELOC. */
static uint8_t loc_mode;
static uint32_t hold_since_ms, reloc_since_ms;
static uint32_t fix_pose, fix_point, fix_rejected, fix_dropped;
static uint32_t fix_edge;
static float fix_shift_mm;
static uint8_t locu_rejects;
static float locu_drive_mm;
static uint8_t selfcheck;               /* first failed READY check this step (M3-3) */
static bool view_ready;
static uint32_t view_ready_ms;
/* M3-4 launch state: 0 none, 1 expand, 2 wait-fix (same values as
 * CarStatus.launch). The expand command uses an id range the gripper state
 * machine never reaches, so a repeated id just means "continue". */
#define LAUNCH_CMD_ID 0x80000000u
static uint8_t launch_phase;
static uint32_t launch_start_ms, launch_fix_start_ms, launch_fix_mark;
static uint8_t launch_fault;             /* 1 EXPAND, 2 NO_FIX */
/* M3-1 launch phase 3: a fresh grid scan runs concurrently with expand/wait-fix.
 * launch_scan_wait stays set until the post-press scan arrives or the timeout
 * lapses; launch_scan_mark is radar.scans when the rescan was issued. */
static bool launch_scan_wait;
static uint16_t launch_scan_mark;
/* M2-4b: pending relocation solution awaiting the confirming frame. */
static bool reloc_pending_valid;
static Pose2 reloc_pending;
static uint32_t reloc_pending_tf;
static char task_code[16];
static MissionState mission_before;
static SupervisorLimits limits;
static Follower follower;
static bool follow_begun, drill_active, fine_issued, fine_refused_pending;
static uint16_t follow_round;
static uint8_t follow_stage;
static uint32_t move_id, pending_move_id;
/* M3-2 site state: configured values plus the effective raw-dock offset. */
static Site site;
/* M3-2 QR search along the scan lane: dwell each offset, return to nominal. */
#define QR_OFF_MAX 32u
static float qr_off[QR_OFF_MAX];
static uint8_t qr_seq, qr_n, qr_ctrl;    /* ctrl: 0 idle, 1 dwell, 2 move, 3 return */
static uint32_t qr_t0;
static float qr_nx, qr_ny, qr_yaw_deg, qr_dir_x, qr_dir_y, qr_cur_off;
static NavigationPose qr_path[1];
static Pose2 qr_start;
static bool qr_armed, qr_begun, qr_displaced;
static uint8_t qr_report;   /* CarStatus.qr_search: stop index + 1, 0 idle */
static uint32_t dock_follow_id;
static TelemetryStep tstep;
static uint32_t step_no;
static uint8_t tl_buf[8192];   /* telemetry contract worst case ~4.4 KB + headroom */

static float rad(float deg) { return deg * 0.017453292519943295f; }
static float deg(float radians) { return radians * 57.29577951308232f; }

static bool valid_placement_config(const VisualPlacementConfig *cfg, bool stacked)
{
    const bool survey = cfg->pick_survey_mm[0] != 0.0f || cfg->pick_survey_mm[1] != 0.0f ||
                        cfg->pick_survey_mm[2] != 0.0f;
    const bool aim_view = cfg->pick_aim_view_mm[0] != 0.0f || cfg->pick_aim_view_mm[1] != 0.0f ||
                          cfg->pick_aim_view_mm[2] != 0.0f;
    const bool ladder = cfg->pick_ladder_mm[0] != 0.0f || cfg->pick_ladder_mm[1] != 0.0f ||
                        cfg->pick_ladder_mm[2] != 0.0f;
    if (cfg->pick_aim_prefer_travel & ~7u) return false;
    if (!cfg->enabled) return !cfg->ring_aim && cfg->pick_lift_mm == 0.0f &&
        cfg->inspect_alt_mm == 0.0f && cfg->support_survey_mm == 0.0f &&
        !survey && !aim_view && !ladder && !cfg->pick_aim_prefer_travel && !cfg->pick_keep_close_target;
    if (!Cam_Valid(&config.camera) || !isfinite(cfg->top_z_mm) ||
        cfg->top_z_mm <= 0.0f || !isfinite(cfg->inspect_lift_mm) ||
        cfg->inspect_lift_mm <= cfg->top_z_mm || cfg->inspect_lift_mm < config.tool.lift_min_mm ||
        cfg->inspect_lift_mm > config.tool.travel_mm || !config.align.max_age_ms ||
        !isfinite(cfg->tolerance_mm) || cfg->tolerance_mm <= 0.0f ||
        !cfg->settle_ms || cfg->settle_ms >= 3000u || cfg->frames < 2u) return false;
    if (cfg->ring_aim &&
        (!isfinite(cfg->ring_z_mm) || cfg->ring_z_mm < 0.0f || cfg->ring_z_mm >= cfg->top_z_mm ||
         !(cfg->release_lift_mm > cfg->top_z_mm && cfg->release_lift_mm >= config.tool.lift_min_mm &&
           cfg->release_lift_mm < cfg->inspect_lift_mm))) return false;
    const float material_height = cfg->top_z_mm - cfg->ring_z_mm;
    if (stacked && (!cfg->ring_aim || cfg->pick_lift_mm != 0.0f ||
        cfg->inspect_lift_mm + material_height > config.tool.travel_mm)) return false;
    if (cfg->support_survey_mm != 0.0f &&
        !(stacked && cfg->view_retry_ms > cfg->settle_ms && cfg->view_retry_ms < 2000u &&
          cfg->support_survey_mm > cfg->release_lift_mm + 2.0f * material_height + 2.0f &&
          cfg->support_survey_mm < config.tool.travel_mm - 2.0f)) return false;
    if (cfg->pick_lift_mm != 0.0f &&
        (!(cfg->pick_lift_mm > cfg->top_z_mm && cfg->pick_lift_mm >= config.tool.lift_min_mm &&
           cfg->pick_lift_mm + config.tool.proof_mm <= config.tool.travel_mm) ||
         !(cfg->pick_clamp_mm > 0.0f && cfg->pick_aim_mm >= cfg->pick_clamp_mm &&
           cfg->pick_aim_mm <= cfg->tolerance_mm) || !config.align.frames ||
         !(cfg->pick_reaim_mm == 0.0f || (cfg->pick_reaim_mm > cfg->pick_clamp_mm &&
           cfg->pick_reaim_mm <= 2.0f * cfg->pick_clamp_mm)))) return false;
    if (cfg->pick_keep_close_target &&
        !(cfg->pick_lift_mm > 0.0f && cfg->pick_reaim_mm > cfg->pick_clamp_mm &&
          cfg->pick_reaim_mm <= cfg->tolerance_mm)) return false;
    if (cfg->inspect_alt_mm != 0.0f || survey || ladder) {
        const float clear_height = cfg->top_z_mm + config.arm_geom.tcp_below_mm;
        if (!(cfg->view_retry_ms > cfg->settle_ms && cfg->view_retry_ms < 2000u &&
              config.arm_geom.tcp_below_mm > 0.0f)) return false;
        if (cfg->inspect_alt_mm != 0.0f &&
            !(cfg->inspect_alt_mm >= config.tool.lift_min_mm &&
              cfg->inspect_alt_mm > clear_height && cfg->inspect_alt_mm > cfg->release_lift_mm + 2.0f &&
              cfg->inspect_alt_mm < cfg->inspect_lift_mm - 2.0f && cfg->ring_aim)) return false;
        bool ladder_ended = false;
        for (unsigned i = 0u; i < 3u; ++i) {
            const float lift = cfg->pick_survey_mm[i];
            if (lift != 0.0f &&
                !(cfg->pick_lift_mm > 0.0f && lift >= config.tool.lift_min_mm &&
                  lift > fmaxf(clear_height, cfg->pick_lift_mm + config.tool.proof_mm) &&
                  lift < config.tool.travel_mm - 2.0f)) return false;
            const float rung = cfg->pick_ladder_mm[i];
            /* Same range checks as pick_survey_mm, and a ladder needs a ring
             * fallback height; entries are contiguous from index 0. */
            if (rung != 0.0f &&
                !(survey && cfg->pick_lift_mm > 0.0f && rung >= config.tool.lift_min_mm &&
                  rung > fmaxf(clear_height, cfg->pick_lift_mm + config.tool.proof_mm) &&
                  rung < config.tool.travel_mm - 2.0f)) return false;
            if (rung == 0.0f) ladder_ended = true;
            else if (ladder_ended) return false;
        }
    }
    for (unsigned i = 0u; i < 3u; ++i) {
        if (!isfinite(cfg->slot_mm[i][0]) || !isfinite(cfg->slot_mm[i][1])) return false;
        const float view = cfg->pick_aim_view_mm[i];
        if ((cfg->pick_aim_prefer_travel & (1u << i)) &&
            (view == 0.0f || cfg->view_retry_ms <= cfg->settle_ms || cfg->view_retry_ms >= 2000u))
            return false;
        if (view != 0.0f &&
            !(cfg->pick_lift_mm > 0.0f && config.arm_geom.tcp_below_mm > 0.0f &&
              view > cfg->top_z_mm + config.arm_geom.tcp_below_mm &&
              view > cfg->pick_lift_mm + config.tool.proof_mm &&
              view >= config.tool.lift_min_mm && view < config.tool.travel_mm - 2.0f)) return false;
        for (unsigned j = 0u; j < i; ++j) {
            if (hypotf(cfg->slot_mm[i][0] - cfg->slot_mm[j][0],
                       cfg->slot_mm[i][1] - cfg->slot_mm[j][1]) <= 2.0f * (cfg->tolerance_mm +
                         (cfg->pick_lift_mm > 0.0f ? cfg->pick_clamp_mm : 0.0f)))
                return false;
        }
    }
    return true;
}

static bool valid_docks(const ProcessDockProfile *cfg)
{
    if (!cfg->timeout_ms) return true;
    if (!(cfg->speed_mm_s > 0.0f && cfg->speed_mm_s <= config.cruise_mm_s) ||
        cfg->timeout_ms > config.time_limit_ms) return false;
    for (unsigned i = 0u; i < 3u; ++i) {
        const ProcessDock *dock = &cfg->slots[i];
        const float travel = hypotf(dock->dx_mm, dock->dy_mm);
        if (!(travel <= 100.0f && fabsf(dock->dyaw_deg) <= 45.0f) ||
            !isfinite(dock->sweep_clearance_mm) || dock->sweep_clearance_mm < 0.0f) return false;
        if (dock->sweep_clearance_mm == 0.0f && (travel > 0.0f || dock->dyaw_deg != 0.0f))
            return false;
    }
    return true;
}

static bool valid_carrier_config(void)
{
    const CarrierConfig *cfg = &config.carrier;
    if (!cfg->enabled) return true;
    if (!config.manip || !config.manip->sense || !(config.arm_geom.tcp_below_mm > 0.0f) ||
        !(cfg->pick_grip_mm > 0.0f && cfg->raw_grip_mm > 0.0f && cfg->process_grip_mm > 0.0f) ||
        !(cfg->release_clearance_mm >= 0.0f && cfg->release_clearance_mm <= 3.0f)) return false;
    const float minimum = fminf(cfg->pick_grip_mm, fminf(cfg->raw_grip_mm, cfg->process_grip_mm));
    const float maximum = fmaxf(cfg->pick_grip_mm + config.tool.proof_mm,
                               fmaxf(cfg->raw_grip_mm, cfg->process_grip_mm) + cfg->release_clearance_mm);
    for (unsigned i = 0u; i < 3u; ++i) {
        const float *bay = cfg->bay_mm[i];
        const float base_lift = bay[2] + config.arm_geom.tcp_below_mm;
        if (!isfinite(bay[0]) || !isfinite(bay[1]) ||
            !(bay[2] > 0.0f && base_lift + minimum >= config.tool.lift_min_mm &&
              base_lift + maximum <= config.tool.travel_mm)) return false;
        for (unsigned j = 0u; j < i; ++j) {
            if (bay[0] == cfg->bay_mm[j][0] && bay[1] == cfg->bay_mm[j][1]) return false;
        }
    }
    return true;
}

static bool carrier_target(ManipEvidence *out)
{
    const MissionTransfer *transfer = &mission.transfer;
    if (transfer->slot < 1u || transfer->slot > 3u) return false;
    const CarrierConfig *cfg = &config.carrier;
    const float *bay = cfg->bay_mm[transfer->slot - 1u];
    float angle, slide, base_move[2];
    if (Arm_Solve(&config.arm_geom, &config.arm_reach, bay, &angle, &slide, base_move) != ARM_OK)
        return false;
    float grip = transfer->pick ? cfg->pick_grip_mm :
                 transfer->station == VISION_RAW ? cfg->raw_grip_mm : cfg->process_grip_mm;
    if (!transfer->pick) grip += cfg->release_clearance_mm;
    out->target = (GripperPose){deg(angle), bay[2] + grip + config.arm_geom.tcp_below_mm, slide,
                               config.tool.open_mm};
    return true;
}

/* drill selects one of seven chassis paths; anything larger is a broken config. */
static bool config_ok(void)
{
    if (!Mecanum_ConfigValid(&config.wheels) || config.drill > 7u ||
        !(config.localizer.gyro_scale >= 0.9f && config.localizer.gyro_scale <= 1.1f) ||
        !valid_placement_config(&config.process_place, false) || !valid_docks(&config.process_docks) ||
        !valid_placement_config(&config.buffer_place, true) || !valid_docks(&config.buffer_docks) ||
        !valid_carrier_config()) return false;
    if (config.time_budget.transfer_ms &&
        (!(config.time_budget.speed_mm_s > 0.0f) ||
         !(config.time_budget.speed_mm_s <= config.cruise_mm_s) ||
         !config.time_limit_ms || config.time_budget.reserve_ms >= config.time_limit_ms)) return false;
    if (!config.raw_pickup.enabled) return config.raw_pickup.aim_view_mm == 0.0f;
    const float lift = config.raw_pickup.grasp_z_mm + config.arm_geom.tcp_below_mm;
    return Cam_Valid(&config.camera) && isfinite(config.raw_pickup.top_z_mm) &&
           config.raw_pickup.grasp_z_mm >= 0.0f && config.raw_pickup.grasp_z_mm < config.raw_pickup.top_z_mm &&
           config.arm_geom.tcp_below_mm > 0.0f && lift > config.raw_pickup.top_z_mm &&
           lift >= config.tool.lift_min_mm && lift + config.tool.proof_mm <= config.tool.travel_mm &&
           config.align.frames > 0u && config.align.tol_px > 0.0f && config.align.max_age_ms > 0u &&
           config.raw_pickup.settle_ms > 0u && isfinite(config.raw_pickup.clamp_tol_mm) &&
           config.raw_pickup.clamp_tol_mm >= 0.0f &&
           (config.raw_pickup.aim_view_mm == 0.0f ||
            (config.raw_pickup.clamp_tol_mm > 0.0f && config.raw_pickup.aim_view_mm >= config.tool.lift_min_mm &&
             config.raw_pickup.aim_view_mm > config.raw_pickup.top_z_mm + config.arm_geom.tcp_below_mm &&
             config.raw_pickup.aim_view_mm > lift + config.tool.proof_mm &&
             config.raw_pickup.aim_view_mm < config.tool.travel_mm - 2.0f)) &&
           (config.raw_pickup.close_reaim_limit_mm == 0.0f ||
            (config.raw_pickup.close_reaim_limit_mm > config.raw_pickup.clamp_tol_mm &&
             config.raw_pickup.close_reaim_limit_mm <= 2.0f * config.raw_pickup.clamp_tol_mm &&
             config.raw_pickup.clamp_tol_mm > 0.0f));
}

static bool settled_station_frame(const ArmFeedback *arm, const MissionFeedback *fb,
                                  const VisionObservation *obs, uint32_t settle_ms, uint32_t now)
{
    const bool still = arm->valid && !arm->moving && !arm->limit_fault &&
                       now - arm->ms <= 150u && fb->base_stopped && fb->gripper.vision_alive;
    if (!station_still || !still || arm->applied_id != station_command_id) {
        station_still = still;
        station_command_id = arm->applied_id;
        station_still_ms = now;
        Aligner_Reset(&station_aligner);
        return false;
    }
    const uint32_t age = now - obs->received_ms;
    const uint32_t at_rest = now - station_still_ms;
    if (at_rest < settle_ms || age > at_rest - settle_ms || !obs->ok || !obs->stable) {
        Aligner_Reset(&station_aligner);
        return false;
    }
    return true;
}

static bool placement_at_slot(const VisualPlacementConfig *cfg, const MissionFeedback *fb,
                              const ArmFeedback *arm, const VisionObservation *obs,
                              float plane_z_mm, float tolerance_mm);

static bool sense_pickup(const ArmFeedback *arm, uint32_t now, MissionFeedback *fb,
                         ManipEvidence *out, bool process)
{
    const VisionDiagnostics *v = &vision.diagnostics;
    const VisionObservation *obs = &v->observation;
    fb->gripper.visual_pick = true;
    fb->gripper.vision_alive = v->peer_alive && v->mode_confirmed;
    const VisualPickupConfig *raw = &config.raw_pickup;
    const VisualPlacementConfig *cfg = &config.process_place;
    const float top = process ? cfg->top_z_mm : raw->top_z_mm;
    if (!settled_station_frame(arm, fb, obs, process ? cfg->settle_ms : raw->settle_ms, now)) return false;
    if (process && !placement_at_slot(cfg, fb, arm, obs, top, cfg->tolerance_mm + cfg->pick_clamp_mm)) {
        fb->gripper.visual_conflict = true;
        Aligner_Reset(&station_aligner);
        return false;
    }
    const bool close = mission.gripper.stage == GRIP_CLAMP;
    const bool checking_close_target = mission.gripper.close_target_locked;
    const float aim_tolerance = checking_close_target ? cfg->tolerance_mm : cfg->pick_aim_mm;
    const float tolerance = process ? (close ? cfg->pick_clamp_mm : aim_tolerance)
                                    : (close || raw->aim_view_mm > 0.0f ? raw->clamp_tol_mm : 0.0f);
    const AlignTask task = {.transfer_id = mission.transfer.id, .mode = mission.scan.mode,
                            .station = mission.scan.station, .target_id = mission.scan.target_id,
                            .plane_z_mm = top,
                            .grip_lift_mm = process ? cfg->pick_lift_mm
                                         : raw->grasp_z_mm + config.arm_geom.tcp_below_mm,
                            .gap_mm = config.tool.open_mm,
                            .planar_tol_mm = tolerance};
    AlignResult r;
    if (!Aligner_Step(&station_aligner, &config.align, &task, obs, arm, now, &config.camera,
                      &config.camera_arm, &config.arm_geom, &config.arm_reach, &r)) return false;
    fb->gripper.visual_conflict = r.reach != ARM_OK || !r.within_tolerance;
    const float reaim_limit = process ? cfg->pick_reaim_mm : raw->close_reaim_limit_mm;
    if (close && tolerance > 0.0f && reaim_limit > 0.0f &&
        r.reach == ARM_OK && !r.within_tolerance) {
        float current[2], observed[2];
        Arm_Tcp(&config.arm_geom, rad(arm->actual.yaw_deg), arm->actual.slide_mm, current);
        Arm_Tcp(&config.arm_geom, rad(r.target.yaw_deg), r.target.slide_mm, observed);
        const float error = hypotf(current[0] - observed[0], current[1] - observed[1]);
        fb->gripper.close_reaim = error <= reaim_limit;
        fb->gripper.keep_close_target = process && cfg->pick_keep_close_target;
    }
    out->target_id = r.reach == ARM_OK ? task.transfer_id : 0u;
    out->target = r.target;
    out->checked_transfer = task.transfer_id;
    out->target_frame_id = r.target_frame_id;
    out->target_camera_id = r.camera_id;
    out->alignment_frame_id = r.alignment_frame_id;
    out->alignment_camera_id = r.camera_id;
    out->aligned = r.aligned;
    return true;
}

static bool placement_at_slot(const VisualPlacementConfig *cfg, const MissionFeedback *fb,
                              const ArmFeedback *arm, const VisionObservation *obs,
                              float plane_z_mm, float tolerance_mm)
{
    const CameraView view = {rad(arm->actual.yaw_deg), arm->actual.lift_mm};
    if (!(obs->u_px >= 0.0f && obs->u_px < 640.0f &&
          obs->v_px >= 0.0f && obs->v_px < 360.0f)) return false;
    float body[2];
    if (!Cam_PixelToBody(&config.camera, &config.camera_arm, &view,
                         obs->u_px, obs->v_px, plane_z_mm, body)) return false;
    const float *slot = cfg->slot_mm[mission.transfer.slot - 1u];
    const NavigationPose *dock = &mission.route->points[mission.stage]
        [mission.route->count[mission.stage] - 1u];
    const float c_base = cosf(rad(fb->base.yaw_deg)), s_base = sinf(rad(fb->base.yaw_deg));
    const float c_dock = cosf(rad(dock->yaw_deg)), s_dock = sinf(rad(dock->yaw_deg));
    const float x = fb->base.x_mm + c_base * body[0] - s_base * body[1]
                    - (dock->x_mm + c_dock * slot[0] - s_dock * slot[1]);
    const float y = fb->base.y_mm + s_base * body[0] + c_base * body[1]
                    - (dock->y_mm + s_dock * slot[0] + c_dock * slot[1]);
    return hypotf(x, y) <= tolerance_mm;
}

static bool sense_placement_target(const VisualPlacementConfig *cfg, float layer_offset,
                                   const ArmFeedback *arm, uint32_t now, const MissionFeedback *fb,
                                   ManipEvidence *out)
{
    const VisionObservation *obs = &vision.diagnostics.observation;
    const float target_z = cfg->ring_z_mm + layer_offset;
    if (ring_votes.transfer_id != mission.transfer.id) {
        ring_votes.transfer_id = mission.transfer.id;
        ring_votes.frame_id = 0u;
        ring_votes.matches = 0u;
    }
    if (!settled_station_frame(arm, fb, obs, cfg->settle_ms, now) ||
        !placement_at_slot(cfg, fb, arm, obs, target_z, cfg->tolerance_mm)) {
        ring_votes.matches = 0u;
        return false;
    }
    const AlignTask task = {.transfer_id = mission.transfer.id, .mode = mission.scan.mode,
                            .station = mission.scan.station, .target_id = mission.scan.target_id,
                            .plane_z_mm = target_z, .grip_lift_mm = cfg->release_lift_mm + layer_offset,
                            .gap_mm = config.tool.open_mm};
    AlignResult r;
    if (!Aligner_Step(&station_aligner, &config.align, &task, obs, arm, now, &config.camera,
                      &config.camera_arm, &config.arm_geom, &config.arm_reach, &r) ||
        r.reach != ARM_OK) {
        ring_votes.matches = 0u;
        return false;
    }
    if (r.target_frame_id > ring_votes.frame_id) {
        ring_votes.frame_id = r.target_frame_id;
        if (ring_votes.matches < cfg->frames) ++ring_votes.matches;
    }
    if (r.target_frame_id != ring_votes.frame_id) return false;
    out->aligned = ring_votes.matches >= cfg->frames;
    out->target_id = out->aligned ? task.transfer_id : 0u;
    out->checked_transfer = task.transfer_id;
    out->target = r.target;
    out->target_frame_id = r.target_frame_id;
    out->target_camera_id = r.camera_id;
    out->alignment_frame_id = r.target_frame_id;
    out->alignment_camera_id = r.camera_id;
    return true;
}

static bool sense_placement(const VisualPlacementConfig *cfg, float layer_offset,
                            const ArmFeedback *arm, uint32_t now, const MissionFeedback *fb,
                            ManipEvidence *out)
{
    const VisionDiagnostics *v = &vision.diagnostics;
    const VisionObservation *obs = &v->observation;
    const GripperCommand *inspection = &mission.gripper.command;
    if (!fb->base_stopped || !arm->valid || arm->moving || arm->limit_fault ||
        arm->contact || arm->holding || now - arm->ms > 150u ||
        !v->peer_alive || !v->mode_confirmed || !inspection->command_id ||
        arm->applied_id != inspection->command_id || inspection->axes != GRIP_LIFT ||
        !(fabsf(arm->actual.lift_mm - inspection->target.lift_mm) <= 2.0f) ||
        !(fabsf(arm->actual.yaw_deg - mission.gripper.target.yaw_deg) <= 2.0f) ||
        !(fabsf(arm->actual.slide_mm - mission.gripper.target.slide_mm) <= 2.0f)) {
        placement.command_id = 0u;
        return false;
    }
    if (inspection->command_id != placement.command_id ||
        mission.transfer.id != placement.transfer_id) {
        placement.command_id = inspection->command_id;
        placement.transfer_id = mission.transfer.id;
        placement.still_ms = now;
        placement.frame_id = obs->frame_id;
        placement.matches = 0u;
        return false;
    }
    const uint32_t age = now - obs->received_ms;
    const uint32_t at_rest = now - placement.still_ms;
    if (at_rest < cfg->settle_ms || age > at_rest - cfg->settle_ms ||
        age > config.align.max_age_ms || !obs->valid || !obs->ok || !obs->stable ||
        obs->simulated || !obs->frame_present || !obs->has_pixels ||
        obs->camera_id != VISION_CAMERA_ARM || obs->mode != VISION_COLOR ||
        obs->station != mission.transfer.station || obs->target_id != mission.transfer.color ||
        !placement_at_slot(cfg, fb, arm, obs, cfg->top_z_mm + layer_offset, cfg->tolerance_mm)) {
        placement.matches = 0u;
        return false;
    }
    if (obs->frame_id > placement.frame_id) {
        placement.frame_id = obs->frame_id;
        if (placement.matches < cfg->frames) ++placement.matches;
    }
    if (obs->frame_id != placement.frame_id || placement.matches < cfg->frames) return false;
    out->target_frame_id = obs->frame_id;
    out->target_camera_id = obs->camera_id;
    out->checked_transfer = mission.transfer.id;
    out->placement_confirmed = true;
    return true;
}

/* Change only lift while waiting at a stationary, audited workcell dock.
 * Gripper_Begin always raises to the travel height before horizontal motion. */
static bool target_survey_tick(const VisualPlacementConfig *cfg, const ArmFeedback *arm,
                               MissionFeedback *fb, uint32_t now, float height,
                               bool loaded, bool usable)
{
    if (height == 0.0f) return usable;
    if (target_survey_transfer != mission.transfer.id) {
        target_survey_transfer = mission.transfer.id;
        target_survey.id = 0u;
        target_survey_rung = 0u;
        target_survey_settled = false;
    }
    const bool safe_gap = loaded ? arm->actual.gap_mm > 2.0f &&
                                   arm->actual.gap_mm < config.tool.open_mm - 2.0f :
                                   fabsf(arm->actual.gap_mm - config.tool.open_mm) <= 2.0f;
    const bool safe_arm = arm->valid && !arm->limit_fault && now - arm->ms <= 150u &&
                          arm->contact == loaded && arm->holding == loaded && safe_gap &&
                          fabsf(arm->actual.yaw_deg - config.tool.drive_yaw_deg) <= config.view_yaw_tol_deg &&
                          fabsf(arm->actual.slide_mm - config.tool.stow_slide_mm) <= 2.0f;
    if (target_survey.id) {
        if (!safe_arm || !fb->gripper.vision_alive) {
            Mission_Stop(&mission, MISSION_TOOL);
            return false;
        }
        if (arm->moving || arm->applied_id != target_survey.id ||
            fabsf(arm->actual.lift_mm - target_survey.target.lift_mm) > 2.0f) {
            target_survey_settled = false;
            return false;
        }
        if (!target_survey_settled) {
            target_survey_settled = true;
            target_survey_at_ms = now;
        }
        if (usable) return true;
        /* Nothing usable from this height either: step to the next ladder height. */
        if (!loaded && target_survey_rung < 3u && cfg->pick_ladder_mm[target_survey_rung] != 0.0f &&
            now - target_survey_at_ms >= cfg->view_retry_ms) {
            target_survey = (ArmCommand){.id = ++mission.gripper.next_id, .axes = GRIP_LIFT,
                                         .target = {.lift_mm = cfg->pick_ladder_mm[target_survey_rung++]}};
            target_survey_settled = false;
        }
        return false;
    }
    if (!usable && safe_arm && fb->enabled && fb->base_valid && fb->base_stopped &&
        fb->tool_clear_for_drive && fb->gripper.vision_alive &&
        Navigation_At(&fb->base, &mission.base_target) && mission.gripper.may_hold == loaded &&
        mission.gripper.holding == loaded && now - mission.since_ms >= cfg->view_retry_ms) {
        target_survey = (ArmCommand){.id = ++mission.gripper.next_id, .axes = GRIP_LIFT,
                                     .target = {.lift_mm = height}};
    }
    return usable;
}

static void write_zero_rpm(void)
{
    static const float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (ports.wheels_set_rpm) {
        tstep.calls |= 1u;
        if (ports.wheels_set_rpm(zero)) tstep.calls |= 2u;
        if (tstep.wheel_kind != 2u) {
            tstep.wheel_kind = 1u;
            memcpy(tstep.rpm, zero, sizeof(tstep.rpm));
        }
    }
    twist = (BodyTwist){0};
}

/* Chassis drill paths for RB-3 (config/mission.json "drill" 1-7), local frame:
 * yaw 0 faces +Y, car right is +X. Heading-only nodes have zero-length segments. */
static const NavigationPose drill_paths[7][5] = {
    {{0, 1000, 0}},
    {{1000, 0, 0}},
    {{-1000, 0, 0}},
    {{0, 0, 120}, {0, 0, -120}, {0, 0, 0}},
    {{0, 0, -120}, {0, 0, 120}, {0, 0, 0}},
    {{0, 1000, 0}, {-1000, 1000, 90}, {-1000, 0, 180}, {0, 0, -90}, {0, 0, 0}},
    {{0, 1000, 0}, {1000, 1000, 0}, {1000, 0, 0}, {0, 0, 0}},
};
static const uint8_t drill_counts[7] = {1u, 1u, 1u, 3u, 3u, 5u, 4u};

static void radar_begin(uint32_t now)
{
    RadarProfile profile = config.radar;
    profile.zone = zone;
    if (!Radar_Begin(&radar, &profile, now)) return;
    radar_started = true;
    route_ready = false;
    route_scan = 0u;
    route_attempt_scan = 0u;
    loc_route_reset = false;
    launch_scan_wait = false;
}

/* Build a candidate route for scan id `scan` into route_scratch and commit it
 * only on success (route, route_ready, route_scan). A failed build changes
 * nothing: the previous route stays committed. */
static bool commit_route(uint16_t scan)
{
    route_attempt_scan = scan;
    if (!Navigation_Build(&route_scratch, &config.field[zone - 1u], true,
                          radar.grids, radar.grid_count, site.raw_dock_dx_mm))
        return false;
    route = route_scratch;
    route_ready = true;
    route_scan = scan;
    return true;
}

/* M3-1 launch phase 3 bookkeeping: a fresh grid scan runs concurrently with
 * the expand/wait-fix phases. A new accepted scan ends the wait and rebuilds;
 * a failed or timed-out rescan keeps the old route. */
static void launch_scan_step(uint32_t now)
{
    if (!launch_scan_wait) return;
    if (radar.scans != launch_scan_mark) {
        launch_scan_wait = false;
        (void)commit_route(radar.scans);
    } else if ((uint32_t)(now - launch_start_ms) >=
               config.launch.radar_scan_timeout_ms) {
        launch_scan_wait = false;
    }
}

static float lane_normal_rad(void)
{
    /* Principal-axis fallback for segments outside the lane table (02 section 5.5). */
    return 0.5f * atan2f(2.0f * loc.P[0][1], loc.P[0][0] - loc.P[1][1]);
}

static float cur_lane_normal = 0.0f, cur_lane_clearance = 1e9f;

/* Real lane lookup for the localizer gate: on an active follow segment the normal is the
 * segment direction + 90 deg and the clearance comes from the matching lane-table entry;
 * anything else falls back to the principal axis and the narrowest clearance. */
static void update_lane(void)
{
    cur_lane_normal = lane_normal_rad();
    cur_lane_clearance = config.ignore_lane_clearance || config.drill ? 1e9f
                                                                    : config.lane_clearance_mm;
    if (mission.state == MISSION_DOCK) {
        /* Use the largest covariance direction for the complete audited sweep. */
        cur_lane_clearance = mission.dock_clearance_mm;
        return;
    }
    if (config.ignore_lane_clearance || config.drill) return;
    float ax, ay, bx, by;
    if (!Follow_Segment(&follower, &ax, &ay, &bx, &by)) return;
    for (unsigned i = 0; i < config.lanes.count; ++i) {
        const LaneSegment *l = &config.lanes.v[i];
        const bool fwd = hypotf(l->ax_mm - ax, l->ay_mm - ay) <= 1.0f &&
                         hypotf(l->bx_mm - bx, l->by_mm - by) <= 1.0f;
        const bool rev = hypotf(l->ax_mm - bx, l->ay_mm - by) <= 1.0f &&
                         hypotf(l->bx_mm - ax, l->by_mm - ay) <= 1.0f;
        if (fwd || rev) {
            cur_lane_normal = atan2f(by - ay, bx - ax) + 1.5707963267948966f;
            cur_lane_clearance = l->clearance_mm;
            return;
        }
    }
}

/* READY self-check from 3.1 step 5, returning the first failed reason in the
 * M3-3 order CONFIG, ESTOP, WHEEL, IMU, ROUTE, BIAS, VISION, ARM, TOOL
 * (SELF_OK when all pass). Drill mode checks only the first five: config,
 * estop, fresh wheel/IMU samples and learned gyro bias. ROUTE outranks BIAS
 * because bias learning only starts at the first route's Loc_Reset: a car
 * without a routable scan must not point whoever debugs the radar link at
 * the gyro. The radar itself is a condition only before the round starts -
 * after departure it is parked and must not produce ROUTE reports. */
static uint8_t self_check(const ArmFeedback *arm, uint32_t now, bool estop)
{
    if (!config_ok()) return SELF_CONFIG;
    if (estop) return SELF_ESTOP;
    if (!have_wheel || now - last_wheel_ms > config.localizer.sensor_timeout_ms)
        return SELF_WHEEL;
    if (!have_gyro || now - last_gyro_ms > config.localizer.sensor_timeout_ms)
        return SELF_IMU;
    if (!config.drill &&
        (!route_ready || (round_id == 0u && radar.state != RADAR_READY)))
        return SELF_ROUTE;
    if (!Loc_BiasReady(&loc)) return SELF_BIAS;   /* M1-9: bias_ready_ms learned */
    if (config.drill) return SELF_OK;
    if (!vision.diagnostics.peer_alive) return SELF_VISION;
    if (!arm->valid || arm->limit_fault) return SELF_ARM;
    if (fabsf(arm->actual.lift_mm - config.tool.travel_mm) > 2.0f ||
        fabsf(arm->actual.slide_mm - config.tool.stow_slide_mm) > 2.0f)
        return SELF_TOOL;
    return SELF_OK;
}

/* M3-2 QR search: while the mission waits in MISSION_QR the car may shuffle
 * along the scan lane through the offset sequence 0, +step, -step, +2*step,
 * -2*step, ... up to +-search_half_range_mm, dwelling qr_dwell_ms per stop.
 * A latched task code (even mid-move) ends the search: the car returns to
 * the nominal scan point, stops, and only then does the mission advance.
 * mission.qr_code / mission.state are read from the previous tick's
 * Mission_Tick; qr_displaced becomes fb.qr_search for this tick's tick. */
static void qr_tick(uint32_t now)
{
    if (mission.state != MISSION_QR) {
        if (qr_armed) {
            qr_armed = false;
            qr_ctrl = 0u;
            qr_displaced = false;
            qr_begun = false;
            qr_report = 0u;
        }
        return;
    }
    if (!qr_armed) {
        qr_armed = true;
        const NavigationPose *dock = &route.points[0][route.count[0] - 1u];
        qr_nx = dock->x_mm;
        qr_ny = dock->y_mm;
        qr_yaw_deg = dock->yaw_deg;
        /* Lane direction at the scan point: the dock heading (yaw 0 faces
         * +Y), so the search runs along the direction the QR camera faces. */
        const float yr = dock->yaw_deg * 0.017453292519943295f;
        qr_dir_x = sinf(yr);
        qr_dir_y = cosf(yr);
        qr_n = 0u;
        qr_off[qr_n++] = 0.0f;
        const float step = config.site.qr_step_mm;
        const float range = config.site.search_half_range_mm;
        if (step > 0.0f) {
            for (uint8_t k = 1u; qr_n < QR_OFF_MAX; ++k) {
                const float off = ((float)((k + 1u) / 2u)) * step *
                                  ((k & 1u) ? 1.0f : -1.0f);
                if (fabsf(off) > range) break;
                qr_off[qr_n++] = off;
            }
        }
        qr_seq = 0u;
        qr_ctrl = 1u;
        qr_t0 = now;
        qr_cur_off = 0.0f;
        qr_displaced = false;
        qr_begun = false;
        qr_report = 0u;             /* nominal dwell: not searching yet */
        return;
    }
    if (mission.qr_code) {
        if (!qr_displaced) return;      /* nominal dwell: mission departs itself */
        if (qr_ctrl != 3u) {
            qr_ctrl = 3u;
            qr_seq = 0u;
            qr_report = 1u;         /* returning to stop index 0 */
            qr_t0 = now;
            qr_path[0] = (NavigationPose){qr_nx, qr_ny, qr_yaw_deg};
            qr_start = (Pose2){loc.pose.x_mm, loc.pose.y_mm, loc.pose.yaw_rad};
            qr_begun = false;           /* re-begin with the return path */
        }
    }
    const bool still = Loc_WheelsStill(&loc);
    if (qr_ctrl == 1u) {
        if (!still) {
            qr_t0 = now;
        } else if ((uint32_t)(now - qr_t0) >= config.site.qr_dwell_ms) {
            const uint8_t next = (uint8_t)((qr_seq + 1u) % qr_n);
            const float off = qr_off[next];
            qr_seq = next;
            if (off == qr_cur_off) {
                qr_t0 = now;            /* single-position search: re-dwell */
            } else {
                qr_path[0] = (NavigationPose){qr_nx + qr_dir_x * off,
                                              qr_ny + qr_dir_y * off, qr_yaw_deg};
                qr_start = (Pose2){loc.pose.x_mm, loc.pose.y_mm, loc.pose.yaw_rad};
                qr_ctrl = 2u;
                qr_cur_off = off;
                qr_displaced = true;
                qr_report = (uint8_t)(next + 1u);
            }
        }
    } else if (qr_ctrl == 2u) {
        if (Follow_State(&follower) == FOLLOW_DONE && still) {
            qr_ctrl = 1u;
            qr_displaced = qr_off[qr_seq] != 0.0f;
            qr_report = qr_displaced ? (uint8_t)(qr_seq + 1u) : 0u;
            qr_t0 = now;
        }
    } else if (qr_ctrl == 3u) {
        if (Follow_State(&follower) == FOLLOW_DONE && still) {
            qr_ctrl = 0u;
            qr_displaced = false;
            qr_begun = false;
            qr_report = 0u;
        }
    }
}

/* Mission_Start plus the site QR timeout (the mission module keeps its own
 * 12 s default for direct callers). */
static bool mission_started(uint32_t now)
{
    if (!Mission_Start(&mission, &route, &config.tool, now)) return false;
    mission.qr_timeout_ms = config.site.qr_timeout_ms;
    if (config.process_docks.timeout_ms) mission.process_docks = &config.process_docks;
    if (config.buffer_docks.timeout_ms) mission.buffer_docks = &config.buffer_docks;
    return true;
}

/* M3-1: the round has started — the radar's job is done and it is parked so a
 * later link loss can no longer stop the mission. */
static bool launch_finish(uint32_t now)
{
    if (!mission_started(now)) return false;
    Radar_Park(&radar);
    return true;
}

static bool begin_return_segment(void)
{
    const NavigationReturnSegment *segment = &return_plan.segments[return_segment];
    const NavigationPose *s = &segment->start;
    fine_issued = fine_refused_pending = false;
    return Follow_Begin(&follower, segment->points, segment->count,
                        (Pose2){s->x_mm, s->y_mm, rad(s->yaw_deg)});
}

static bool build_return(uint8_t completed_stage, const NavigationPose *pose)
{
    const MissionTimeBudget *cfg = &config.time_budget;
    const FollowConfig *follow = &config.follower;
    const NavigationReturnBudget estimate = {
        .speed_mm_s = fminf(cfg->speed_mm_s, follow->cruise_mm_s),
        .accel_mm_s2 = follow->accel_mm_s2,
        .turn_deg_s = deg(follow->turn_rad_s),
        .turn_accel_deg_s2 = deg(follow->turn_accel_rad_s2),
        .waypoint_allowance_ms = 300u, .segment_allowance_ms = follow->fine_timeout_ms,
        .reserve_ms = cfg->reserve_ms
    };
    return Navigation_BuildReturn(&return_plan, &route, &config.field[zone - 1u].start,
                                  completed_stage, pose, &estimate);
}

static bool can_return(const MissionFeedback *fb)
{
    return fb->enabled && fb->base_valid && fb->base_stopped && fb->tool_clear_for_drive &&
           !mission.gripper.may_hold && !mission.gripper.holding;
}

static void depart_for_home(void)
{
    return_segment = 0u;
    if (!return_plan.count || !begin_return_segment()) {
        Mission_Stop(&mission, MISSION_TIMEOUT);
        return;
    }
    returning = true;
    follow_begun = true;
    mission.drive = true;
    mission.state = MISSION_DRIVE;
    mission.stage = PP_MAX_STAGES - 1u;
    mission.waypoint = 0u;
    mission.base_target = route.initial;
}

/* Only interrupt the mission at a verified stationary dock between transfers.
 * The hard limit also applies while an actuator or a return segment is active. */
static bool time_budget_step(const MissionFeedback *fb, uint32_t now)
{
    const MissionTimeBudget *cfg = &config.time_budget;
    if (!cfg->transfer_ms || drill_active) return false;
    const uint32_t elapsed = now - run_start_ms;
    if (elapsed >= config.time_limit_ms) {
        Mission_Stop(&mission, MISSION_TIMEOUT);
        returning = false;
        return true;
    }
    if (returning) {
        if (!fb->enabled || !fb->base_valid || !fb->tool_clear_for_drive) {
            Mission_Stop(&mission, !fb->enabled ? MISSION_LINK :
                         !fb->base_valid ? MISSION_POSE : MISSION_TOOL);
            returning = false;
        } else if (Follow_State(&follower) == FOLLOW_DONE && fb->base_stopped) {
            ++return_segment;
            if (return_segment == return_plan.count && Navigation_At(&fb->base, &route.initial)) {
                mission.state = MISSION_DONE;
                mission.drive = false;
                returning = false;
            } else if (return_segment >= return_plan.count || !begin_return_segment()) {
                Mission_Stop(&mission, MISSION_POSE);
                returning = false;
            }
        }
        return true;
    }
    const bool start_dock_move = mission.state == MISSION_DOCK && !mission.dock_slot &&
                                 mission.dock_goal && dock_follow_id != mission.dock_move_id;
    const NavigationPose *station = start_dock_move ? &mission.dock_start : &mission.base_target;
    if ((!start_dock_move && (mission.state != MISSION_TARGET || mission.dock_slot)) ||
        !can_return(fb) || !Navigation_At(&fb->base, station)) return false;
    if (return_checked_stage != mission.stage) {
        build_return(mission.stage, &fb->base);
        return_checked_stage = mission.stage;
    }
    const uint32_t remaining = config.time_limit_ms - elapsed;
    const uint32_t eta = return_plan.count ? return_plan.eta_ms : cfg->reserve_ms;
    const uint64_t work = (uint64_t)cfg->transfer_ms +
        (start_dock_move ? (uint64_t)cfg->transfer_ms + 2ull * mission.dock_timeout_ms : 0u);
    if (remaining > eta && remaining - eta > work) return false;
    depart_for_home();
    return true;
}

static void check_next_leg(const MissionFeedback *fb, uint32_t now)
{
    const MissionTimeBudget *cfg = &config.time_budget;
    const uint8_t next = mission.stage;
    if (!cfg->transfer_ms || mission.state != MISSION_DRIVE || returning ||
        (mission_before != MISSION_GRIP && mission_before != MISSION_DOCK) ||
        next < 2u || next >= PP_MAX_STAGES - 1u ||
        !can_return(fb)) return;
    if (!build_return(next - 1u, &fb->base)) return;
    const uint32_t current_eta = return_plan.eta_ms;
    const NavigationPose *dock = &route.points[next][route.count[next] - 1u];
    /* Evaluate the next dock as a budget only. Rebuild from actual stopped
     * feedback before executing any reverse segment. */
    const bool next_possible = build_return(next, dock);
    const uint32_t next_eta = return_plan.eta_ms;
    return_checked_stage = UINT8_MAX;
    if (next_possible && next_eta >= current_eta &&
        (uint64_t)next_eta + (next_eta - current_eta) + cfg->transfer_ms <
            config.time_limit_ms - (now - run_start_ms)) return;
    build_return(next - 1u, &fb->base);
    depart_for_home();
}

static void reset_for_route(uint32_t now)
{
    loc_route_reset = true;
    Loc_Reset(&loc, (Pose2){route.initial.x_mm, route.initial.y_mm,
                            rad(route.initial.yaw_deg)},
              config.start_sigma_mm, config.start_sigma_rad, now);
}

/* ---- M2-3 visual update ---------------------------------------------------- */

static uint32_t frame_tf(const VisionFeatures *f)
{
    return f->received_ms - f->age_ms - config.locu.latency_ms;
}

static bool view_pose_ok(const ArmFeedback *arm)
{
    return arm->valid && !arm->moving &&
           fabsf(arm->actual.yaw_deg - config.tool.drive_yaw_deg) <= config.view_yaw_tol_deg &&
           fabsf(arm->actual.lift_mm - config.tool.travel_mm) <= config.view_lift_tol_mm;
}

static float wrap_ang(float a)
{
    while (a > 3.14159265358979323846f) a -= 6.28318530717958647692f;
    while (a < -3.14159265358979323846f) a += 6.28318530717958647692f;
    return a;
}

static void reloc_frame(const VisionFeatures *f, uint32_t now);

static void vision_frame(const VisionFeatures *f, uint32_t now)
{
    const uint32_t tf = frame_tf(f);
    /* Signed diff: a frame captured before the current ready streak began
     * (tf < view_ready_ms) must be dropped, not wrap to a huge value. */
    /* M3-4: during the launch wait-fix step the mission has not started yet,
     * but K frames must still feed the point and edge updates. */
    const bool usable = Cam_Valid(&config.camera) && !config.drill &&
                        state == CAR_RUN && view_ready &&
                        (mission.drive || launch_phase == 2u) &&
                        (int32_t)(tf - view_ready_ms) >= (int32_t)config.view_settle_ms;
    if (!usable) {
        ++fix_dropped;
        return;
    }
    if (loc_mode == 2u) {
        reloc_frame(f, now);
        return;
    }
    LocUpdateResult res;
    const LocUpdateStatus st = Loc_Update(&loc, &config.locu, &config.camera,
                                          &config.camera_arm, &config.drive_view,
                                          f, now, false, &res);
    if (st == LOCU_ACCEPTED_POSE) {
        ++fix_pose;
        loc_mode = 0u;                 /* ACCEPTED_POSE ends RELOC (and is harmless in TRACK/HOLD) */
    } else if (st == LOCU_ACCEPTED_POINT) {
        ++fix_point;
    } else if (st == LOCU_STALE || st == LOCU_NO_HISTORY || st == LOCU_CAMERA) {
        ++fix_dropped;                 /* never really entered the update */
        return;
    } else {
        ++fix_rejected;
    }
    if (st == LOCU_ACCEPTED_POSE || st == LOCU_ACCEPTED_POINT) {
        locu_rejects = 0u;
        locu_drive_mm = 0.0f;
        fix_shift_mm += hypotf(res.dx_mm, res.dy_mm);
    } else if ((st == LOCU_NO_CANDIDATES || st == LOCU_NO_CONSENSUS ||
                st == LOCU_AMBIGUOUS || st == LOCU_GATE) &&
               res.usable_points >= 2u) {
        /* Evidence rejections count toward RELOC, but only frames with at
         * least two usable points: RELOC accepts multi-point solutions
         * only, and a lone point may be a false detection. */
        if (locu_rejects < 255u)
            ++locu_rejects;
    }
    /* Edge observations (contract section 7): after the point update, never
     * during RELOC — loc_mode 2 diverted to reloc_frame above, including the
     * two-frame confirm. Edge results never touch the reject counters. */
    LocEdgeResult eres;
    Loc_UpdateEdges(&loc, &config.locu, &config.camera, &config.camera_arm,
                    &config.drive_view, f, now, false, &eres);
    for (uint8_t i = 0; i < eres.count; ++i)
        if (eres.status[i] == LOCE_ACCEPTED)
            ++fix_edge;
    fix_shift_mm += hypotf(eres.dx_mm, eres.dy_mm);
}

/* RELOC frames solve without committing; a solution is applied only when
 * it agrees with the pending candidate within reloc_confirm_mm/rad/ms
 * (M2-4b). Non-accept results leave the pending solve untouched — empty
 * or rejected frames may intervene; entry/exit and init clear it. */
static void reloc_frame(const VisionFeatures *f, uint32_t now)
{
    const uint32_t tf = frame_tf(f);
    LocUpdateResult res;
    const LocUpdateStatus st = Loc_Solve(&loc, &config.locu, &config.camera,
                                         &config.camera_arm, &config.drive_view,
                                         f, now, true, &res);
    if (st == LOCU_ACCEPTED_POSE) {
        const bool agree = reloc_pending_valid &&
            (uint32_t)(tf - reloc_pending_tf) <= config.reloc_confirm_ms &&
            hypotf(res.measured.x_mm - reloc_pending.x_mm,
                   res.measured.y_mm - reloc_pending.y_mm) <= config.reloc_confirm_mm &&
            fabsf(wrap_ang(res.measured.yaw_rad - reloc_pending.yaw_rad)) <=
                config.reloc_confirm_rad;
        if (agree) {
            /* Deterministic re-solve with commit on the same frame. */
            LocUpdateResult c;
            Loc_Update(&loc, &config.locu, &config.camera, &config.camera_arm,
                       &config.drive_view, f, now, true, &c);
            ++fix_pose;
            loc_mode = 0u;
            reloc_pending_valid = false;
            locu_rejects = 0u;
            locu_drive_mm = 0.0f;
            fix_shift_mm += hypotf(c.dx_mm, c.dy_mm);
            return;
        }
        reloc_pending = res.measured;
        reloc_pending_tf = tf;
        reloc_pending_valid = true;
        ++fix_rejected;
        return;
    }
    if (st == LOCU_STALE || st == LOCU_NO_HISTORY || st == LOCU_CAMERA) {
        ++fix_dropped;                 /* never really entered the update */
        return;
    }
    ++fix_rejected;
}

/* After Loc_State: enter/leave HOLD and RELOC, accumulate driven distance. */
static void loc_mode_step(const LocState loc_state, uint32_t now)
{
    /* M2-4c contract 4.2: HOLD/RELOC transitions drop a pending single-point
     * correction (edge updates never reach this function). */
    if (loc_mode == 0u && mission.drive && loc_state == LOC_LOST &&
        Loc_SensorsFresh(&loc, now)) {
        loc_mode = 1u;
        hold_since_ms = now;
        loc.pt_pending_valid = false;
    } else if (loc_mode == 1u && (loc_state == LOC_OK || loc_state == LOC_DEGRADED)) {
        loc_mode = 0u;
        loc.pt_pending_valid = false;
    }
    if (loc_mode != 2u && mission.drive &&
        locu_rejects >= config.reloc_reject_count &&
        locu_drive_mm >= config.reloc_reject_mm) {
        loc_mode = 2u;
        reloc_since_ms = now;
        reloc_pending_valid = false;
        loc.pt_pending_valid = false;
        Loc_Inflate(&loc, config.locu.reloc_sigma_mm, config.locu.reloc_sigma_rad);
    }
    if (mission.drive)
        locu_drive_mm += hypotf(twist.vx_mm_s, twist.vy_mm_s) * 0.01f;
}

static bool loc_pose_ok(const LocState loc_state, uint32_t now)
{
    if (loc_mode == 1u)
        return Loc_SensorsFresh(&loc, now) &&
               now - hold_since_ms < config.hold_timeout_ms;
    if (loc_mode == 2u)
        return Loc_SensorsFresh(&loc, now) &&
               now - reloc_since_ms < config.reloc_timeout_ms;
    return loc_state == LOC_OK || loc_state == LOC_DEGRADED;
}

static void fill_status(CarStatus *out, uint32_t now)
{
    memset(out, 0, sizeof(*out));
    out->state = state;
    out->stop = stop;
    out->zone = zone;
    out->round_id = round_id;
    const bool counted = state == CAR_RUN || state == CAR_DONE || state == CAR_FAULT;
    out->elapsed_ms = counted ? now - run_start_ms : 0u;
    out->now_ms = now;
    out->idle_ms = idle_ms;
    out->time_up = out->elapsed_ms >= config.time_limit_ms;
    out->loc = Loc_State(&loc, now, cur_lane_normal, cur_lane_clearance);
    out->pose = loc.pose;
    {
        const float p00 = loc.P[0][0], p01 = loc.P[0][1], p11 = loc.P[1][1];
        const float mean = 0.5f * (p00 + p11);
        const float root = sqrtf(0.25f * (p00 - p11) * (p00 - p11) + p01 * p01);
        out->sigma_major_mm = sqrtf(fmaxf(mean + root, 0.0f));
        out->sigma_yaw_rad = sqrtf(fmaxf(loc.P[2][2], 0.0f));
    }
    out->gyro_bias = loc.gyro_bias;
    out->bias_ready = Loc_BiasReady(&loc);
    out->stationary = loc.stationary;
    out->wheels_still = Loc_WheelsStill(&loc);
    out->slip = loc.slip;
    out->motion_allowed = limits.motion_allowed;
    out->motors_enabled = motors_on;
    out->speed_limit_mm_s = limits.speed_limit_mm_s;
    out->twist = twist;
    out->radar = radar.state;
    out->route_ready = route_ready;
    out->failed_stage = route_ready ? route.failed_stage : 0xffu;
    out->turn_fallbacks = route_ready ? route.turn_fallbacks : 0u;
    out->grid_count = radar.grid_count;
    out->vision_alive = vision.diagnostics.peer_alive;
    out->vision_mode_confirmed = vision.diagnostics.mode_confirmed;
    out->scan = vision.scan;
    out->vision_accepted = vision.diagnostics.accepted_frames;
    out->vision_rejected = vision.diagnostics.rejected_frames;
    out->feature_frames = vision.diagnostics.feature_frames;
    out->mission = mission.state;
    out->mission_fault = mission.fault;
    out->stage = mission.stage;
    out->waypoint = mission.waypoint;
    out->operation = mission.operation;
    out->transfer = mission.transfer;
    out->base_target = mission.base_target;
    out->grip_stage = mission.gripper.stage;
    out->grip_fault = mission.gripper.fault;
    out->may_hold = mission.gripper.may_hold;
    out->holding = mission.gripper.holding;
    memcpy(out->cargo, mission.cargo, 3);
    memcpy(out->process, mission.process, 3);
    memcpy(out->buffer, mission.buffer, 3);
    memcpy(out->buffer_layers, mission.buffer_layers, 3);
    memcpy(out->task, task_code, sizeof(out->task));
    out->lane_clearance_mm = cur_lane_clearance;
    out->drill = drill_active ? config.drill : 0u;
    out->follow_state = Follow_State(&follower);
    out->follow_reached = Follow_Reached(&follower);
    out->loc_mode = loc_mode;
    out->fix_pose = fix_pose;
    out->fix_point = fix_point;
    out->fix_rejected = fix_rejected;
    out->fix_dropped = fix_dropped;
    out->fix_edge = fix_edge;
    out->fix_shift_mm = fix_shift_mm;
    out->picks = StatusCounters_Picks();
    out->places = StatusCounters_Places();
    out->selfcheck = selfcheck;
    out->launch = launch_phase;
    out->qr_search = (state == CAR_RUN && mission.state == MISSION_QR) ?
                     qr_report : 0u;
    out->radar_scans = radar.scans;
    out->route_scan = route_scan;
}

const NavigationRoute *Car_Route(void)
{
    return route_ready ? &route : NULL;
}

float Car_SiteRawDockDx(void)
{
    return site.raw_dock_dx_mm;
}

float Car_SetSiteRawDockDx(float dx_mm)
{
    return Site_SetRawDockDx(&site, dx_mm);
}

/* H-frame ports bitmask (contract section 3): bit i is set when CarPorts field
 * i is non-NULL, in declaration order. */
static uint32_t port_mask(void)
{
    uint32_t m = 0;
    if (ports.now_ms) m |= 1u;
    if (ports.wheels_set_rpm) m |= 2u;
    if (ports.wheels_move_rel) m |= 4u;
    if (ports.wheels_read) m |= 8u;
    if (ports.motors_enable) m |= 16u;
    if (ports.arm_command) m |= 32u;
    if (ports.arm_read) m |= 64u;
    if (ports.imu_take) m |= 128u;
    if (ports.vision_read) m |= 256u;
    if (ports.vision_write) m |= 512u;
    if (ports.radar_read) m |= 1024u;
    if (ports.radar_write) m |= 2048u;
    if (ports.start_pressed) m |= 4096u;
    if (ports.estop_active) m |= 8192u;
    if (ports.start_zone) m |= 16384u;
    if (ports.telemetry) m |= 32768u;
    return m;
}

void Car_Init(const CarConfig *cfg, const CarPorts *p)
{
    config = *cfg;
    ports = *p;
    Site_Init(&site, &config.site);
    Loc_Init(&loc, &config.localizer);
    Follow_Init(&follower, &config.follower);
    Odom_Reset(&odom);
    memset(&radar, 0, sizeof(radar));
    radar_started = false;
    VisionLink_Init(&vision, config.config_id);
    memset(&mission, 0, sizeof(mission));
    returning = false;
    return_checked_stage = UINT8_MAX;
    Aligner_Reset(&station_aligner);
    station_still = false;
    target_survey_transfer = 0u;
    target_survey.id = 0u;
    target_survey_rung = 0u;
    target_survey_settled = false;
    ring_votes.transfer_id = 0u;
    ring_votes.frame_id = 0u;
    ring_votes.matches = 0u;
    placement.command_id = 0u;
    StatusCounters_Reset();
    route_ready = loc_route_reset = false;
    route_scan = 0u;
    route_attempt_scan = 0u;
    state = CAR_BOOT;
    stop = STOP_NONE;
    round_id = 0;
    run_start_ms = last_step_ms = idle_ms = 0;
    have_wheel = have_gyro = false;
    zone = 1;
    zone_known = false;
    start_prev = start_consumed = false;
    motors_on = fault_estop = false;
    twist = (BodyTwist){0};
    loc_mode = 0u;
    hold_since_ms = reloc_since_ms = 0u;
    fix_pose = fix_point = fix_rejected = fix_dropped = 0u;
    fix_edge = 0u;
    fix_shift_mm = 0.0f;
    locu_rejects = 0u;
    locu_drive_mm = 0.0f;
    reloc_pending_valid = false;
    view_ready = false;
    view_ready_ms = 0u;
    launch_phase = 0u;
    launch_start_ms = launch_fix_start_ms = launch_fix_mark = 0u;
    launch_fault = 0u;
    launch_scan_wait = false;
    launch_scan_mark = 0u;
    qr_armed = qr_begun = qr_displaced = false;
    qr_ctrl = 0u;
    qr_seq = qr_n = 0u;
    qr_report = 0u;
    task_code[0] = '\0';
    dock_follow_id = 0u;
    mission_before = MISSION_IDLE;
    follow_begun = drill_active = fine_issued = fine_refused_pending = false;
    follow_round = 0u;
    follow_stage = 0u;
    move_id = pending_move_id = 0u;
    limits = (SupervisorLimits){0};
    step_no = 0;
    Telemetry_Init(port_mask());
}

void Car_GetStatus(CarStatus *out)
{
    fill_status(out, ports.now_ms ? ports.now_ms() : last_step_ms);
}

void Car_Step(void)
{
    /* 0. Telemetry step record (M1-7): everything the ports actually return or
     * accept this cycle is captured here and encoded at step end. Recording is
     * passive; it never feeds back into control. */
    ++step_no;
    memset(&tstep, 0, sizeof(tstep));
    tstep.step = step_no;

    /* 1. Read ports, each at most once per cycle (M1-7 replay depends on it).
     * The start zone is adopted only before the round starts. */
    const uint32_t now = ports.now_ms ? ports.now_ms() : last_step_ms;
    last_step_ms = now;
    tstep.now_ms = now;
    const bool estop = ports.estop_active && ports.estop_active();
    const bool pressed = ports.start_pressed && ports.start_pressed();
    tstep.buttons = (pressed ? 1u : 0u) | (estop ? 2u : 0u);
    if ((state == CAR_BOOT || state == CAR_READY) && ports.start_zone) {
        const uint8_t z = ports.start_zone();
        tstep.buttons |= 4u | ((uint32_t)(z & 3u) << 4);
        if (z == 1u || z == 2u) {
            if (zone_known && z != zone) {
                zone = z;
                if (radar_started) radar_begin(now); /* new zone: restart handshake, drop the route */
            } else {
                zone = z;
                zone_known = true;
            }
            if (!radar_started && config.radar.confirmed) radar_begin(now);
        }
    }
    /* IMU first, then wheels: the gyro increment up to a wheel sample's timestamp is
     * integrated before Loc_Predict consumes it as that interval's heading change. */
    for (unsigned i = 0; i < 8u; ++i) {
        PoseImuSample sample;
        if (!ports.imu_take || !ports.imu_take(&sample)) break;
        if (tstep.gyro_count < 8u) tstep.gyro[tstep.gyro_count++] = sample;
        Loc_Gyro(&loc, sample.ms, sample.yaw_rate_rad_s);
        last_gyro_ms = sample.ms;
        have_gyro = true;
    }
    WheelSample wheel = {0};
    const bool wheel_ok = ports.wheels_read && ports.wheels_read(&wheel);
    tstep.wheel_ok = wheel_ok;
    if (wheel_ok) tstep.wheel = wheel;   /* a failed read records all zeros */
    if (wheel_ok && (!have_wheel || wheel.ms != last_wheel_ms)) {
        BodyDelta delta;
        if (Odom_Delta(&odom, &config.wheels, wheel.pulses,
                       config.wheel_jump_pulses, &delta)) {
            Loc_Predict(&loc, wheel.ms, &delta);
        }
        last_wheel_ms = wheel.ms;
        have_wheel = true;
    }
    ArmFeedback arm;
    memset(&arm, 0, sizeof(arm));
    const bool arm_ok = ports.arm_read && ports.arm_read(&arm);
    if (!arm_ok) memset(&arm, 0, sizeof(arm));  /* a failed read uses zeros */
    tstep.arm_ok = arm_ok;
    tstep.arm = arm;
    /* Drive-view readiness (M2-3): latched time is when the pose was first seen. */
    if (view_pose_ok(&arm)) {
        if (!view_ready) {
            view_ready = true;
            view_ready_ms = now;
        }
    } else {
        view_ready = false;
    }
    uint8_t buffer[128];
    if (ports.vision_read) {
        for (unsigned i = 0; i < 4u; ++i) {
            const size_t n = ports.vision_read(buffer, sizeof(buffer));
            if (!n) break;
            if (tstep.vision_len + n <= sizeof(tstep.vision)) {
                memcpy(tstep.vision + tstep.vision_len, buffer, n);
                tstep.vision_len = (uint16_t)(tstep.vision_len + n);
            }
            VisionLink_Feed(&vision, buffer, n, now);
        }
    }
    if (ports.radar_read) {
        for (unsigned i = 0; i < 4u; ++i) {
            const size_t n = ports.radar_read(buffer, sizeof(buffer));
            if (!n) break;
            if (tstep.radar_len + n <= sizeof(tstep.radar)) {
                memcpy(tstep.radar + tstep.radar_len, buffer, n);
                tstep.radar_len = (uint16_t)(tstep.radar_len + n);
            }
            for (size_t j = 0; j < n; ++j) Radar_Feed(&radar, buffer[j], now);
        }
    }

    /* 2. Links: radar startup, route rebuild per accepted scan, feature frames
     * dropped. Drill mode never builds a route: its local frame origin must not
     * be reset. A failed build keeps retrying with a fresh scan every 3 s
     * (counted from when the last scan was accepted locally) until one is
     * routable. */
    if (!config.drill && radar_started &&
        (state == CAR_BOOT || state == CAR_READY) && radar.state == RADAR_READY) {
        if (radar.scans != route_attempt_scan && !commit_route(radar.scans))
            route_ready = false;
        if (!route_ready && now - radar.scan_ms >= 3000u) {
            (void)Radar_Rescan(&radar, now);
        }
    }
    if (route_ready && !loc_route_reset) reset_for_route(now);
    if (config.drill && !loc_route_reset) {
        /* A drill has no route, but READY still requires bias learning: give the
         * localizer its drill origin up front so stationary bias can accumulate. */
        Loc_Reset(&loc, (Pose2){0.0f, 0.0f, 0.0f}, 1.0f, rad(0.5f), now);
        loc_route_reset = true;
    }
    {
        VisionFeatures features;
        while (VisionLink_TakeFeatures(&vision, &features)) vision_frame(&features, now);
    }

    /* 3. Estimate and lane gate. */
    update_lane();
    const LocState loc_state = Loc_State(&loc, now, cur_lane_normal, cur_lane_clearance);
    loc_mode_step(loc_state, now);

    /* 4. Supervisor. HOLD/RELOC suppress motion as LOST until their timeouts. */
    SupervisorInputs in;
    memset(&in, 0, sizeof(in));
    in.config_valid = config_ok();
    in.started = round_id != 0u;
    in.estop = estop;
    /* M3-1: after departure the radar is parked and stops being a condition. */
    in.radar_ready = config.drill || round_id != 0u || radar.state == RADAR_READY;
    in.route_ready = config.drill || route_ready;
    in.loc = (loc_mode != 0u && Loc_SensorsFresh(&loc, now)) ? LOC_LOST : loc_state;
    /* A chassis drill may run without the arm fitted: its feedback is not required. */
    in.arm_valid = config.drill || (arm.valid && !arm.limit_fault);
    in.mission_fault = mission.state == MISSION_FAULT;
    in.cruise_mm_s = config.cruise_mm_s;
    in.degraded_mm_s = config.degraded_mm_s;
    Supervisor_Step(&in, &limits);
    stop = (StopReason)limits.reason;
    if (limits.motors_off && ports.motors_enable) {
        tstep.calls = (tstep.calls | 1024u) & ~2048u;   /* called, last arg false */
        ports.motors_enable(false);
        motors_on = false;
    }

    /* 5. Mission state machine. selfcheck is refreshed every step so the M
     * frame and telemetry can report the first failed READY check (M3-3). */
    selfcheck = self_check(&arm, now, estop);
    if (state == CAR_BOOT) {
        if (selfcheck == SELF_OK) state = CAR_READY;
    } else if (state == CAR_READY) {
        if (selfcheck != SELF_OK) state = CAR_BOOT;
        else if (pressed && !start_prev && !start_consumed) {
            start_consumed = true;
            ++round_id;
            StatusCounters_Reset();
            run_start_ms = now;
            idle_ms = 0;
            loc_mode = 0u;
            locu_rejects = 0u;
            locu_drive_mm = 0.0f;
            reloc_pending_valid = false;
            hold_since_ms = reloc_since_ms = 0u;
            if (ports.motors_enable) {
                tstep.calls |= 1024u | 2048u;            /* called, last arg true */
                ports.motors_enable(true);
            }
            motors_on = true;
            if (config.drill) {
                /* Chassis drill: local frame origin, no mission, no radar/route/vision. */
                drill_active = config.drill;
                Loc_Reset(&loc, (Pose2){0.0f, 0.0f, 0.0f}, 1.0f, rad(0.5f), now);
                Follow_Begin(&follower, drill_paths[config.drill - 1u],
                             drill_counts[config.drill - 1u], (Pose2){0.0f, 0.0f, 0.0f});
                follow_begun = true;
                state = CAR_RUN;
            } else {
                drill_active = false;
                reset_for_route(now);
                /* M3-4: RUN state and the 180 s clock start at the button;
                 * expand then wait-fix run before Mission_Start. */
                launch_phase = 1u;
                launch_start_ms = now;
                launch_fix_start_ms = launch_fix_mark = 0u;
                launch_fault = 0u;
                /* M3-1: a fresh grid scan runs concurrently with the launch;
                 * the wait is armed only while a rescan is actually pending. */
                launch_scan_wait = false;
                if (config.launch.radar_rescan && Radar_Rescan(&radar, now)) {
                    launch_scan_wait = true;
                    launch_scan_mark = radar.scans;
                }
                state = CAR_RUN;
            }
        }
    }
    start_prev = pressed;

    if (state == CAR_RUN) {
        /* base_stopped is the chassis-at-rest proof for the mission, gripper feedback,
         * session gating and stall timing; arm vibration must not clear it. */
        const bool base_stopped = Loc_WheelsStill(&loc);
        const bool tool_clear = arm.valid && !arm.moving &&
                                fabsf(arm.actual.lift_mm - config.tool.travel_mm) <= 2.0f &&
                                fabsf(arm.actual.slide_mm - config.tool.stow_slide_mm) <= 2.0f &&
                                fabsf(arm.actual.yaw_deg - config.tool.drive_yaw_deg) <=
                                    config.view_yaw_tol_deg;
        MissionFeedback fb;
        memset(&fb, 0, sizeof(fb));
        fb.enabled = !estop && route_ready;
        fb.base = (NavigationPose){loc.pose.x_mm, loc.pose.y_mm, deg(loc.pose.yaw_rad)};
        fb.base_valid = loc_pose_ok(loc_state, now);
        fb.base_sample_ms = have_wheel ? last_wheel_ms : 0u;
        fb.base_stopped = base_stopped;
        fb.tool_clear_for_drive = tool_clear;
        if (mission.state == MISSION_TARGET || mission.state == MISSION_GRIP) {
            ManipEvidence evidence;
            memset(&evidence, 0, sizeof(evidence));
            const bool buffer = mission.transfer.station == VISION_BUFFER;
            const VisualPlacementConfig *place = buffer ? &config.buffer_place : &config.process_place;
            const bool lower_layer = mission.transfer.layer == 1u;
            const bool upper_layer = buffer && mission.transfer.layer == 2u;
            const float layer_offset = upper_layer ? place->top_z_mm - place->ring_z_mm : 0.0f;
            fb.gripper.visual_placement = place->enabled && !mission.transfer.pick &&
                (buffer || mission.transfer.station == VISION_PROCESS) && !mission.transfer.carrier &&
                (lower_layer || upper_layer) && mission.transfer.slot >= 1u && mission.transfer.slot <= 3u;
            fb.gripper.inspection_lift_mm = place->inspect_lift_mm + layer_offset;
            fb.gripper.inspection_alt_mm = place->inspect_alt_mm > 0.0f ? place->inspect_alt_mm + layer_offset : 0.0f;
            fb.gripper.inspection_wait_ms = place->view_retry_ms;
            const bool process_pick = config.process_place.pick_lift_mm > 0.0f &&
                mission.transfer.station == VISION_PROCESS && mission.transfer.slot >= 1u &&
                mission.transfer.slot <= 3u;
            if (mission.transfer.pick && !mission.transfer.carrier &&
                (process_pick || (config.raw_pickup.enabled && mission.transfer.station == VISION_RAW))) {
                if (process_pick) {
                    const unsigned idx = mission.transfer.slot - 1u;
                    const bool surveyed = target_survey_transfer == mission.transfer.id && target_survey.id;
                    fb.gripper.pick_aim_view_mm = config.process_place.pick_aim_view_mm[idx];
                    if (!surveyed && (config.process_place.pick_aim_prefer_travel & (1u << idx)))
                        fb.gripper.pick_aim_wait_ms = config.process_place.view_retry_ms;
                } else {
                    fb.gripper.pick_aim_view_mm = config.raw_pickup.aim_view_mm;
                }
                tstep.sense_called = true;
                tstep.sense_ok = sense_pickup(&arm, now, &fb, &evidence, process_pick);
                if (process_pick && mission.state == MISSION_TARGET)
                    tstep.sense_ok = target_survey_tick(place, &arm, &fb, now,
                        place->pick_survey_mm[mission.transfer.slot - 1u], false,
                        tstep.sense_ok && evidence.target_id);
            } else if (fb.gripper.visual_placement && mission.gripper.stage == GRIP_VERIFY &&
                       mission.state == MISSION_GRIP) {
                tstep.sense_called = true;
                tstep.sense_ok = sense_placement(place, layer_offset, &arm, now, &fb, &evidence);
            } else if (fb.gripper.visual_placement && place->ring_aim) {
                fb.gripper.visual_ring = true;
                fb.gripper.vision_alive = vision.diagnostics.peer_alive && vision.diagnostics.mode_confirmed;
                if (mission.state == MISSION_TARGET) {
                    tstep.sense_called = true;
                    tstep.sense_ok = sense_placement_target(place, layer_offset, &arm, now, &fb, &evidence);
                    if (upper_layer)
                        tstep.sense_ok = target_survey_tick(place, &arm, &fb, now, place->support_survey_mm, true,
                                                           tstep.sense_ok && evidence.target_id);
                }
            } else if (config.manip && config.manip->sense) {
                tstep.sense_called = true;
                tstep.sense_ok = config.manip->sense(config.manip->context, &mission.transfer,
                                                     &vision.diagnostics.observation, &arm, now, &evidence);
                if (tstep.sense_ok && mission.transfer.carrier && config.carrier.enabled &&
                    mission.state == MISSION_TARGET) tstep.sense_ok = carrier_target(&evidence);
                if (fb.gripper.visual_placement) evidence.placement_confirmed = false;
            }
            if (tstep.sense_ok) {
                tstep.sense = evidence;
                fb.target_id = evidence.target_id;
                fb.target_frame_id = evidence.target_frame_id;
                fb.alignment_frame_id = evidence.alignment_frame_id;
                fb.target_camera_id = evidence.target_camera_id;
                fb.alignment_camera_id = evidence.alignment_camera_id;
                fb.target = evidence.target;
                fb.gripper.checked_transfer = evidence.checked_transfer;
                fb.gripper.aligned = evidence.aligned;
                fb.gripper.placement_confirmed = evidence.placement_confirmed;
            }
        }
        fb.gripper.sample_ms = arm.ms;
        fb.gripper.applied_command = arm.applied_id;
        fb.gripper.actual = arm.actual;
        fb.gripper.valid = arm.valid;
        fb.gripper.stopped = !arm.moving;
        fb.gripper.limit_fault = arm.limit_fault;
        fb.gripper.contact = arm.contact;
        fb.gripper.holding = arm.holding;
        fb.gripper.base_stopped = base_stopped;
        fb.path_reached = mission.drive ? Follow_Reached(&follower) : 0u;
        fb.path_done = mission.drive && Follow_State(&follower) == FOLLOW_DONE &&
                       (mission.state != MISSION_DOCK || dock_follow_id == mission.dock_move_id);
        /* M3-4 launch: expand to the drive view, then wait for one accepted
         * visual update (camera valid only) before Mission_Start. The car is
         * stationary and the M frame already reports RUN. */
        if (launch_phase != 0u) {
            launch_scan_step(now);
            if (estop) {
                launch_phase = 0u;
                launch_scan_wait = false;
                state = CAR_FAULT;
                fault_estop = true;
            } else if (launch_phase == 1u) {
                if (ports.arm_command) {
                    ArmCommand command;
                    command.id = LAUNCH_CMD_ID;
                    command.axes = (uint8_t)(GRIP_YAW | GRIP_LIFT | GRIP_SLIDE);
                    command.target.yaw_deg = config.tool.drive_yaw_deg;
                    command.target.lift_mm = config.tool.travel_mm;
                    command.target.slide_mm = config.tool.stow_slide_mm;
                    command.target.gap_mm = config.tool.open_mm;
                    command.close_until_contact = false;
                    tstep.calls |= 16u;
                    tstep.arm_cmd_called = true;
                    tstep.arm_cmd = command;
                    if (ports.arm_command(&command)) tstep.calls |= 32u;
                }
                if (tool_clear && view_ready) {
                    launch_fix_mark = fix_pose + fix_point + fix_edge;
                    if (Cam_Valid(&config.camera)) {
                        launch_phase = 2u;
                        launch_fix_start_ms = now;
                    } else if (launch_scan_wait) {
                        launch_phase = 3u;
                    } else {
                        launch_phase = 0u;
                        if (!launch_finish(now)) {
                            state = CAR_FAULT;
                            fault_estop = false;
                        }
                    }
                } else if ((uint32_t)(now - launch_start_ms) >=
                           config.launch.expand_timeout_ms) {
                    launch_phase = 0u;
                    launch_scan_wait = false;
                    launch_fault = 1u;
                    state = CAR_FAULT;
                    fault_estop = false;
                }
            } else if (launch_phase == 2u) {
                if (fix_pose + fix_point + fix_edge != launch_fix_mark) {
                    if (launch_scan_wait) {
                        launch_phase = 3u;
                    } else {
                        launch_phase = 0u;
                        if (!launch_finish(now)) {
                            state = CAR_FAULT;
                            fault_estop = false;
                        }
                    }
                } else if ((uint32_t)(now - launch_fix_start_ms) >=
                           config.launch.start_fix_timeout_ms) {
                    if (config.launch.start_fix_required != 0u) {
                        launch_phase = 0u;
                        launch_scan_wait = false;
                        launch_fault = 2u;
                        state = CAR_FAULT;
                        fault_estop = false;
                    } else if (launch_scan_wait) {
                        launch_phase = 3u;
                    } else {
                        launch_phase = 0u;
                        if (!launch_finish(now)) {
                            state = CAR_FAULT;
                            fault_estop = false;
                        }
                    }
                }
            } else {
                /* Phase 3: expand and wait-fix done, still waiting on the scan. */
                if (!launch_scan_wait) {
                    launch_phase = 0u;
                    if (!launch_finish(now)) {
                        state = CAR_FAULT;
                        fault_estop = false;
                    }
                }
            }
        }
        /* M3-2 QR search controller: runs before Mission_Tick so this tick's
         * fb.qr_search reflects the search/return state. */
        qr_tick(now);
        fb.qr_search = qr_report != 0u;
        mission_before = mission.state;
        if (!time_budget_step(&fb, now))
            Mission_Tick(&mission, &fb, &vision.diagnostics, now);
        check_next_leg(&fb, now);
        /* Latch the task code on leaving MISSION_QR, before SelectScan drops the observation. */
        if (mission_before == MISSION_QR && mission.state != MISSION_QR) {
            snprintf(task_code, sizeof(task_code), "%.15s",
                     vision.diagnostics.observation.task_code);
        }
        /* A drill has no mission, so mission.scan stays zero (= VISION_QR); request IDLE. */
        VisionScan wanted = drill_active ? (VisionScan){VISION_IDLE, VISION_ANY_STATION, 0u}
                        : (mission.drive || launch_phase == 2u)
                            ? (VisionScan){VISION_DRIVE, VISION_ANY_STATION, 0u}
                        : mission.scan;
        VisionLink_SelectScan(&vision, wanted);
        VisionLink_AllowSession(&vision, base_stopped && !arm.moving);
        if (!base_stopped || arm.moving) idle_ms = 0u;
        else idle_ms += 10u;
        if (mission.state == MISSION_DONE) state = CAR_DONE;
        else if (mission.state == MISSION_FAULT) {
            state = CAR_FAULT;
            fault_estop = estop;
        }
        if (drill_active) {
            if (estop) {
                state = CAR_FAULT;
                fault_estop = true;
            } else if (loc_state == LOC_LOST) {
                state = CAR_FAULT;
                fault_estop = false;
            } else if (Follow_State(&follower) == FOLLOW_DONE && base_stopped) {
                state = CAR_DONE;
            }
        }
        /* Follower lifecycle: begin when a stage's drive starts, abort otherwise.
         * M3-2: the QR search moves the car on a one-node synthesized path. */
        const bool qr_move = qr_ctrl == 2u || qr_ctrl == 3u;
        const bool driving = drill_active || mission.drive || qr_move;
        if (state == CAR_RUN && driving && !drill_active && qr_move) {
            if (!qr_begun) {
                Follow_Begin(&follower, qr_path, 1u, qr_start);
                qr_begun = true;
            }
        } else if (state == CAR_RUN && mission.state == MISSION_DOCK) {
            /* A newly selected dock gets its pose, tool and budget checks on
             * the next cycle before it can replace the current path. */
            if (mission_before == MISSION_DOCK && dock_follow_id != mission.dock_move_id &&
                !fb.path_done) {
                const NavigationPose *p = &mission.dock_start;
                if (!base_stopped || !Navigation_At(&fb.base, p)) {
                    Mission_Stop(&mission, MISSION_POSE);
                    state = CAR_FAULT;
                } else {
                    Follow_Begin(&follower, mission.dock_path, 2u,
                                 (Pose2){p->x_mm, p->y_mm, rad(p->yaw_deg)});
                    fine_issued = fine_refused_pending = false;
                    dock_follow_id = mission.dock_move_id;
                    follow_begun = true;
                }
            }
        } else if (state == CAR_RUN && driving && !drill_active && !returning &&
            (!follow_begun || follow_round != round_id || follow_stage != mission.stage)) {
            Pose2 start;
            if (mission.stage == 0u) {
                start = (Pose2){route.initial.x_mm, route.initial.y_mm,
                                rad(route.initial.yaw_deg)};
            } else {
                const NavigationPose *prev = &route.points[mission.stage - 1u]
                    [route.count[mission.stage - 1u] - 1u];
                start = (Pose2){prev->x_mm, prev->y_mm, rad(prev->yaw_deg)};
            }
            Follow_Begin(&follower, route.points[mission.stage],
                         route.count[mission.stage], start);
            follow_begun = true;
            follow_round = round_id;
            follow_stage = mission.stage;
        } else if (!(state == CAR_RUN && driving) && follow_begun) {
            Follow_Abort(&follower);
            follow_begun = false;
        } else if (!(state == CAR_RUN && driving) && qr_begun) {
            Follow_Abort(&follower);
            qr_begun = false;
        }
    } else {
        VisionLink_SelectScan(&vision, (VisionScan){VISION_IDLE, VISION_ANY_STATION, 0u});
        VisionLink_AllowSession(&vision, true);
    }

    /* M frame every cycle. */
    {
        const bool counted = state == CAR_RUN || state == CAR_DONE || state == CAR_FAULT;
        VisionStatus status;
        memset(&status, 0, sizeof(status));
        status.round_id = round_id;
        status.elapsed_ds = (uint16_t)(counted ? (now - run_start_ms) / 100u : 0u);
        status.zone = zone;
        status.picks = StatusCounters_Picks();
        status.places = StatusCounters_Places();
        memcpy(status.task, task_code, sizeof(status.task) - 1u);
        switch (state) {
        case CAR_BOOT: status.state = STATUS_BOOT; break;
        case CAR_READY: status.state = STATUS_READY; break;
        case CAR_RUN: status.state = mission.stage == 7u ? STATUS_RETURN : STATUS_RUN; break;
        case CAR_DONE: status.state = STATUS_DONE; break;
        default: status.state = STATUS_FAULT; break;
        }
        if (state == CAR_BOOT) {
            /* BOOT reports the first failed self-check so the display can show
             * which item is not ready; READY and later keep fault empty. */
            const char *reason = SelfCheck_Name(selfcheck);
            if (reason[0]) snprintf(status.fault, sizeof(status.fault), "%s", reason);
        } else if (state == CAR_FAULT) {
            if (fault_estop) snprintf(status.fault, sizeof(status.fault), "ESTOP");
            else if (launch_fault == 1u) snprintf(status.fault, sizeof(status.fault), "EXPAND");
            else if (launch_fault == 2u) snprintf(status.fault, sizeof(status.fault), "NO_FIX");
            else if (mission.state == MISSION_FAULT) {
                switch (mission.fault) {
                case MISSION_LINK: snprintf(status.fault, sizeof(status.fault), "LINK"); break;
                case MISSION_POSE: snprintf(status.fault, sizeof(status.fault), "POSE"); break;
                case MISSION_TIMEOUT: snprintf(status.fault, sizeof(status.fault), "TIMEOUT"); break;
                case MISSION_TOOL: snprintf(status.fault, sizeof(status.fault), "TOOL"); break;
                case MISSION_INVENTORY: snprintf(status.fault, sizeof(status.fault), "INVENTORY"); break;
                default: break;
                }
            }
        }
        VisionLink_SetStatus(&vision, &status);
    }

    /* 6. Motion and arm: the follower owns the wheels while a path is driven. */
    {
        const bool qr_move = qr_ctrl == 2u || qr_ctrl == 3u;
        const bool dock_move = mission.state == MISSION_DOCK;
        const bool driving = state == CAR_RUN && (drill_active || mission.drive || qr_move) &&
                             (!dock_move || dock_follow_id == mission.dock_move_id);
        FollowOutput fout;
        bool fine_done = false, fine_refused = false;
        if (driving) {
            if (fine_issued || fine_refused_pending) {
                fine_done = fine_issued && wheel_ok &&
                            wheel.move_id == pending_move_id && wheel.move_done;
                fine_refused = fine_refused_pending;
                fine_refused_pending = false;
            }
            float cap = limits.motion_allowed ? limits.speed_limit_mm_s : 0.0f;
            if (dock_move) cap = fminf(cap, mission.dock_speed_mm_s);
            if (returning) cap = fminf(cap, config.time_budget.speed_mm_s);
            if (qr_move && cap > config.site.qr_search_speed_mm_s)
                cap = config.site.qr_search_speed_mm_s;
            Follow_Step(&follower, now, 0.01f, loc.pose, cap, Loc_WheelsStill(&loc),
                        fine_done, fine_refused, &fout);
            twist = fout.twist;
            if (fout.fine_request) {
                int32_t pulses[4];
                Mecanum_DeltaToPulses(&config.wheels, &fout.fine_delta, pulses);
                ++move_id;
                pending_move_id = move_id;
                fine_issued = false;
                tstep.wheel_kind = 2u;   /* a relative move wins over rpm in the O frame */
                memcpy(tstep.rel_pulses, pulses, sizeof(tstep.rel_pulses));
                tstep.rel_move_id = move_id;
                if (ports.wheels_move_rel) {
                    tstep.calls |= 4u;
                    fine_issued = ports.wheels_move_rel(pulses, move_id);
                    if (fine_issued) tstep.calls |= 8u;
                }
                if (!fine_issued) fine_refused_pending = true;
                /* No rpm write on this step: the relative move owns the wheels. */
            } else if (Follow_State(&follower) == FOLLOW_FINE) {
                if (!limits.motion_allowed) write_zero_rpm();
            } else if (limits.motion_allowed) {
                float out[4];
                Mecanum_Inverse(&config.wheels, &twist, out);
                if (ports.wheels_set_rpm) {
                    tstep.calls |= 1u;
                    if (ports.wheels_set_rpm(out)) tstep.calls |= 2u;
                    if (tstep.wheel_kind != 2u) {
                        tstep.wheel_kind = 1u;
                        memcpy(tstep.rpm, out, sizeof(tstep.rpm));
                    }
                }
            } else {
                write_zero_rpm();
            }
            if (Follow_State(&follower) != FOLLOW_FINE) fine_issued = false;
        } else {
            write_zero_rpm();
        }
    }
    if (mission.gripper.command.command_id != 0u && ports.arm_command) {
        ArmCommand command;
        command.id = mission.gripper.command.command_id;
        command.axes = mission.gripper.command.axes;
        command.target = mission.gripper.command.target;
        command.close_until_contact = mission.gripper.command.close_until_contact;
        tstep.calls |= 16u;
        tstep.arm_cmd_called = true;
        tstep.arm_cmd = command;
        if (ports.arm_command(&command)) tstep.calls |= 32u;
    } else if (state == CAR_RUN && mission.state == MISSION_TARGET &&
               mission.transfer.id == target_survey_transfer && target_survey.id &&
               arm.applied_id != target_survey.id && ports.arm_command) {
        tstep.calls |= 16u;
        tstep.arm_cmd_called = true;
        tstep.arm_cmd = target_survey;
        if (ports.arm_command(&target_survey)) tstep.calls |= 32u;
    }

    /* 7. Write ports, at most one frame each per cycle. */
    VisionControl control;
    if (ports.vision_write && VisionLink_PrepareControl(&vision, now, &control)) {
        tstep.calls |= 64u;
        tstep.vision_out_len = (uint16_t)control.size;
        tstep.vision_out_crc = Telemetry_Crc16(control.data, control.size);
        if (ports.vision_write(control.data, control.size)) {
            tstep.calls |= 128u;
            VisionLink_ControlStarted(&vision, &control, now);
        }
    }
    uint8_t wire[280];
    const size_t radar_n = Radar_Prepare(&radar, now, wire, sizeof(wire));
    if (radar_n && ports.radar_write) {
        tstep.calls |= 256u;
        tstep.radar_out_len = (uint16_t)radar_n;
        tstep.radar_out_crc = Telemetry_Crc16(wire, radar_n);
        if (ports.radar_write(wire, radar_n)) {
            tstep.calls |= 512u;
            Radar_Sent(&radar, now);
        }
    }

    /* 8. Telemetry: encode this step and hand the whole block to the port once.
     * Passive — the port's answer only feeds the X-frame accounting. A NULL
     * telemetry port means no encoding work and no drop accounting at all. */
    if (config.telemetry_level && ports.telemetry) {
        uint16_t tframes = 0;
        uint32_t tdf = 0, tdb = 0;
        CarStatus tstatus;
        fill_status(&tstatus, now);
        const size_t tn = Telemetry_Encode(&tstep, &tstatus, &config, tl_buf,
                                           sizeof(tl_buf), &tframes, &tdf, &tdb);
        if (tn == (size_t)-1) {
            Telemetry_PortResult(false, tdf, tdb);
        } else if (tn) {
            const bool taken = ports.telemetry && ports.telemetry(tl_buf, tn);
            Telemetry_PortResult(taken, tframes, (uint32_t)tn);
        }
    }
}
