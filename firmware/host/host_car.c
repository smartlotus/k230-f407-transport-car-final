#include "host_car.h"
#include "app/car.h"
#include "car_config.h"
#include "drivers/zdt_bus.h"
#include "host_workcell.h"
#include "status.h"
#include "zdt_sim.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* In-memory CarPorts. One car per process; Host_Reset restores the defaults. */

/* Radar protocol v6 peer: the real constants live in Radar.c; the host only
 * chooses node and zone. */
static const RadarProfile host_radar_peer = {
    .confirmed = true, .node = 1, .zone = 1
};

typedef struct {
    uint8_t data[16384];
    size_t head, len;
} Fifo;

static CarConfig config;
static CarPorts ports;
static uint32_t now_ms;
static WheelSample wheel;
static bool wheel_valid;
static PoseImuSample imu_queue[32];
static unsigned imu_head, imu_count;
static int button_start, button_estop, button_zone;
static Fifo vision_rx, vision_tx, radar_rx, radar_tx;
static float wheel_rpm[4];
static bool wheel_rpm_fresh, motors_enabled;
static int32_t pending_pulses[4];
static uint32_t pending_move_id;
static bool move_pending;
static int position_mode = 1;
static bool arm_absent;

/* Optional driver-in-the-loop wheel bus ("wheel_bus" configure key): the wheel
 * ports go through the real ZdtBus driver talking to the ZdtSim motor model on
 * a byte-timed wire instead of the in-memory WheelSample. Default off. */
static bool wheel_bus;
static ZdtBus zdt;
static ZdtSim zdt_motors;
static uint32_t bus_ms;                 /* bus wall clock, == now_ms while stepping */
static uint8_t zdt_ack, zdt_accel, zdt_sync = 1, zdt_silent;
static uint16_t zdt_period_ms = 10;
static Fifo wire_tx;                  /* length-prefixed driver->model frames */

/* M1-7b: port-set mask applied at Host_Init (H-frame "ports" on replay), the
 * board-profile reset, and a test knob that makes read ports write garbage
 * and then return false. */
static uint32_t ports_mask = 0xFFFFu;
static bool dirty_reads;

/* M1-7 telemetry capture and replay injection. */
static Fifo tlm_tx;
static uint32_t host_step_no, refuse_until;   /* Host_TelemetryRefuse counts steps */
static bool replay_mode;
static unsigned replay_write_calls;           /* O-frame calls field for this step */
static bool replay_arm_ok;
static ArmFeedback replay_arm;

static void fifo_reset(Fifo *f);
static bool fifo_push(Fifo *f, const uint8_t *data, size_t size);
static size_t fifo_take(Fifo *f, uint8_t *out, size_t capacity);

static uint32_t port_now_ms(void) { return now_ms; }

static bool port_wheels_set_rpm(const float rpm[4])
{
    memcpy(wheel_rpm, rpm, sizeof(wheel_rpm));
    wheel_rpm_fresh = true;
    if (replay_mode) return (replay_write_calls & 2u) != 0;
    if (wheel_bus) ZdtBus_SetRpm(&zdt, rpm);
    return true;
}

static bool port_wheels_move_rel(const int32_t pulses[4], uint32_t move_id)
{
    if (replay_mode) {
        if (!(replay_write_calls & 8u)) return false;
    } else if (wheel_bus) {
        const bool ok = ZdtBus_MoveRel(&zdt, pulses, move_id);
        if (ok) {   /* kept observable for Host_WheelMove */
            memcpy(pending_pulses, pulses, sizeof(pending_pulses));
            pending_move_id = move_id;
            move_pending = true;
        }
        return ok;
    } else if (!position_mode) {
        return false;
    }
    memcpy(pending_pulses, pulses, sizeof(pending_pulses));
    pending_move_id = move_id;
    move_pending = true;
    return true;
}

static bool port_wheels_read(WheelSample *out)
{
    if (dirty_reads) {
        memset(out, 0xA5, sizeof(*out));   /* test: dirty write, then false */
        return false;
    }
    if (wheel_bus) return ZdtBus_Read(&zdt, out);
    if (!wheel_valid) return false;
    *out = wheel;
    return true;
}

static void port_motors_enable(bool on)
{
    motors_enabled = on;
    if (wheel_bus) ZdtBus_Enable(&zdt, on);
}

static bool port_imu_take(PoseImuSample *out)
{
    if (!imu_count) return false;
    *out = imu_queue[imu_head];
    imu_head = (imu_head + 1u) % 32u;
    --imu_count;
    return true;
}

static bool port_vision_write(const uint8_t *data, size_t size)
{
    if (replay_mode) return (replay_write_calls & 128u) != 0;
    return fifo_push(&vision_tx, data, size);
}

static bool port_radar_write(const uint8_t *data, size_t size)
{
    if (replay_mode) return (replay_write_calls & 512u) != 0;
    return fifo_push(&radar_tx, data, size);
}

static bool port_telemetry(const uint8_t *data, size_t size)
{
    if (host_step_no <= refuse_until) return false;
    return fifo_push(&tlm_tx, data, size);
}

static bool port_start_pressed(void) { return button_start != 0; }
static bool port_estop_active(void) { return button_estop != 0; }
static uint8_t port_start_zone(void) { return button_zone ? (uint8_t)button_zone : 1u; }

/* arm.absent models a chassis drill on a car without the arm fitted. In replay
 * mode the recorded I/A frames supply ok and the feedback instead. */
static bool port_arm_command(const ArmCommand *command)
{
    if (replay_mode) return (replay_write_calls & 32u) != 0;
    return !arm_absent && HostWorkcell_ArmCommand(command);
}

static bool port_arm_read(ArmFeedback *out)
{
    if (dirty_reads) {
        memset(out, 0xA5, sizeof(*out));
        out->valid = true;               /* test: dirty write incl. valid, then false */
        return false;
    }
    if (replay_mode) {
        /* A failed read must leave *out untouched so the core keeps its zeros. */
        if (!replay_arm_ok) return false;
        *out = replay_arm;
        return true;
    }
    return !arm_absent && HostWorkcell_ArmRead(out);
}

static void fifo_reset(Fifo *f) { f->head = f->len = 0; }

static bool fifo_push(Fifo *f, const uint8_t *data, size_t size)
{
    if (size > sizeof(f->data)) return false;
    while (f->len + size > sizeof(f->data)) { /* drop oldest */
        f->head = (f->head + 1u) % sizeof(f->data);
        --f->len;
    }
    const size_t tail = (f->head + f->len) % sizeof(f->data);
    const size_t first = size < sizeof(f->data) - tail ? size : sizeof(f->data) - tail;
    memcpy(f->data + tail, data, first);
    if (size > first) memcpy(f->data, data + first, size - first);
    f->len += size;
    return true;
}

static size_t fifo_take(Fifo *f, uint8_t *out, size_t capacity)
{
    const size_t n = f->len < capacity ? f->len : capacity;
    const size_t first = n < sizeof(f->data) - f->head ? n : sizeof(f->data) - f->head;
    memcpy(out, f->data + f->head, first);
    if (n > first) memcpy(out + first, f->data, n - first);
    f->head = (f->head + n) % sizeof(f->data);
    f->len -= n;
    return n;
}

static size_t port_vision_read(uint8_t *buffer, size_t capacity)
{
    return fifo_take(&vision_rx, buffer, capacity);
}

static size_t port_radar_read(uint8_t *buffer, size_t capacity)
{
    return fifo_take(&radar_rx, buffer, capacity);
}

void Host_Reset(void)
{
    CarConfig_Default(&config);
    /* Host defaults: the fixture values the old mission_host used. The board
     * default telemetry level is 2 (config/mission.json); the host stays at 0
     * unless Host_Configure("telemetry_level") raises it before Host_Init. */
    config.telemetry_level = 0;
    config.wheels.pulses_per_rev = 3200.0f;
    config.ignore_lane_clearance = true;
    config.radar = host_radar_peer;
    config.manip = &host_workcell_provider;
    memset(&ports, 0, sizeof(ports));
    ports.now_ms = port_now_ms;
    ports.wheels_set_rpm = port_wheels_set_rpm;
    ports.wheels_move_rel = port_wheels_move_rel;
    ports.wheels_read = port_wheels_read;
    ports.motors_enable = port_motors_enable;
    ports.arm_command = port_arm_command;
    ports.arm_read = port_arm_read;
    ports.imu_take = port_imu_take;
    ports.vision_read = port_vision_read;
    ports.vision_write = port_vision_write;
    ports.radar_read = port_radar_read;
    ports.radar_write = port_radar_write;
    ports.start_pressed = port_start_pressed;
    ports.estop_active = port_estop_active;
    ports.start_zone = port_start_zone;
    ports.telemetry = port_telemetry;
    now_ms = 0;
    memset(&wheel, 0, sizeof(wheel));
    wheel_valid = false;
    imu_head = imu_count = 0;
    button_start = button_estop = 0;
    button_zone = 1;
    fifo_reset(&vision_rx);
    fifo_reset(&vision_tx);
    fifo_reset(&radar_rx);
    fifo_reset(&radar_tx);
    memset(wheel_rpm, 0, sizeof(wheel_rpm));
    wheel_rpm_fresh = false;
    motors_enabled = false;
    move_pending = false;
    position_mode = 1;
    arm_absent = false;
    wheel_bus = false;
    bus_ms = 0;
    zdt_ack = zdt_accel = zdt_silent = 0;
    zdt_sync = 1;
    zdt_period_ms = 10;
    ports_mask = 0xFFFFu;
    dirty_reads = false;
    fifo_reset(&tlm_tx);
    fifo_reset(&wire_tx);
    host_step_no = refuse_until = 0;
    replay_mode = false;
    replay_write_calls = 0;
    replay_arm_ok = false;
    memset(&replay_arm, 0, sizeof(replay_arm));
    HostWorkcell_Reset();
    HostWorkcell_ReplaySense(0, 0, NULL);
}

int Host_Configure(const char *key, double value)
{
    if (!strcmp(key, "wheels.radius_mm")) config.wheels.radius_mm = (float)value;
    else if (!strcmp(key, "wheels.half_span_mm")) config.wheels.half_span_mm = (float)value;
    else if (!strcmp(key, "wheels.lateral_scale")) config.wheels.lateral_scale = (float)value;
    else if (!strcmp(key, "wheels.pulses_per_rev")) {
        if (wheel_bus && value != 65536.0) return 0;   /* bus counts are 65536/rev */
        config.wheels.pulses_per_rev = (float)value;
    }
    else if (!strcmp(key, "wheel_bus")) {
        if (value != 0.0 && value != 1.0) return 0;
        if (value != 0.0 && config.wheels.pulses_per_rev != 65536.0f) return 0;
        wheel_bus = value != 0.0;
    }
    else if (!strcmp(key, "zdt.ack")) zdt_ack = (uint8_t)value;
    else if (!strcmp(key, "zdt.accel")) zdt_accel = (uint8_t)value;
    else if (!strcmp(key, "zdt.sync")) zdt_sync = (uint8_t)value;
    else if (!strcmp(key, "zdt.period_ms")) {
        if (!(value >= 1.0 && value <= 1000.0)) return 0;
        zdt_period_ms = (uint16_t)value;
    }
    else if (!strcmp(key, "zdt.silent_address")) {
        zdt_silent = (uint8_t)value;
        zdt_motors.cfg.silent_addr = zdt_silent;   /* live: mid-run dropout knob */
    }
    else if (!strcmp(key, "ignore_lane_clearance")) config.ignore_lane_clearance = value != 0.0;
    else if (!strcmp(key, "lane_clearance_mm")) config.lane_clearance_mm = (float)value;
    else if (!strcmp(key, "start_sigma_mm")) config.start_sigma_mm = (float)value;
    else if (!strcmp(key, "start_sigma_deg"))
        config.start_sigma_rad = (float)value * 0.017453292519943295f;
    else if (!strcmp(key, "radar.confirmed")) config.radar.confirmed = value != 0.0;
    else if (!strcmp(key, "radar.node")) config.radar.node = (uint8_t)value;
    else if (!strcmp(key, "launch.radar_rescan")) config.launch.radar_rescan = (uint8_t)value;
    else if (!strcmp(key, "launch.radar_scan_timeout_ms"))
        config.launch.radar_scan_timeout_ms = (uint32_t)value;
    else if (!strcmp(key, "cruise_mm_s")) config.cruise_mm_s = (float)value;
    else if (!strcmp(key, "degraded_mm_s")) config.degraded_mm_s = (float)value;
    else if (!strcmp(key, "localizer.k_along")) config.localizer.k_along = (float)value;
    else if (!strcmp(key, "localizer.k_cross")) config.localizer.k_cross = (float)value;
    else if (!strcmp(key, "localizer.k_strafe")) config.localizer.k_strafe = (float)value;
    else if (!strcmp(key, "localizer.bias_ready_ms")) config.localizer.bias_ready_ms = (uint32_t)value;
    else if (!strcmp(key, "localizer.gyro_scale")) config.localizer.gyro_scale = (float)value;
    else if (!strcmp(key, "drill")) config.drill = (uint8_t)value;
    else if (!strcmp(key, "telemetry_level")) config.telemetry_level = (uint8_t)value;
    else if (!strcmp(key, "time_limit_ms") || !strcmp(key, "time_budget.transfer_ms") ||
             !strcmp(key, "time_budget.reserve_ms")) {
        if (!(value >= 0.0 && value <= 3600000.0)) return 0;
        if (!strcmp(key, "time_limit_ms")) config.time_limit_ms = (uint32_t)value;
        else if (!strcmp(key, "time_budget.transfer_ms")) config.time_budget.transfer_ms = (uint32_t)value;
        else config.time_budget.reserve_ms = (uint32_t)value;
    }
    else if (!strcmp(key, "time_budget.speed_mm_s")) config.time_budget.speed_mm_s = (float)value;
    else if (!strncmp(key, "manip.", 6)) {
        const char *k = key + 6;
        AlignConfig *al = &config.align;
        if (!strcmp(k, "align_tol_px")) al->tol_px = (float)value;
        else if (!strcmp(k, "align_frames")) al->frames = (uint8_t)value;
        else if (!strcmp(k, "obs_max_age_ms")) al->max_age_ms = (uint32_t)value;
        else if (!strcmp(k, "align_max_step_px")) al->max_step_px = (float)value;
        else return 0;
    }
    else if (!strncmp(key, "launch.", 7)) {
        const char *k = key + 7;
        LaunchConfig *l = &config.launch;
        if (!strcmp(k, "expand_timeout_ms")) l->expand_timeout_ms = (uint32_t)value;
        else if (!strcmp(k, "start_fix_timeout_ms")) l->start_fix_timeout_ms = (uint32_t)value;
        else if (!strcmp(k, "start_fix_required")) l->start_fix_required = (uint8_t)value;
        else return 0;
    }
    else if (!strncmp(key, "site.", 5)) {
        const char *k = key + 5;
        SiteConfig *s = &config.site;
        if (!strcmp(k, "qr_dwell_ms")) s->qr_dwell_ms = (uint32_t)value;
        else if (!strcmp(k, "qr_step_mm")) s->qr_step_mm = (float)value;
        else if (!strcmp(k, "qr_search_speed_mm_s")) s->qr_search_speed_mm_s = (float)value;
        else if (!strcmp(k, "qr_timeout_ms")) s->qr_timeout_ms = (uint32_t)value;
        else if (!strcmp(k, "raw_dock_dx_mm")) s->raw_dock_dx_mm = (float)value;
        else if (!strcmp(k, "qr_board_y_mm")) s->qr_board_y_mm = (float)value;
        else if (!strcmp(k, "search_half_range_mm")) s->search_half_range_mm = (float)value;
        else if (!strcmp(k, "turntable_center_x_mm")) s->turntable_center_mm[0] = (float)value;
        else if (!strcmp(k, "turntable_center_y_mm")) s->turntable_center_mm[1] = (float)value;
        else return 0;
    }
    else if (!strcmp(key, "arm.absent")) arm_absent = value != 0.0;
    else if (!strcmp(key, "arm.stow_theta_deg")) HostWorkcell_SetStowTheta((float)value);
    else if (!strcmp(key, "position_mode")) position_mode = value != 0.0;
    else if (!strcmp(key, "ports.mask")) ports_mask = (uint32_t)value;
    else if (!strcmp(key, "profile.board")) {
        /* Board profile: reset to CarConfig_Default (no host fixture
         * overrides, board telemetry level, UNKNOWN quantities stay zero).
         * Must be the first configure key applied; later keys override it. */
        if (value != 0.0) CarConfig_Default(&config);
    }
    else if (!strcmp(key, "test.dirty_reads")) dirty_reads = value != 0.0;
    else if (!strncmp(key, "camera.", 7)) {
        const char *k = key + 7;
        CameraModel *cm = &config.camera;
        if (!strcmp(k, "fx")) cm->fx = (float)value;
        else if (!strcmp(k, "fy")) cm->fy = (float)value;
        else if (!strcmp(k, "cx")) cm->cx = (float)value;
        else if (!strcmp(k, "cy")) cm->cy = (float)value;
        else if (!strcmp(k, "k1")) cm->k1 = (float)value;
        else if (!strcmp(k, "k2")) cm->k2 = (float)value;
        else if (!strncmp(k, "mount", 5) && k[5] >= '0' && k[5] <= '8' &&
                 k[6] == '\0') cm->mount[k[5] - '0'] = (float)value;
        else return 0;
    }
    else if (!strcmp(key, "camera_arm.pivot_x_mm")) config.camera_arm.pivot_x_mm = (float)value;
    else if (!strcmp(key, "camera_arm.pivot_y_mm")) config.camera_arm.pivot_y_mm = (float)value;
    else if (!strcmp(key, "camera_arm.radius_mm")) config.camera_arm.radius_mm = (float)value;
    else if (!strcmp(key, "camera_arm.lateral_mm")) config.camera_arm.lateral_mm = (float)value;
    else if (!strcmp(key, "raw_pickup.enabled")) config.raw_pickup.enabled = value != 0.0;
    else if (!strcmp(key, "raw_pickup.top_z_mm")) config.raw_pickup.top_z_mm = (float)value;
    else if (!strcmp(key, "raw_pickup.grasp_z_mm")) config.raw_pickup.grasp_z_mm = (float)value;
    else if (!strcmp(key, "raw_pickup.aim_view_mm")) config.raw_pickup.aim_view_mm = (float)value;
    else if (!strcmp(key, "raw_pickup.clamp_tol_mm")) {
        if (!isfinite(value) || value < 0.0 || value > 10.0) return 0;
        config.raw_pickup.clamp_tol_mm = (float)value;
    }
    else if (!strcmp(key, "raw_pickup.close_reaim_limit_mm")) {
        if (!isfinite(value) || value < 0.0 || value > 20.0) return 0;
        config.raw_pickup.close_reaim_limit_mm = (float)value;
    }
    else if (!strcmp(key, "raw_pickup.settle_ms")) {
        if (!(value >= 1.0 && value <= 3000.0)) return 0;
        config.raw_pickup.settle_ms = (uint32_t)value;
    }
    else if (!strncmp(key, "carrier.", 8)) {
        const char *k = key + 8;
        CarrierConfig *p = &config.carrier;
        if (!strcmp(k, "enabled")) p->enabled = value != 0.0;
        else if (!strcmp(k, "pick_grip_mm")) p->pick_grip_mm = (float)value;
        else if (!strcmp(k, "raw_grip_mm")) p->raw_grip_mm = (float)value;
        else if (!strcmp(k, "process_grip_mm")) p->process_grip_mm = (float)value;
        else if (!strcmp(k, "release_clearance_mm")) p->release_clearance_mm = (float)value;
        else if (!strncmp(k, "bay", 3) && k[3] >= '1' && k[3] <= '3' &&
                 (!strcmp(k + 4, "_x_mm") || !strcmp(k + 4, "_y_mm") || !strcmp(k + 4, "_z_mm"))) {
            p->bay_mm[k[3] - '1'][k[5] - 'x'] = (float)value;
        } else return 0;
    }
    else if (!strncmp(key, "process_dock.", 13) || !strncmp(key, "buffer_dock.", 12)) {
        const bool buffer = key[0] == 'b';
        const char *k = key + (buffer ? 12 : 13);
        ProcessDockProfile *p = buffer ? &config.buffer_docks : &config.process_docks;
        if (!strcmp(k, "speed_mm_s")) p->speed_mm_s = (float)value;
        else if (!strcmp(k, "timeout_ms")) {
            if (!(value >= 0.0 && value <= UINT32_MAX)) return 0;
            p->timeout_ms = (uint32_t)value;
        } else if (!strncmp(k, "slot", 4) && k[4] >= '1' && k[4] <= '3') {
            ProcessDock *point = &p->slots[k[4] - '1'];
            if (!strcmp(k + 5, "_dx_mm")) point->dx_mm = (float)value;
            else if (!strcmp(k + 5, "_dy_mm")) point->dy_mm = (float)value;
            else if (!strcmp(k + 5, "_dyaw_deg")) point->dyaw_deg = (float)value;
            else if (!strcmp(k + 5, "_sweep_mm")) point->sweep_clearance_mm = (float)value;
            else return 0;
        } else return 0;
    }
    else if (!strncmp(key, "process_place.", 14) || !strncmp(key, "buffer_place.", 13)) {
        const bool buffer = key[0] == 'b';
        const char *k = key + (buffer ? 13 : 14);
        VisualPlacementConfig *p = buffer ? &config.buffer_place : &config.process_place;
        if (!strcmp(k, "enabled")) p->enabled = value != 0.0;
        else if (!strcmp(k, "top_z_mm")) p->top_z_mm = (float)value;
        else if (!strcmp(k, "ring_aim")) p->ring_aim = value != 0.0;
        else if (!strcmp(k, "ring_z_mm")) p->ring_z_mm = (float)value;
        else if (!strcmp(k, "release_lift_mm")) p->release_lift_mm = (float)value;
        else if (!strcmp(k, "pick_lift_mm")) p->pick_lift_mm = (float)value;
        else if (!strcmp(k, "pick_clamp_mm")) p->pick_clamp_mm = (float)value;
        else if (!strcmp(k, "pick_reaim_mm")) p->pick_reaim_mm = (float)value;
        else if (!strcmp(k, "pick_keep_close_target")) p->pick_keep_close_target = value != 0.0;
        else if (!strcmp(k, "pick_aim_mm")) p->pick_aim_mm = (float)value;
        else if (!strcmp(k, "inspect_alt_mm")) p->inspect_alt_mm = (float)value;
        else if (!strcmp(k, "support_survey_mm")) p->support_survey_mm = (float)value;
        else if (!strncmp(k, "slot", 4) && k[4] >= '1' && k[4] <= '3' &&
                 !strcmp(k + 5, "_survey_mm")) p->pick_survey_mm[k[4] - '1'] = (float)value;
        else if (!strncmp(k, "ladder", 6) && k[6] >= '1' && k[6] <= '3' &&
                 !strcmp(k + 7, "_mm")) {
            /* The ladder only serves unloaded process retrieval. */
            if (buffer && value != 0.0) return 0;
            p->pick_ladder_mm[k[6] - '1'] = (float)value;
        }
        else if (!strncmp(k, "slot", 4) && k[4] >= '1' && k[4] <= '3' &&
                 !strcmp(k + 5, "_aim_view_mm")) p->pick_aim_view_mm[k[4] - '1'] = (float)value;
        else if (!strcmp(k, "pick_aim_prefer_travel")) {
            if (!(value >= 0.0 && value <= 7.0)) return 0;
            p->pick_aim_prefer_travel = (uint8_t)value;
        }
        else if (!strcmp(k, "view_retry_ms")) {
            if (!(value >= 0.0 && value < 2000.0)) return 0;
            p->view_retry_ms = (uint32_t)value;
        }
        else if (!strcmp(k, "inspect_lift_mm")) p->inspect_lift_mm = (float)value;
        else if (!strcmp(k, "tolerance_mm")) p->tolerance_mm = (float)value;
        else if (!strcmp(k, "settle_ms")) {
            if (!(value >= 1.0 && value < 3000.0)) return 0;
            p->settle_ms = (uint32_t)value;
        } else if (!strcmp(k, "frames")) {
            if (!(value >= 2.0 && value <= UINT8_MAX)) return 0;
            p->frames = (uint8_t)value;
        } else if (!strncmp(k, "slot", 4) && k[4] >= '1' && k[4] <= '3' &&
                   (!strcmp(k + 5, "_x_mm") || !strcmp(k + 5, "_y_mm"))) {
            p->slot_mm[k[4] - '1'][k[6] == 'y'] = (float)value;
        } else return 0;
    }
    else if (!strncmp(key, "arm_geom.", 9)) {
        const char *k = key + 9;
        ArmGeom *g = &config.arm_geom;
        if (!strcmp(k, "pivot_x_mm")) g->pivot_x_mm = (float)value;
        else if (!strcmp(k, "pivot_y_mm")) g->pivot_y_mm = (float)value;
        else if (!strcmp(k, "r_cam_mm")) g->r_cam_mm = (float)value;
        else if (!strcmp(k, "tcp_out_mm")) g->tcp_out_mm = (float)value;
        else if (!strcmp(k, "tcp_lat_mm")) g->tcp_lat_mm = (float)value;
        else if (!strcmp(k, "tcp_below_mm")) g->tcp_below_mm = (float)value;
        else return 0;
    }
    else if (!strncmp(key, "arm_reach.", 10)) {
        const char *k = key + 10;
        ArmReach *r = &config.arm_reach;
        if (!strcmp(k, "yaw_min_deg")) r->yaw_min_rad = (float)value * 0.017453292519943295f;
        else if (!strcmp(k, "yaw_max_deg")) r->yaw_max_rad = (float)value * 0.017453292519943295f;
        else if (!strcmp(k, "slide_min_mm")) r->slide_min_mm = (float)value;
        else if (!strcmp(k, "slide_max_mm")) r->slide_max_mm = (float)value;
        else return 0;
    }
    else if (!strcmp(key, "drive_view.theta_deg"))
        config.drive_view.theta_rad = (float)value * 0.017453292519943295f;
    else if (!strcmp(key, "drive_view.height_mm")) config.drive_view.height_mm = (float)value;
    else if (!strncmp(key, "locu.", 5)) {
        const char *k = key + 5;
        LocUpdateConfig *u = &config.locu;
        if (!strcmp(k, "min_score")) u->min_score = (uint8_t)value;
        else if (!strcmp(k, "sigma_px")) u->sigma_px = (float)value;
        else if (!strcmp(k, "sigma_model_mm")) u->sigma_model_mm = (float)value;
        else if (!strcmp(k, "trusted_radius_mm")) u->trusted_radius_mm = (float)value;
        else if (!strcmp(k, "occlude_half_x_mm")) u->occlude_half_x_mm = (float)value;
        else if (!strcmp(k, "occlude_half_y_mm")) u->occlude_half_y_mm = (float)value;
        else if (!strcmp(k, "cand_max_mm")) u->cand_max_mm = (float)value;
        else if (!strcmp(k, "assoc_chi2")) u->assoc_chi2 = (float)value;
        else if (!strcmp(k, "baseline_mm")) u->baseline_mm = (float)value;
        else if (!strcmp(k, "pair_residual_mm")) u->pair_residual_mm = (float)value;
        else if (!strcmp(k, "inlier_mm")) u->inlier_mm = (float)value;
        else if (!strcmp(k, "cost_per_mm")) u->cost_per_mm = (float)value;
        else if (!strcmp(k, "cost_per_rad")) u->cost_per_rad = (float)value;
        else if (!strcmp(k, "ambiguity_cost")) u->ambiguity_cost = (float)value;
        else if (!strcmp(k, "ambiguity_mm")) u->ambiguity_mm = (float)value;
        else if (!strcmp(k, "ambiguity_rad")) u->ambiguity_rad = (float)value;
        else if (!strcmp(k, "hyp_gate_mm")) u->hyp_gate_mm = (float)value;
        else if (!strcmp(k, "hyp_gate_rad")) u->hyp_gate_rad = (float)value;
        else if (!strcmp(k, "reloc_gate_mm")) u->reloc_gate_mm = (float)value;
        else if (!strcmp(k, "reloc_gate_rad")) u->reloc_gate_rad = (float)value;
        else if (!strcmp(k, "pose_chi2")) u->pose_chi2 = (float)value;
        else if (!strcmp(k, "point_chi2")) u->point_chi2 = (float)value;
        else if (!strcmp(k, "point_confirm_mm")) u->point_confirm_mm = (float)value;
        else if (!strcmp(k, "point_confirm_rad")) u->point_confirm_rad = (float)value;
        else if (!strcmp(k, "point_confirm_ms")) u->point_confirm_ms = (uint32_t)value;
        else if (!strcmp(k, "max_delay_ms")) u->max_delay_ms = (uint32_t)value;
        else if (!strcmp(k, "latency_ms")) u->latency_ms = (uint32_t)value;
        else if (!strcmp(k, "reloc_sigma_mm")) u->reloc_sigma_mm = (float)value;
        else if (!strcmp(k, "reloc_sigma_rad")) u->reloc_sigma_rad = (float)value;
        else if (!strcmp(k, "edge_min_score")) u->edge_min_score = (uint8_t)value;
        else if (!strcmp(k, "edge_min_len_mm")) u->edge_min_len_mm = (float)value;
        else if (!strcmp(k, "edge_sigma_mm")) u->edge_sigma_mm = (float)value;
        else if (!strcmp(k, "edge_sigma_rad")) u->edge_sigma_rad = (float)value;
        else if (!strcmp(k, "edge_gate_rad")) u->edge_gate_rad = (float)value;
        else if (!strcmp(k, "edge_gate_mm")) u->edge_gate_mm = (float)value;
        else if (!strcmp(k, "edge_end_margin_mm"))
            u->edge_end_margin_mm = (float)value;
        else if (!strcmp(k, "edge_chi2")) u->edge_chi2 = (float)value;
        else if (!strcmp(k, "enabled_edge_kinds")) {
            /* Bitmask: bit k enables edge kind k (k < 8). */
            static uint8_t kinds[8];
            int bits = (int)value, n = 0;
            if (bits < 0) bits = 0;
            for (int b = 0; b < 8; ++b)
                if (bits & (1 << b)) kinds[n++] = (uint8_t)b;
            u->enabled_edge_kinds = kinds;
            u->enabled_edge_kind_count = (uint8_t)n;
        }
        else if (!strcmp(k, "view_yaw_tol_deg")) config.view_yaw_tol_deg = (float)value;
        else if (!strcmp(k, "view_lift_tol_mm")) config.view_lift_tol_mm = (float)value;
        else if (!strcmp(k, "view_settle_ms")) config.view_settle_ms = (uint32_t)value;
        else if (!strcmp(k, "hold_timeout_ms")) config.hold_timeout_ms = (uint32_t)value;
        else if (!strcmp(k, "reloc_timeout_ms")) config.reloc_timeout_ms = (uint32_t)value;
        else if (!strcmp(k, "reloc_reject_count")) config.reloc_reject_count = (uint8_t)value;
        else if (!strcmp(k, "reloc_reject_mm")) config.reloc_reject_mm = (float)value;
        else if (!strcmp(k, "reloc_confirm_mm")) config.reloc_confirm_mm = (float)value;
        else if (!strcmp(k, "reloc_confirm_rad")) config.reloc_confirm_rad = (float)value;
        else if (!strcmp(k, "reloc_confirm_ms")) config.reloc_confirm_ms = (uint32_t)value;
        else if (!strcmp(k, "all_kinds") && value != 0.0) {
            /* Test control: enable every landmark kind, not just field.json's. */
            static const uint8_t all[4] = {0u, 1u, 2u, 3u};
            u->enabled_kinds = all;
            u->enabled_kind_count = 4u;
        }
        else return 0;
    }
    else if (!strncmp(key, "follower.", 9)) {
        const char *k = key + 9;
        FollowConfig *f = &config.follower;
        const float deg = 0.017453292519943295f;
        if (!strcmp(k, "cruise_mm_s")) f->cruise_mm_s = (float)value;
        else if (!strcmp(k, "accel_mm_s2")) f->accel_mm_s2 = (float)value;
        else if (!strcmp(k, "turn_deg_s")) f->turn_rad_s = (float)value * deg;
        else if (!strcmp(k, "turn_accel_deg_s2")) f->turn_accel_rad_s2 = (float)value * deg;
        else if (!strcmp(k, "via_mm")) f->via_mm = (float)value;
        else if (!strcmp(k, "via_deg")) f->via_rad = (float)value * deg;
        else if (!strcmp(k, "dock_mm")) f->dock_mm = (float)value;
        else if (!strcmp(k, "dock_deg")) f->dock_rad = (float)value * deg;
        else if (!strcmp(k, "arrive_mm")) f->arrive_mm = (float)value;
        else if (!strcmp(k, "arrive_deg")) f->arrive_rad = (float)value * deg;
        else if (!strcmp(k, "k_cross")) f->k_cross = (float)value;
        else if (!strcmp(k, "kd_cross")) f->kd_cross = (float)value;
        else if (!strcmp(k, "k_heading")) f->k_heading = (float)value;
        else if (!strcmp(k, "kd_heading")) f->kd_heading = (float)value;
        else if (!strcmp(k, "cross_cap_mm_s")) f->cross_cap_mm_s = (float)value;
        else if (!strcmp(k, "stop_gain")) f->stop_gain = (float)value;
        else if (!strcmp(k, "turn_stop_gain")) f->turn_stop_gain = (float)value;
        else if (!strcmp(k, "fine_stop")) f->fine_stop = value != 0.0;
        else if (!strcmp(k, "fine_min_mm")) f->fine_min_mm = (float)value;
        else if (!strcmp(k, "fine_min_deg")) f->fine_min_rad = (float)value * deg;
        else if (!strcmp(k, "fine_timeout_ms")) f->fine_timeout_ms = (uint32_t)value;
        else return 0;
    }
    else return 0;
    return 1;
}

void Host_Init(void)
{
    /* ports.mask: bits clear the corresponding port to NULL before Car_Init,
     * matching the mask the H frame reports for a board record. */
    CarPorts masked = ports;
    if (!(ports_mask & 1u)) masked.now_ms = NULL;
    if (!(ports_mask & 2u)) masked.wheels_set_rpm = NULL;
    if (!(ports_mask & 4u)) masked.wheels_move_rel = NULL;
    if (!(ports_mask & 8u)) masked.wheels_read = NULL;
    if (!(ports_mask & 16u)) masked.motors_enable = NULL;
    if (!(ports_mask & 32u)) masked.arm_command = NULL;
    if (!(ports_mask & 64u)) masked.arm_read = NULL;
    if (!(ports_mask & 128u)) masked.imu_take = NULL;
    if (!(ports_mask & 256u)) masked.vision_read = NULL;
    if (!(ports_mask & 512u)) masked.vision_write = NULL;
    if (!(ports_mask & 1024u)) masked.radar_read = NULL;
    if (!(ports_mask & 2048u)) masked.radar_write = NULL;
    if (!(ports_mask & 4096u)) masked.start_pressed = NULL;
    if (!(ports_mask & 8192u)) masked.estop_active = NULL;
    if (!(ports_mask & 16384u)) masked.start_zone = NULL;
    if (!(ports_mask & 32768u)) masked.telemetry = NULL;
    if (wheel_bus) {
        ZdtBusConfig bus_cfg;
        ZdtBus_DefaultConfig(&bus_cfg);
        static const uint8_t addr[4] = {1u, 2u, 3u, 4u};
        memcpy(bus_cfg.address, addr, sizeof(addr));
        bus_cfg.accel = zdt_accel;
        bus_cfg.ack = zdt_ack;
        bus_cfg.sync = zdt_sync;
        bus_cfg.period_ms = zdt_period_ms;
        ZdtBus_Init(&zdt, &bus_cfg, now_ms);
        ZdtSimConfig sim_cfg;
        ZdtSim_DefaultConfig(&sim_cfg);
        memcpy(sim_cfg.address, addr, sizeof(addr));
        sim_cfg.silent_addr = zdt_silent;
        ZdtSim_Init(&zdt_motors, &sim_cfg, now_ms * 1000.0);
        bus_ms = now_ms;
    }
    Car_Init(&config, &masked);
}

void Host_SetClock(uint32_t ms) { now_ms = ms; }

void Host_SetWheels(uint32_t sample_ms, const int32_t pulses[4],
                    uint32_t move_id, int move_done, int valid)
{
    wheel.ms = sample_ms;
    memcpy(wheel.pulses, pulses, sizeof(wheel.pulses));
    wheel.move_id = move_id;
    wheel.move_done = move_done != 0;
    wheel_valid = valid != 0;
}

int Host_WheelMove(int32_t pulses[4], uint32_t *move_id)
{
    if (!move_pending) return 0;
    memcpy(pulses, pending_pulses, sizeof(pending_pulses));
    *move_id = pending_move_id;
    move_pending = false;
    return 1;
}

void Host_PushImu(uint32_t sample_ms, float ax_mps2, float ay_mps2,
                  float yaw_rate_rad_s, int stationary)
{
    imu_queue[(imu_head + imu_count) % 32u] = (PoseImuSample){
        .ms = sample_ms, .ax_mps2 = ax_mps2, .ay_mps2 = ay_mps2,
        .yaw_rate_rad_s = yaw_rate_rad_s, .stationary = stationary != 0};
    if (imu_count < 32u) ++imu_count;
    else imu_head = (imu_head + 1u) % 32u; /* drop oldest */
}

void Host_SetButtons(int start_pressed, int estop_active, int zone)
{
    button_start = start_pressed != 0;
    button_estop = estop_active != 0;
    button_zone = zone;
}

void Host_FeedVision(const uint8_t *data, size_t size)
{
    fifo_push(&vision_rx, data, size);
}

void Host_FeedRadar(const uint8_t *data, size_t size)
{
    fifo_push(&radar_rx, data, size);
}

void Host_Step(void)
{
    if (wheel_bus) {
        /* Advance the bus for the elapsed milliseconds: one millisecond of
         * wire time per iteration, driver frame out before the model sees it. */
        uint8_t rx[64], tx[ZDT_BUS_FRAME_MAX];
        while (bus_ms != now_ms) {
            const size_t rn = ZdtSim_Poll(&zdt_motors, bus_ms * 1000.0, rx, sizeof(rx));
            const size_t tn = ZdtBus_Step(&zdt, bus_ms, rx, rn, tx, sizeof(tx));
            if (tn) {
                uint8_t rec[1 + ZDT_BUS_FRAME_MAX];
                rec[0] = (uint8_t)tn;
                memcpy(rec + 1, tx, tn);
                fifo_push(&wire_tx, rec, tn + 1u);
                ZdtSim_Feed(&zdt_motors, tx, tn, bus_ms * 1000.0);
            }
            ZdtSim_Advance(&zdt_motors, (bus_ms + 1u) * 1000.0);
            ++bus_ms;
        }
    }
    wheel_rpm_fresh = false;
    ++host_step_no;
    Car_Step();
}

int Host_BusRpm(float rpm[4])
{
    if (!wheel_bus) return 0;
    for (unsigned i = 0u; i < 4u; ++i) rpm[i] = (float)ZdtSim_Rpm(&zdt_motors, (int)i);
    return 1;
}

void Host_BusStats(uint32_t out[6])
{
    const ZdtBusStats *s = ZdtBus_Stats(&zdt);
    out[0] = s->cycles; out[1] = s->overruns; out[2] = s->timeouts;
    out[3] = s->stray; out[4] = s->replies; out[5] = s->errors;
}

size_t Host_BusWire(uint8_t *out, size_t capacity)
{
    return fifo_take(&wire_tx, out, capacity);
}

int Host_WheelRpm(float rpm[4])
{
    memcpy(rpm, wheel_rpm, sizeof(wheel_rpm));
    return wheel_rpm_fresh ? 1 : 0;
}

int Host_MotorsEnabled(void)
{
    return motors_enabled ? 1 : 0;
}

size_t Host_TakeVision(uint8_t *out, size_t capacity)
{
    return fifo_take(&vision_tx, out, capacity);
}

size_t Host_TakeRadar(uint8_t *out, size_t capacity)
{
    return fifo_take(&radar_tx, out, capacity);
}

static const char *const state_names[] = {"BOOT", "READY", "RUN", "DONE", "FAULT"};
static const char *const stop_names[] = {"NONE", "CONFIG", "NOT_STARTED", "ESTOP", "ROUTE",
                                         "POSE", "ARM", "MISSION"};
static const char *const loc_names[] = {"INIT", "OK", "DEGRADED", "LOST"};
static const char *const radar_names[] = {"DISABLED", "HELLO", "SELECT", "READ", "SCAN",
                                          "READY", "FAULT"};
static const char *const mission_names[] = {"IDLE", "DRIVE", "QR", "TARGET", "GRIP",
                                            "DONE", "FAULT", "DOCK"};
static const char *const mission_fault_names[] = {"LINK", "POSE", "TIMEOUT", "TOOL",
                                                   "INVENTORY"};
static const char *const grip_stage_names[] = {"IDLE", "RAISE", "AIM", "OPEN", "LOWER",
                                               "CLAMP", "PROOF", "RELEASE", "VERIFY",
                                               "RETRACT", "STOW", "DONE", "FAULT", "REAIM_RAISE", "AIM_VIEW"};
static const char *const grip_fault_names[] = {"-", "TIMEOUT", "INTERLOCK", "UNEXPECTED_LOAD",
                                               "NO_CONTACT", "LOAD_LOST"};
static const char *const follow_names[] = {"IDLE", "TURN", "MOVE", "SETTLE", "FINE", "DONE"};

size_t Host_StatusLine(char *out, size_t capacity)
{
    CarStatus st;
    Car_GetStatus(&st);
    char task[20];
    snprintf(task, sizeof(task), "%s", st.task[0] ? st.task : "-");
    int n = snprintf(out, capacity,
        "state=%s stop=%s zone=%u round_id=%u now_ms=%lu elapsed_ms=%lu idle_ms=%lu time_up=%d "
        "loc=%s pose=%.6g,%.6g,%.6g sigma_major_mm=%.6g sigma_yaw_rad=%.6g gyro_bias=%.6g "
        "bias_ready=%d stationary=%d wheels_still=%d slip=%d motion_allowed=%d motors_enabled=%d speed_limit_mm_s=%.6g "
        "twist=%.6g,%.6g,%.6g radar=%s route_ready=%d failed_stage=%u grid_count=%u turn_fallbacks=%u "
        "vision_alive=%d vision_mode_confirmed=%d scan=%u,%u,%u "
        "vision_accepted=%lu vision_rejected=%lu feature_frames=%lu "
        "mission=%s mission_fault=%s stage=%u waypoint=%u operation=%u "
        "transfer=%u,%u,%u,%u,%u,%u,%u,%u base_target=%.6g,%.6g,%.6g "
        "grip_stage=%s grip_fault=%s may_hold=%d holding=%d "
        "cargo=%u,%u,%u process=%u,%u,%u buffer=%u,%u,%u buffer_layers=%u,%u,%u task=%s "
        "lane_clearance_mm=%.6g drill=%u follow_state=%s follow_reached=%u "
        "loc_mode=%u fix_pose=%lu fix_point=%lu fix_rejected=%lu fix_dropped=%lu "
        "fix_shift_mm=%.6g fix_edge=%lu picks=%u places=%u selfcheck=%s launch=%u qr_search=%u "
        "radar_scans=%u route_scan=%u",
        state_names[st.state], stop_names[st.stop], (unsigned)st.zone, (unsigned)st.round_id,
        (unsigned long)st.now_ms, (unsigned long)st.elapsed_ms, (unsigned long)st.idle_ms,
        (int)st.time_up,
        loc_names[st.loc], st.pose.x_mm, st.pose.y_mm, st.pose.yaw_rad,
        st.sigma_major_mm, st.sigma_yaw_rad, st.gyro_bias, (int)st.bias_ready,
        (int)st.stationary, (int)st.wheels_still, (int)st.slip, (int)st.motion_allowed, (int)st.motors_enabled,
        st.speed_limit_mm_s, st.twist.vx_mm_s, st.twist.vy_mm_s, st.twist.yaw_rate_rad_s,
        radar_names[st.radar], (int)st.route_ready, (unsigned)st.failed_stage,
        (unsigned)st.grid_count, (unsigned)st.turn_fallbacks,
        (int)st.vision_alive, (int)st.vision_mode_confirmed,
        (unsigned)st.scan.mode, (unsigned)st.scan.station, (unsigned)st.scan.target_id,
        (unsigned long)st.vision_accepted, (unsigned long)st.vision_rejected,
        (unsigned long)st.feature_frames,
        mission_names[st.mission],
        st.mission == MISSION_FAULT ? mission_fault_names[st.mission_fault] : "-",
        (unsigned)st.stage, (unsigned)st.waypoint, (unsigned)st.operation,
        (unsigned)st.transfer.id, (unsigned)st.transfer.station, (unsigned)st.transfer.batch,
        (unsigned)st.transfer.color, (unsigned)st.transfer.slot, (unsigned)st.transfer.layer,
        (unsigned)st.transfer.pick, (unsigned)st.transfer.carrier,
        st.base_target.x_mm, st.base_target.y_mm, st.base_target.yaw_deg,
        grip_stage_names[st.grip_stage], grip_fault_names[st.grip_fault],
        (int)st.may_hold, (int)st.holding,
        (unsigned)st.cargo[0], (unsigned)st.cargo[1], (unsigned)st.cargo[2],
        (unsigned)st.process[0], (unsigned)st.process[1], (unsigned)st.process[2],
        (unsigned)st.buffer[0], (unsigned)st.buffer[1], (unsigned)st.buffer[2],
        (unsigned)st.buffer_layers[0], (unsigned)st.buffer_layers[1], (unsigned)st.buffer_layers[2],
        task, st.lane_clearance_mm, (unsigned)st.drill,
        follow_names[st.follow_state], (unsigned)st.follow_reached,
        (unsigned)st.loc_mode, (unsigned long)st.fix_pose, (unsigned long)st.fix_point,
        (unsigned long)st.fix_rejected, (unsigned long)st.fix_dropped,
        st.fix_shift_mm, (unsigned long)st.fix_edge,
        (unsigned)st.picks, (unsigned)st.places, SelfCheck_Name(st.selfcheck),
        (unsigned)st.launch, (unsigned)st.qr_search,
        (unsigned)st.radar_scans, (unsigned)st.route_scan);
    if (n < 0) return 0;
    if ((size_t)n >= capacity) return capacity - 1u;
    return (size_t)n;
}

int Host_CameraValid(void)
{
    return Cam_Valid(&config.camera) ? 1 : 0;
}

int Host_WorkcellFault(const char *name)
{
    return HostWorkcell_SetFault(name);
}

size_t Host_RouteDump(char *out, size_t capacity)
{
    const NavigationRoute *r = Car_Route();
    if (!r) return 0;
    size_t used = 0;
    for (uint8_t s = 0; s < PP_MAX_STAGES; ++s) {
        for (uint8_t i = 0; i < r->count[s]; ++i) {
            const NavigationPose *p = &r->points[s][i];
            const int n = snprintf(out + used, used < capacity ? capacity - used : 0,
                                   "%u,%u,%.4g,%.4g,%.6g;", (unsigned)s, (unsigned)i,
                                   p->x_mm, p->y_mm, p->yaw_deg);
            if (n < 0) return used;
            used += (size_t)n < capacity - used ? (size_t)n : capacity - used;
            if (used >= capacity) return capacity - 1u;
        }
    }
    return used;
}

float Host_SiteRawDockDx(void)
{
    return Car_SiteRawDockDx();
}

float Host_SiteSetRawDockDx(float dx_mm)
{
    return Car_SetSiteRawDockDx(dx_mm);
}

size_t Host_LaneDump(char *out, size_t capacity)
{
    size_t used = 0;
    for (uint8_t i = 0; i < config.lanes.count; ++i) {
        const LaneSegment *l = &config.lanes.v[i];
        const int n = snprintf(out + used, used < capacity ? capacity - used : 0,
                               "%.4g,%.4g,%.4g,%.4g,%.6g;", l->ax_mm, l->ay_mm,
                               l->bx_mm, l->by_mm, l->clearance_mm);
        if (n < 0) return used;
        used += (size_t)n < capacity - used ? (size_t)n : capacity - used;
        if (used >= capacity) return capacity - 1u;
    }
    return used;
}

void Host_WorkcellCounts(unsigned *pickups, unsigned *drops)
{
    HostWorkcell_Counts(pickups, drops);
}

/* ---- M1-7 telemetry capture and replay injection -------------------------- */

size_t Host_TakeTelemetry(uint8_t *out, size_t capacity)
{
    return fifo_take(&tlm_tx, out, capacity);
}

void Host_TelemetryRefuse(int steps)
{
    refuse_until = host_step_no + (steps > 0 ? (uint32_t)steps : 0u);
}

void Host_Replay(int on)
{
    replay_mode = on != 0;
    if (!replay_mode) HostWorkcell_ReplaySense(0, 0, NULL);
}

void Host_SetWriteResults(unsigned calls)
{
    replay_write_calls = calls;
}

void Host_SetArm(int ok, uint32_t ms, uint32_t applied_id,
                 float yaw, float lift, float slide, float gap, unsigned flags)
{
    replay_arm_ok = ok != 0;
    replay_arm.ms = ms;
    replay_arm.applied_id = applied_id;
    replay_arm.actual.yaw_deg = yaw;
    replay_arm.actual.lift_mm = lift;
    replay_arm.actual.slide_mm = slide;
    replay_arm.actual.gap_mm = gap;
    replay_arm.valid = (flags & 1) != 0;
    replay_arm.moving = (flags & 2) != 0;
    replay_arm.limit_fault = (flags & 4) != 0;
    replay_arm.contact = (flags & 8) != 0;
    replay_arm.holding = (flags & 16) != 0;
}

void Host_SetEvidence(int called, int ok, const uint32_t ids[3],
                      const uint8_t cameras[2], const float pose[4],
                      uint32_t checked_transfer, unsigned flags)
{
    ManipEvidence ev;
    memset(&ev, 0, sizeof(ev));
    ev.target_id = ids[0];
    ev.target_frame_id = ids[1];
    ev.alignment_frame_id = ids[2];
    ev.target_camera_id = cameras[0];
    ev.alignment_camera_id = cameras[1];
    ev.target.yaw_deg = pose[0];
    ev.target.lift_mm = pose[1];
    ev.target.slide_mm = pose[2];
    ev.target.gap_mm = pose[3];
    ev.checked_transfer = checked_transfer;
    ev.aligned = (flags & 1u) != 0;
    ev.placement_confirmed = (flags & 2u) != 0;
    /* armed stays set for the whole replay; ok = called && ok, so a step whose
     * record has no E frame (called=0) still answers false if the core asks —
     * the extra E frame then shows up as a divergence against the record. */
    if (replay_mode) HostWorkcell_ReplaySense(1, called && ok, &ev);
}
