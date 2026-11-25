#include "PoseLink.h"
#include "Radar.h"
#include "TransportMission.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Host-only fixture. The peer IDs and parking/turn parameters are synthetic. */
static const RadarProfile peer = {
    .confirmed = true, .version = 0x81, .node = 1, .zone = 1,
    .hello_cmd = 0x21, .select_cmd = 0x22, .read_cmd = 0x23, .scan_cmd = 0x24,
    .heartbeat_cmd = 0x25, .hello_evt = 0x61, .ack_evt = 0x62, .saved_evt = 0x63,
    .grid_evt = 0x64, .status_evt = 0x65, .error_evt = 0x66
};
static const PathPlan_Config field = {
    {1, 0, 150, 150, 0, 300, 300, 0, 150, 150, 0, 1},
    300, 300, 5, 75, 160
};
static const GripperLimits tool = {-90, 145, 100, 400, 400, -25, 35, 35, 60, 10};
static NavigationRoute route;
static TransportMission mission;
static VisionLink vision;

static void peer_send(RadarStartup *r, uint8_t node, uint8_t type,
                      uint8_t *payload, uint16_t size, uint32_t now)
{
    uint8_t wire[100];
    size_t n = Radar_Encode(peer.version, node, type, 70, payload, size, wire, sizeof(wire));
    assert(n > 0);
    for (size_t i = 0; i < n; ++i) Radar_Feed(r, wire[i], now);
}

static void radar_fixture(void)
{
    const uint8_t vector[] = {7, 0x4c, 0x52, 0x81, 1, 0x21, 1, 1, 1, 3, 0x10, 0x34, 0};
    RadarStartup r;
    assert(!Radar_Begin(&r, NULL, 0));
    uint8_t tx[32];
    assert(!Radar_Prepare(&r, 100, tx, sizeof(tx)));
    assert(Radar_Begin(&r, &peer, 0));
    assert(Radar_Prepare(&r, 0, tx, sizeof(tx)) == sizeof(vector));
    assert(!memcmp(tx, vector, sizeof(vector)));
    Radar_Sent(&r, 0);
    uint8_t hello[13] = {1, 0, peer.version, 2};
    peer_send(&r, 2, peer.hello_evt, hello, sizeof(hello), 1);
    assert(r.state == RADAR_HELLO);
    tx[2] ^= 1u;
    for (size_t i = 0; i < sizeof(vector); ++i) Radar_Feed(&r, tx[i], 1);
    assert(r.rejected == 1);
    peer_send(&r, peer.node, peer.hello_evt, hello, sizeof(hello), 2);
    assert(r.state == RADAR_SELECT);
    assert(Radar_Prepare(&r, 3, tx, sizeof(tx)));
    Radar_Sent(&r, 3);
    uint8_t ack[2] = {peer.select_cmd, 0};
    peer_send(&r, peer.node, peer.ack_evt, ack, sizeof(ack), 4);
    assert(r.state == RADAR_SELECT);
    hello[3] = peer.zone;
    peer_send(&r, peer.node, peer.hello_evt, hello, sizeof(hello), 5);
    assert(r.state == RADAR_READ);
    assert(Radar_Prepare(&r, 6, tx, sizeof(tx)));
    Radar_Sent(&r, 6);
    uint8_t saved[33] = {0};
    peer_send(&r, peer.node, peer.saved_evt, saved, sizeof(saved), 7);
    ack[0] = peer.read_cmd;
    peer_send(&r, peer.node, peer.ack_evt, ack, sizeof(ack), 8);
    assert(r.state == RADAR_SCAN);
    assert(Radar_Prepare(&r, 9, tx, sizeof(tx)));
    Radar_Sent(&r, 9);
    uint8_t grid[] = {5, 1, 0, 0, 1, 3};
    uint8_t locked[] = {4, 0, 0, 3, 0};
    ack[0] = peer.scan_cmd;
    peer_send(&r, peer.node, peer.ack_evt, ack, sizeof(ack), 10);
    peer_send(&r, peer.node, peer.grid_evt, grid, sizeof(grid), 11);
    assert(r.state == RADAR_SCAN);
    peer_send(&r, peer.node, peer.status_evt, locked, sizeof(locked), 12);
    assert(r.state == RADAR_READY && r.scan_sequence == 261 && r.grid_count == 1);
    assert(Navigation_Build(&route, &field, true, r.grids, r.grid_count));
    assert(route.points[0][1].x_mm == 1230);
    assert(Radar_Prepare(&r, 512, tx, sizeof(tx)));
    Radar_Sent(&r, 512);
    peer_send(&r, peer.node, peer.status_evt, locked, sizeof(locked), 4000);
    assert(Radar_Prepare(&r, 5012, tx, sizeof(tx)));
    assert(!Radar_Prepare(&r, 9000, tx, sizeof(tx)) && r.state == RADAR_FAULT);
    const uint8_t isolate[] = {3, 5};
    assert(!Navigation_Build(&route, &field, true, isolate, sizeof(isolate)));
    assert(route.failed_stage == 0);
    assert(!Navigation_Build(&route, &field, false, NULL, 0));
    assert(Navigation_Build(&route, &field, true, NULL, 0));
    assert(route.points[0][1].x_mm == 300);
    PathPlan_Config second = field;
    second.start = (PathPlan_StartProfile_t){2, 2, 150, 2250, 0, 275, 2060, 0, 150, 2250, 0, 1};
    assert(Navigation_Build(&route, &second, true, NULL, 0));
    assert(route.points[7][route.count[7]-1].y_mm == 2250);
    assert(Navigation_Build(&route, &field, true, grid + 5, 1));
}

typedef struct {
    GripperPose arm;
    NavigationPose base, previous_base;
    PoseFusion fusion;
    float vx, vy, yaw_rate;
    bool use_fusion;
    uint32_t last_command;
    uint8_t raw[2][7], tray[3], process[3], buffer[3], layers[3];
    uint8_t holding;
    bool contact, placed;
    unsigned pickups, drops, waypoints;
    const char *fault;
} Model;

static bool fault_is(const Model *m, const char *name)
{
    return strcmp(m->fault, name) == 0;
}

static GripperPose geometry(MissionTransfer t)
{
    if (t.carrier) {
        const float x = -100.0f;
        const float y[] = {65.0f, -10.0f, -85.0f};
        const float reach = sqrtf(180.0f * 180.0f - 33.0f * 33.0f);
        const float dx = x - (140.0f + 116.0f - reach);
        const float dy = y[t.slot - 1] - 33.0f;
        const float along = sqrtf(dx * dx + dy * dy - 33.0f * 33.0f);
        const float yaw = (atan2f(dy, dx) - atan2f(along, 33.0f)) * 180.0f / 3.14159265358979323846f;
        return (GripperPose){yaw < -90.0f ? yaw + 360.0f : yaw, 208, along - reach - 15, 60};
    }
    if (t.station == VISION_RAW) return (GripperPose){-90, t.color == 5 ? 229 : 225, 18, 60};
    /* Optical height: 3 mm floor + 80 mm TCP offset + 47 mm hold offset.
     * Clearance at release and the new layer add 1 and 60 mm respectively.
     * External yaw/extension are fixture poses used to exercise the control path.
     */
    return (GripperPose){-90, 130 + (!t.pick) + 60 * (t.layer - 1u), 8 + 4 * t.slot, 60};
}

static uint8_t *cell(Model *model, MissionTransfer t)
{
    if (t.carrier) return &model->tray[t.slot-1u];
    if (t.station == VISION_RAW) return &model->raw[t.batch-1u][t.color];
    if (t.station == VISION_PROCESS) return &model->process[t.slot-1u];
    return &model->buffer[t.slot-1u];
}

static void apply_tool(Model *m)
{
    const GripperCommand *c = &mission.gripper.command;
    const MissionTransfer t = mission.transfer;
    if (!c->command_id || c->command_id == m->last_command) return;
    assert(!mission.drive);
    if (c->axes & GRIP_YAW) m->arm.yaw_deg = c->target.yaw_deg;
    if (c->axes & GRIP_SLIDE) m->arm.slide_mm = c->target.slide_mm;
    if (c->axes & GRIP_LIFT) {
        m->arm.lift_mm = c->target.lift_mm;
        if (mission.gripper.stage == GRIP_PROOF && m->contact && !fault_is(m, "slip")) {
            uint8_t *source = cell(m, t);
            assert(*source == t.color);
            m->holding = *source;
            *source = 0;
            ++m->pickups;
        }
    }
    if (c->axes & GRIP_JAW) {
        if (c->close_until_contact) {
            m->contact = *cell(m, t) == t.color && !fault_is(m, "no-contact");
            m->arm.gap_mm = m->contact ? 40.0f : 0.0f;
        } else {
            m->arm.gap_mm = c->target.gap_mm;
            if (m->holding) {
                uint8_t *dest = cell(m, t);
                assert(!t.pick && m->holding == t.color);
                if (t.station != VISION_BUFFER || t.carrier) assert(!*dest);
                else {
                    assert(t.layer == m->layers[t.slot - 1u] + 1u);
                    assert(t.layer == 1u || *dest == t.color);
                    m->layers[t.slot - 1u] = t.layer;
                }
                *dest = m->holding;
                m->holding = 0u;
                m->placed = !fault_is(m, "no-placement");
                ++m->drops;
            }
            m->contact = false;
        }
    }
    m->last_command = c->command_id;
}

/* Planar host plant: chassis servo follows the current waypoint and IMU samples its motion. */
static void fused_motion(Model *m, uint32_t now, MissionFeedback *f)
{
    const float dt = .025f, degrees = 57.2957795131f;
    const NavigationPose t = mission.base_target;
    const float dx = (t.x_mm - m->base.x_mm) * .001f;
    const float dy = (t.y_mm - m->base.y_mm) * .001f;
    const float scale = fminf(2.8f, .28f / fmaxf(.001f, hypotf(dx, dy)));
    const float vx = mission.drive ? scale * dx : 0.f;
    const float vy = mission.drive ? scale * dy : 0.f;
    const float ax = fmaxf(-2.f, fminf(2.f, (vx - m->vx) / dt));
    const float ay = fmaxf(-2.f, fminf(2.f, (vy - m->vy) / dt));
    const float yaw = remainderf(t.yaw_deg - m->base.yaw_deg, 360.f) / degrees;
    m->yaw_rate = mission.drive ? fmaxf(-1.5f, fminf(1.5f, 3.f * yaw)) : 0.f;
    const float midpoint = m->base.yaw_deg / degrees + .5f * dt * m->yaw_rate;
    m->previous_base = m->base;
    m->base.x_mm += 1000.f * dt * (m->vx + .5f * ax * dt);
    m->base.y_mm += 1000.f * dt * (m->vy + .5f * ay * dt);
    m->base.yaw_deg = remainderf(m->base.yaw_deg + dt * m->yaw_rate * degrees, 360.f);
    m->vx += ax * dt;
    m->vy += ay * dt;
    f->base_stopped = hypotf(m->vx, m->vy) < .008f && fabsf(m->yaw_rate) < .017f;
    const PoseImuSample imu = {now, cosf(midpoint)*ax + sinf(midpoint)*ay + .004f,
        -sinf(midpoint)*ax + cosf(midpoint)*ay - .003f, m->yaw_rate + .001f, f->base_stopped};
    (void)PoseFusion_Predict(&m->fusion, &imu);
    if (vision.diagnostics.peer_alive)
        (void)PoseFusion_FieldFix(&m->fusion, &vision.diagnostics.field_pose, 36u, now);
    PoseState estimate;
    f->base_valid = vision.diagnostics.peer_alive && PoseFusion_Get(&m->fusion, now, &estimate);
    if (f->base_valid) {
        f->base = (NavigationPose){1000.f * estimate.x_m, 1000.f * estimate.y_m,
                                   degrees * estimate.yaw_rad};
        f->base_sample_ms = estimate.ms;
    }
    f->gripper.base_stopped = f->base_stopped;
    if (mission.state == MISSION_IDLE && f->enabled && f->base_valid && f->base_stopped &&
        Navigation_At(&f->base, &route.initial))
        assert(Mission_Start(&mission, &route, &tool, now));
}

static void step(Model *m, uint32_t now)
{
    const uint8_t old_stage = mission.stage;
    const uint8_t old_waypoint = mission.waypoint;
    if (!m->use_fusion && mission.drive && !fault_is(m, "stalled")) {
        const NavigationPose t = mission.base_target;
        const float distance = hypotf(t.x_mm - m->base.x_mm, t.y_mm - m->base.y_mm);
        float yaw_error = remainderf(t.yaw_deg - m->base.yaw_deg, 360.0f);
        if (distance <= 25.0f) {m->base.x_mm = t.x_mm; m->base.y_mm = t.y_mm;}
        else {
            m->base.x_mm += 25.0f * (t.x_mm - m->base.x_mm) / distance;
            m->base.y_mm += 25.0f * (t.y_mm - m->base.y_mm) / distance;
        }
        m->base.yaw_deg += fminf(12.0f, fmaxf(-12.0f, yaw_error));
    }
    apply_tool(m);
    const MissionTransfer t = mission.transfer;
    const VisionObservation v = vision.diagnostics.observation;
    const bool at_base = Navigation_At(&m->base, &mission.base_target);
    MissionFeedback f = {
        .enabled = !fault_is(m, "link-loss") || t.id < 2u,
        .base = m->base, .base_valid = true, .base_sample_ms = now,
        .base_stopped = !mission.drive || at_base,
        .tool_clear_for_drive = m->arm.lift_mm == tool.travel_mm && m->arm.slide_mm == tool.stow_slide_mm,
        .target_id = t.id, .target_frame_id = v.frame_id, .alignment_frame_id = v.frame_id,
        .target_camera_id = v.camera_id, .alignment_camera_id = v.camera_id,
        .gripper = {.sample_ms = now, .applied_command = m->last_command, .checked_transfer = t.id,
                    .actual = m->arm, .valid = true, .stopped = true,
                    .base_stopped = !mission.drive, .contact = m->contact,
                    .holding = m->holding != 0u, .aligned = !fault_is(m, "misaligned"),
                    .placement_confirmed = m->placed}
    };
    if (m->use_fusion) fused_motion(m, now, &f);
    if (t.id) f.target = geometry(t);
    if (fault_is(m, "stale-projection")) f.target_frame_id = v.frame_id - 1u;
    if (fault_is(m, "stale-feedback") && mission.gripper.stage == GRIP_CLAMP) f.gripper.sample_ms -= 151u;
    if (fault_is(m, "limit") && mission.gripper.stage == GRIP_LOWER) f.gripper.limit_fault = true;
    if (t.id > 0 && mission.state == MISSION_TARGET) m->placed = false;
    Mission_Tick(&mission, &f, &vision.diagnostics, now);
    if (mission.stage == old_stage && mission.waypoint > old_waypoint) ++m->waypoints;
    VisionLink_SelectScan(&vision, mission.scan);
}

static void state(const Model *m)
{
    printf("%d %d %d %u %lu %d %u %u %u %u %u %u %u %u %u %u %u %u\n",
           (int)mission.state, (int)mission.fault, (int)mission.gripper.fault,
           (unsigned)mission.stage, (unsigned long)mission.transfer.id,
           mission.gripper.may_hold, m->pickups, m->drops, m->waypoints,
           mission.cargo[0], mission.cargo[1], mission.cargo[2],
           mission.buffer[0], mission.buffer[1], mission.buffer[2],
           mission.buffer_layers[0], mission.buffer_layers[1], mission.buffer_layers[2]);
}

int main(int argc, char **argv)
{
    radar_fixture();
    if (argc == 2 && !strcmp(argv[1], "radar")) return 0;
    Model model = {.base = route.initial, .arm = {-90, 400, 35, 60},
                   .fault = argc == 2 ? argv[1] : ""};
    for (uint8_t batch = 0; batch < 2; ++batch) {
        for (uint8_t color = 1; color <= 6; ++color) model.raw[batch][color] = color;
    }
    model.use_fusion = !strncmp(model.fault, "fusion", 6);
    if (model.use_fusion) {
        model.previous_base = model.base;
        PoseFusion_Reset(&model.fusion, 0, model.base.x_mm * .001f, model.base.y_mm * .001f,
                         model.base.yaw_deg * .0174532925199f);
        mission.scan = (VisionScan){VISION_IDLE, VISION_ANY_STATION, 0u};
    } else {
        assert(Mission_Start(&mission, &route, &tool, 0));
    }
    VisionLink_Init(&vision);
    VisionLink_SelectScan(&vision, mission.scan);
    char line[1024];
    while (fgets(line, sizeof(line), stdin)) {
        const uint32_t now = (uint32_t)strtoul(line + 2, NULL, 10);
        if (line[0] == 'R') {
            const char *hex = strchr(line + 2, ' ');
            assert(hex);
            while (*++hex && *hex != '\n') {
                const char digits[] = {hex[0], hex[1], '\0'};
                const uint8_t byte = (uint8_t)strtoul(digits, NULL, 16);
                VisionLink_Feed(&vision, &byte, 1, now);
                ++hex;
            }
            puts("ok");
        } else if (line[0] == 'T') {
            VisionControl c;
            if (VisionLink_PrepareControl(&vision, now, &c)) {
                VisionLink_ControlStarted(&vision, &c, now);
                fwrite(c.data, 1, c.size, stdout);
            } else puts("-");
        } else if (line[0] == 'S') {
            step(&model, now);
            state(&model);
        } else if (line[0] == 'P') {
            printf("%.5f %.5f %.5f %lu\n", model.previous_base.x_mm, model.previous_base.y_mm,
                   model.previous_base.yaw_deg, (unsigned long)model.fusion.accepted);
        } else if (line[0] == 'D') state(&model);
        else return 2;
        fflush(stdout);
    }
    return ferror(stdin) ? 1 : 0;
}
