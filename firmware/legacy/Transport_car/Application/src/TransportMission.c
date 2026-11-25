#include "TransportMission.h"
#include <math.h>

#define STATION_TTL_MS 175u
#define BASE_TTL_MS 150u
#define WAYPOINT_TIMEOUT_MS 20000u
#define TARGET_TIMEOUT_MS 12000u

static void enter(TransportMission *m, MissionState next, uint32_t now)
{
    m->state = next;
    m->since_ms = now;
    m->drive = next == MISSION_DRIVE;
}

bool Mission_Start(TransportMission *m, const NavigationRoute *route,
                   const GripperLimits *limits, uint32_t now)
{
    *m = (TransportMission){.scan = {VISION_IDLE}};
    if (!route || route->failed_stage != UINT8_MAX || (route->zone != 1u && route->zone != 2u)) {
        return false;
    }
    for (unsigned stage = 0u; stage < PP_MAX_STAGES; ++stage) {
        if (!route->count[stage] || route->count[stage] > NAVIGATION_MAX_WAYPOINTS) return false;
    }
    if (!Gripper_Init(&m->gripper, limits)) return false;
    m->route = route;
    m->base_target = route->points[0][0];
    enter(m, MISSION_DRIVE, now);
    return true;
}

void Mission_Stop(TransportMission *m, MissionFault fault)
{
    if (m->state == MISSION_FAULT) return;
    m->fault = fault;
    m->state = MISSION_FAULT;
    m->drive = false;
    m->scan = (VisionScan){VISION_IDLE, VISION_ANY_STATION, 0u};
    if (m->gripper.stage != GRIP_FAULT && (m->gripper.may_hold ||
        (m->gripper.stage != GRIP_IDLE && m->gripper.stage != GRIP_DONE))) {
        Gripper_Stop(&m->gripper, GRIP_INTERLOCK);
    }
}

static void next_stage(TransportMission *m, uint32_t now)
{
    ++m->stage;
    m->waypoint = 0u;
    m->operation = 0u;
    m->base_target = m->route->points[m->stage][0];
    m->scan = (VisionScan){VISION_IDLE, VISION_ANY_STATION, 0u};
    enter(m, MISSION_DRIVE, now);
}

static bool fresh_vision(const TransportMission *m, const VisionDiagnostics *v, uint32_t now)
{
    return v && v->peer_alive && v->mode_confirmed && v->observation.valid &&
           v->observation.ok && v->observation.stable && !v->observation.simulated &&
           v->observation.mode == m->scan.mode && v->observation.station == m->scan.station &&
           v->observation.target_id == m->scan.target_id &&
           now - v->observation.received_ms <= STATION_TTL_MS &&
           now - v->observation.received_ms <= now - m->since_ms;
}

static uint8_t buffer_slot(const TransportMission *m, uint8_t color)
{
    for (unsigned i = 0u; i < 3u; ++i) {
        if (m->batch_colors[0][i] == color) return m->process_slots[0][i];
    }
    return 0u;
}

static void select_transfer(TransportMission *m, uint32_t now)
{
    const uint8_t station = (m->stage - 1u) % 3u;
    const uint8_t batch = (m->stage - 1u) / 3u;
    const uint8_t index = (m->operation % 6u) / 2u;
    const bool pick = m->operation % 2u == 0u;
    const bool loading = station == 0u || (station == 1u && m->operation >= 6u);
    const bool carrier = pick != loading;
    const uint8_t color = m->batch_colors[batch][index];
    const uint8_t slot = carrier ? index + 1u : (station == 0u ? 0u :
                         (station == 1u ? m->process_slots[batch][index] : buffer_slot(m, color)));
    const VisionStation at = (VisionStation)(VISION_RAW + station);
    m->transfer = (MissionTransfer){m->transfer.id + 1u, at, batch + 1u, color, slot,
                                    station == 2u && !carrier ? batch + 1u : 1u, pick, carrier};
    const uint8_t *cargo = m->cargo;
    bool inventory_ok = carrier ? (pick ? cargo[slot - 1u] == color : !cargo[slot - 1u]) : true;
    if (!carrier && station == 1u) {
        inventory_ok = pick ? m->process[slot - 1u] == color : !m->process[slot - 1u];
    } else if (!carrier && station == 2u) {
        inventory_ok = m->buffer_layers[slot - 1u] == batch &&
                       (!batch || m->buffer[slot - 1u] == color);
    }
    if (!inventory_ok) {
        Mission_Stop(m, MISSION_INVENTORY);
        return;
    }
    if (carrier) m->scan = (VisionScan){VISION_IDLE, VISION_ANY_STATION, 0u};
    else if (at == VISION_RAW) m->scan = (VisionScan){VISION_COLOR, at, color};
    else if (pick) m->scan = (VisionScan){VISION_COLOR, at, color};
    else if (m->transfer.layer == 2u) m->scan = (VisionScan){VISION_TOP, at, color};
    else m->scan = (VisionScan){VISION_RING, at, slot};
    enter(m, MISSION_TARGET, now);
}

static void finish_transfer(TransportMission *m, uint32_t now)
{
    const MissionTransfer *t = &m->transfer;
    if (t->carrier) {
        m->cargo[t->slot - 1u] = t->pick ? 0u : t->color;
    } else if (t->station == VISION_PROCESS) {
        m->process[t->slot - 1u] = t->pick ? 0u : t->color;
    } else if (t->station == VISION_BUFFER) {
        m->buffer[t->slot - 1u] = t->color;
        m->buffer_layers[t->slot - 1u] = t->layer;
    }
    const unsigned count = t->station == VISION_PROCESS ? 12u : 6u;
    if (++m->operation == count) next_stage(m, now);
    else select_transfer(m, now);
}

static void drive_tick(TransportMission *m, const MissionFeedback *f, uint32_t now)
{
    if (!f->tool_clear_for_drive || m->gripper.may_hold) {
        Mission_Stop(m, MISSION_TOOL);
        return;
    }
    if (now - m->since_ms >= WAYPOINT_TIMEOUT_MS) {
        Mission_Stop(m, MISSION_TIMEOUT);
        return;
    }
    if (!f->base_stopped || !Navigation_At(&f->base, &m->base_target)) return;
    if (++m->waypoint < m->route->count[m->stage]) {
        m->base_target = m->route->points[m->stage][m->waypoint];
        m->since_ms = now;
        return;
    }
    if (m->stage == 0u) {
        m->scan = (VisionScan){VISION_QR, VISION_ANY_STATION, 0u};
        enter(m, MISSION_QR, now);
    } else if (m->stage == PP_MAX_STAGES - 1u) {
        enter(m, MISSION_DONE, now);
    } else {
        select_transfer(m, now);
    }
}

static void parse_qr(TransportMission *m, const char *code, uint32_t now)
{
    if (!VisionLink_TaskCodeValid(code)) return;
    for (unsigned batch = 0u; batch < 2u; ++batch) {
        for (unsigned i = 0u; i < 3u; ++i) {
            m->batch_colors[batch][i] = (uint8_t)(code[8u * batch + i] - '0');
            m->process_slots[batch][i] = (uint8_t)(code[8u * batch + 4u + i] - '0');
        }
    }
    next_stage(m, now);
}

void Mission_Tick(TransportMission *m, const MissionFeedback *f,
                  const VisionDiagnostics *v, uint32_t now)
{
    if (m->state == MISSION_IDLE || m->state == MISSION_DONE || m->state == MISSION_FAULT) return;
    if (!f || !f->enabled) {
        Mission_Stop(m, MISSION_LINK);
        return;
    }
    if (!f->base_valid || now - f->base_sample_ms > BASE_TTL_MS ||
        !isfinite(f->base.x_mm) || !isfinite(f->base.y_mm) || !isfinite(f->base.yaw_deg) ||
        (m->state != MISSION_DRIVE && (!f->base_stopped ||
                                      !Navigation_At(&f->base, &m->base_target)))) {
        Mission_Stop(m, MISSION_POSE);
        return;
    }
    switch (m->state) {
    case MISSION_DRIVE:
        drive_tick(m, f, now);
        break;
    case MISSION_QR:
    case MISSION_TARGET:
        if (now - m->since_ms >= TARGET_TIMEOUT_MS) {
            Mission_Stop(m, MISSION_TIMEOUT);
        } else if (m->state == MISSION_QR) {
            if (fresh_vision(m, v, now)) parse_qr(m, v->observation.task_code, now);
        } else if (f->target_id == m->transfer.id &&
                   (m->transfer.carrier || (fresh_vision(m, v, now) && v->observation.has_pixels &&
                    f->target_frame_id == v->observation.frame_id &&
                    f->target_camera_id == v->observation.camera_id))) {
            if (Gripper_Begin(&m->gripper, m->transfer.pick, !m->transfer.carrier,
                              &f->target, m->transfer.id, now)) enter(m, MISSION_GRIP, now);
            else Mission_Stop(m, MISSION_TOOL);
        }
        break;
    case MISSION_GRIP: {
        GripperFeedback gripper = f->gripper;
        if (!m->transfer.carrier) {
            gripper.aligned = gripper.aligned && fresh_vision(m, v, now) && v->observation.has_pixels &&
                              f->alignment_frame_id == v->observation.frame_id &&
                              f->alignment_camera_id == v->observation.camera_id;
        }
        Gripper_Tick(&m->gripper, &gripper, now);
        if (m->gripper.stage == GRIP_FAULT) Mission_Stop(m, MISSION_TOOL);
        else if (m->gripper.stage == GRIP_DONE) finish_transfer(m, now);
        break;
    }
    default:
        break;
    }
}
