#include "vision_link.h"
#include <float.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_TIMEOUT_MS 100u
#define REPLY_TIMEOUT_MS 500u
#define HELLO_INTERVAL_MS 200u
#define REFUSED_INTERVAL_MS 1000u
#define PING_INTERVAL_MS 1000u
#define STATUS_INTERVAL_MS 500u

static const char *const modes[] = {"QR", "COLOR", "RING", "DRIVE", "TOP", "IDLE"};
static const char *const stations[] = {"-", "RAW", "PROCESS", "BUFFER"};
static const char *const states[] = {"BOOT", "READY", "RUN", "RETURN", "DONE", "FAULT"};

bool VisionLink_ScanIsValid(VisionScan scan)
{
    if ((unsigned)scan.mode > VISION_IDLE || (unsigned)scan.station > VISION_BUFFER) return false;
    const unsigned max_target = scan.mode == VISION_RING ? 3u :
                                (scan.mode == VISION_COLOR || scan.mode == VISION_TOP ? 6u : 0u);
    return scan.target_id <= max_target;
}

void VisionLink_SelectScan(VisionLink *link, VisionScan scan)
{
    if (!VisionLink_ScanIsValid(scan)) return;
    if (link->scan.mode == scan.mode && link->scan.station == scan.station &&
        link->scan.target_id == scan.target_id) return;
    link->scan = scan;
    link->diagnostics.mode_confirmed = false;
    link->diagnostics.observation = (VisionObservation){0};
    link->features_pending = false;
    if (link->pending == VISION_SET_MODE) link->pending = VISION_NO_REQUEST;
}

void VisionLink_Init(VisionLink *link, uint32_t config_id)
{
    memset(link, 0, sizeof(*link));
    k230_init(&link->parser, FRAME_TIMEOUT_MS);
    link->config_id = config_id;
    link->next_sequence = 1u; /* Zero is reserved for the board's unsolicited heartbeat ACK. */
    link->session_allowed = true;
    link->status.zone = 1u;
}

void VisionLink_AllowSession(VisionLink *link, bool at_rest)
{
    link->session_allowed = at_rest;
}

void VisionLink_SetStatus(VisionLink *link, const VisionStatus *status)
{
    link->status = *status;
}

static void clear_peer(VisionLink *link)
{
    link->diagnostics.peer_alive = false;
    link->diagnostics.mode_confirmed = false;
    link->diagnostics.observation = (VisionObservation){0};
    link->features_pending = false;
    link->pending = VISION_NO_REQUEST;
    /* A restarted peer counts from zero again. */
    k230_reset_session(&link->parser);
}

void VisionLink_TransportLoss(VisionLink *link)
{
    ++link->diagnostics.discontinuities;
    clear_peer(link);
}

static void open_session(VisionLink *link)
{
    link->diagnostics.peer_alive = true;
    link->diagnostics.peer_fault = VISION_PEER_OK;
    link->diagnostics.mode_confirmed = false;
    link->have_camera_frame[0] = link->have_camera_frame[1] = false;
    link->have_feature_frame = false;
    link->sent_status_once = false;
    k230_reset_session(&link->parser);
}

static void receive_ack(VisionLink *link, const k230_frame *frame)
{
    if (link->pending == VISION_NO_REQUEST ||
        strtoul(frame->fields[2], NULL, 10) != link->pending_sequence) return;

    const VisionRequest request = link->pending;
    const char *status = frame->fields[3];
    link->pending = VISION_NO_REQUEST;
    if (request == VISION_HELLO) {
        if (strcmp(status, "ACK") == 0) open_session(link);
        else link->diagnostics.peer_fault =
            strcmp(frame->fields[4], "PROTO_MISMATCH") == 0 ? VISION_PEER_PROTOCOL :
            strcmp(frame->fields[4], "CONFIG_MISMATCH") == 0 ? VISION_PEER_CONFIG : VISION_PEER_REFUSED;
    } else if (request == VISION_PING && strcmp(status, "PONG") == 0) {
        link->diagnostics.peer_alive = true;
    } else if (request == VISION_SET_MODE && strcmp(status, "ACK") == 0) {
        link->diagnostics.mode_confirmed = true;
    } else {
        clear_peer(link);
    }
}

bool VisionLink_TaskCodeValid(const char *code)
{
    if (code == NULL || strlen(code) != 15u) return false;
    unsigned color_set = 0u;
    for (unsigned group = 0u; group < 4u; ++group) {
        unsigned seen = 0u;
        for (unsigned digit = 0u; digit < 3u; ++digit) {
            const int value = code[4u * group + digit] - '1';
            if (value < 0 || value > ((group & 1u) ? 2 : 5) || (seen & (1u << value))) return false;
            seen |= 1u << value;
        }
        if (group < 3u && code[4u * group + 3u] != '+') return false;
        if (group == 0u) color_set = seen;
        if (group == 2u && seen != color_set) return false;
    }
    return true;
}

static void receive_observation(VisionLink *link, const k230_frame *frame, uint32_t now_ms)
{
    const char *const *v = frame->fields;
    VisionObservation latest = {0};
    latest.received_ms = now_ms;
    latest.sequence = frame->seq;
    latest.frame_present = strcmp(v[5], "-") != 0;
    if (latest.frame_present) latest.frame_id = (uint32_t)strtoul(v[5], NULL, 10);
    latest.mode = link->scan.mode;
    latest.station = link->scan.station;
    latest.target_id = link->scan.target_id;
    latest.ok = strcmp(v[2], "OK") == 0;
    latest.simulated = v[16][0] == '1';
    latest.stable = v[15][0] == '1';
    const int camera = strcmp(v[4], "ARM") == 0 ? VISION_CAMERA_ARM : strcmp(v[4], "QR") == 0 ? VISION_CAMERA_QR : -1;
    latest.valid = link->diagnostics.mode_confirmed && latest.frame_present && !latest.simulated &&
                   camera >= 0 && strcmp(v[3], modes[link->scan.mode]) == 0 &&
                   (!link->scan.target_id || (v[7][0] == '0' + link->scan.target_id && v[7][1] == '\0')) &&
                   (!link->scan.station || strcmp(v[18], stations[link->scan.station]) == 0);
    if (latest.valid) {
        latest.camera_id = (uint8_t)camera;
        if (link->have_camera_frame[camera] && latest.frame_id <= link->last_camera_frame[camera]) return;
        link->have_camera_frame[camera] = true;
        link->last_camera_frame[camera] = latest.frame_id;
        if (latest.ok && latest.mode == VISION_QR && latest.stable && VisionLink_TaskCodeValid(v[23])) {
            memcpy(latest.task_code, v[23], 16u);
        }
        if (latest.ok && strcmp(v[8], "IMAGE_PX") == 0 && strcmp(v[9], "-") && strcmp(v[10], "-")) {
            const double u = strtod(v[9], NULL);
            const double v_px = strtod(v[10], NULL);
            if (u >= 0.0 && u <= FLT_MAX && v_px >= 0.0 && v_px <= FLT_MAX) {
                latest.has_pixels = true;
                latest.u_px = (float)u;
                latest.v_px = (float)v_px;
            }
        }
    }
    link->diagnostics.observation = latest;
}

static void receive_features(VisionLink *link, const k230_frame *frame, uint32_t now_ms)
{
    const char *const *v = frame->fields;
    if (!link->diagnostics.mode_confirmed || link->scan.mode != VISION_DRIVE) return;
    const uint32_t frame_id = (uint32_t)strtoul(v[2], NULL, 10);
    if (link->have_feature_frame && frame_id <= link->last_feature_frame) return;
    link->have_feature_frame = true;
    link->last_feature_frame = frame_id;
    VisionFeatures *f = &link->features;
    *f = (VisionFeatures){.received_ms = now_ms, .frame_id = frame_id,
                          .age_ms = (uint16_t)strtoul(v[4], NULL, 10),
                          .point_count = (uint8_t)strtoul(v[5], NULL, 10),
                          .edge_count = (uint8_t)strtoul(v[6], NULL, 10)};
    unsigned at = 7u;
    for (unsigned i = 0u; i < f->point_count; ++i, at += 4u) {
        f->points[i] = (VisionPoint){.kind = (uint8_t)strtoul(v[at], NULL, 10),
            .u = (uint16_t)strtoul(v[at + 1u], NULL, 10), .v = (uint16_t)strtoul(v[at + 2u], NULL, 10),
            .score = (uint8_t)strtoul(v[at + 3u], NULL, 10)};
    }
    for (unsigned i = 0u; i < f->edge_count; ++i, at += 6u) {
        f->edges[i] = (VisionEdge){.kind = (uint8_t)strtoul(v[at], NULL, 10),
            .u1 = (uint16_t)strtoul(v[at + 1u], NULL, 10), .v1 = (uint16_t)strtoul(v[at + 2u], NULL, 10),
            .u2 = (uint16_t)strtoul(v[at + 3u], NULL, 10), .v2 = (uint16_t)strtoul(v[at + 4u], NULL, 10),
            .score = (uint8_t)strtoul(v[at + 5u], NULL, 10)};
    }
    link->features_pending = true;
    link->diagnostics.features_seen = true;
    link->diagnostics.features_ms = now_ms;
    ++link->diagnostics.feature_frames;
}

bool VisionLink_TakeFeatures(VisionLink *link, VisionFeatures *out)
{
    if (!link->features_pending) return false;
    link->features_pending = false;
    *out = link->features;
    return true;
}

void VisionLink_Feed(VisionLink *link, const uint8_t *data, size_t size, uint32_t now_ms)
{
    for (size_t i = 0; i < size; ++i) {
        if (!k230_feed(&link->parser, data[i], now_ms)) continue;
        const k230_frame *frame = &link->parser.frame;
        ++link->diagnostics.accepted_frames;
        if (frame->type == 'A') receive_ack(link, frame);
        else if (!link->diagnostics.peer_alive) continue;
        else if (frame->type == 'V') receive_observation(link, frame, now_ms);
        else if (frame->type == 'K') receive_features(link, frame, now_ms);
    }
    link->diagnostics.rejected_frames = link->parser.rejected;
}

static bool finish(VisionControl *out, int body)
{
    const size_t size = k230_finish((char *)out->data, sizeof(out->data), body);
    out->size = (uint16_t)size;
    return size != 0u;
}

static bool same_status(const VisionStatus *a, const VisionStatus *b)
{
    return a->round_id == b->round_id && a->state == b->state && a->zone == b->zone &&
           a->picks == b->picks && a->places == b->places && a->elapsed_ds / 10u == b->elapsed_ds / 10u &&
           strcmp(a->task, b->task) == 0 && strcmp(a->fault, b->fault) == 0;
}

static bool prepare_status(VisionLink *link, uint32_t now_ms, VisionControl *out)
{
    const VisionStatus *s = &link->status;
    if (!link->diagnostics.peer_alive || (unsigned)s->state > STATUS_FAULT || (s->zone != 1u && s->zone != 2u) ||
        s->places > s->picks || s->picks > 12u) return false;
    if (link->sent_status_once && same_status(s, &link->sent_status) &&
        now_ms - link->status_sent_ms < STATUS_INTERVAL_MS) return false;
    out->kind = VISION_SEND_STATUS;
    out->sequence = link->next_sequence;
    return finish(out, snprintf((char *)out->data, sizeof(out->data), "$M,%u,%u,%s,%u,%s,%u,%u,%u,%s",
        (unsigned)out->sequence, (unsigned)s->round_id, states[s->state], (unsigned)s->zone,
        s->task[0] ? s->task : "-", (unsigned)s->picks, (unsigned)s->places, (unsigned)s->elapsed_ds,
        s->fault[0] ? s->fault : "-"));
}

bool VisionLink_PrepareControl(VisionLink *link, uint32_t now_ms, VisionControl *out)
{
    k230_expire(&link->parser, now_ms);
    link->diagnostics.rejected_frames = link->parser.rejected;
    if (link->diagnostics.observation.valid &&
        now_ms - link->diagnostics.observation.received_ms > VISION_OBSERVATION_TTL_MS) {
        link->diagnostics.observation = (VisionObservation){0};
    }
    const bool open = link->diagnostics.peer_alive;
    if (link->pending != VISION_NO_REQUEST && open) {
        if (now_ms - link->request_ms <= REPLY_TIMEOUT_MS) return prepare_status(link, now_ms, out);
        clear_peer(link);
        return false; /* Let the caller stop first; HELLO follows on a later call. */
    }
    out->sequence = link->next_sequence;
    if (!link->diagnostics.peer_alive) {
        const uint32_t interval = link->diagnostics.peer_fault == VISION_PEER_OK ? HELLO_INTERVAL_MS : REFUSED_INTERVAL_MS;
        if (!link->session_allowed || (link->sent_request && now_ms - link->request_ms < interval)) return false;
        out->kind = VISION_HELLO;
        return finish(out, snprintf((char *)out->data, sizeof(out->data), "$C,%u,HELLO,%u,%08lx,-",
            (unsigned)out->sequence, K230_PROTOCOL_VERSION, (unsigned long)link->config_id));
    }
    if (!link->diagnostics.mode_confirmed) {
        const char target[] = {link->scan.target_id ? (char)('0' + link->scan.target_id) : '-', '\0'};
        out->kind = VISION_SET_MODE;
        return finish(out, snprintf((char *)out->data, sizeof(out->data), "$C,%u,MODE,%s,%s,%s",
            (unsigned)out->sequence, modes[link->scan.mode], target, stations[link->scan.station]));
    }
    if (now_ms - link->request_ms >= PING_INTERVAL_MS) {
        out->kind = VISION_PING;
        return finish(out, snprintf((char *)out->data, sizeof(out->data), "$C,%u,PING,-,-,-", (unsigned)out->sequence));
    }
    return prepare_status(link, now_ms, out);
}

void VisionLink_ControlStarted(VisionLink *link, const VisionControl *control, uint32_t now_ms)
{
    link->next_sequence = link->next_sequence == UINT16_MAX ? 1u : (uint16_t)(link->next_sequence + 1u);
    if (control->kind == VISION_SEND_STATUS) {
        link->sent_status = link->status;
        link->status_sent_ms = now_ms;
        link->sent_status_once = true;
        return;
    }
    link->pending = control->kind;
    link->pending_sequence = control->sequence;
    link->request_ms = now_ms;
    link->sent_request = true;
}

bool VisionLink_DmaSpans(size_t capacity, size_t previous, size_t position,
                         size_t *first, size_t *count, size_t *wrapped)
{
    if (capacity == 0u || previous > capacity || position == 0u || position > capacity) return false;
    *first = previous;
    *count = position >= previous ? position - previous : capacity - previous;
    *wrapped = position >= previous ? 0u : position;
    return true;
}
