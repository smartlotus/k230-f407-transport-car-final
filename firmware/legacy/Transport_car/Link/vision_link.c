#include "vision_link.h"
#include <float.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_TIMEOUT_MS 100u
#define REPLY_TIMEOUT_MS 500u
#define PING_INTERVAL_MS 1000u

static const char *const modes[] = {"QR", "COLOR", "RING", "LANE", "TOP", "IDLE"};
static const char *const stations[] = {"-", "RAW", "PROCESS", "BUFFER"};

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
    if (link->pending == VISION_SET_MODE) link->pending = VISION_NO_REQUEST;
}

void VisionLink_Init(VisionLink *link)
{
    memset(link, 0, sizeof(*link));
    k230_init(&link->parser, FRAME_TIMEOUT_MS);
    link->next_sequence = 1u; /* Zero is reserved for the board's unsolicited heartbeat ACK. */
}

static void clear_peer(VisionLink *link)
{
    link->diagnostics.peer_alive = false;
    link->diagnostics.mode_confirmed = false;
    link->diagnostics.observation = (VisionObservation){0};
    link->diagnostics.field_pose.valid = false;
    link->pending = VISION_NO_REQUEST;
}

void VisionLink_TransportLoss(VisionLink *link)
{
    link->parser.length = 0u;
    ++link->diagnostics.discontinuities;
    clear_peer(link);
}

static void receive_ack(VisionLink *link, const k230_frame *frame)
{
    if (link->pending == VISION_NO_REQUEST ||
        strtoul(frame->fields[2], NULL, 10) != link->pending_sequence) return;

    const VisionRequest request = link->pending;
    link->pending = VISION_NO_REQUEST;
    if (request == VISION_PING && strcmp(frame->fields[3], "PONG") == 0) {
        link->diagnostics.peer_alive = true;
    } else if (request == VISION_SET_MODE && strcmp(frame->fields[3], "ACK") == 0) {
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
    const int camera = strlen(v[4]) == 4u && strncmp(v[4], "CSI", 3u) == 0 ? v[4][3] - '0' : -1;
    latest.valid = link->diagnostics.mode_confirmed && latest.frame_present && !latest.simulated &&
                   camera >= 0 && camera < 3 && strcmp(v[3], modes[link->scan.mode]) == 0 &&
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

void VisionLink_Feed(VisionLink *link, const uint8_t *data, size_t size, uint32_t now_ms)
{
    for (size_t i = 0; i < size; ++i) {
        if (!k230_feed(&link->parser, data[i], now_ms)) continue;
        const k230_frame *frame = &link->parser.frame;
        ++link->diagnostics.accepted_frames;
        if (frame->type == 'A') receive_ack(link, frame);
        else if (frame->type == 'V') receive_observation(link, frame, now_ms);
        else if (frame->type == 'L' && link->diagnostics.peer_alive) {
            const char *const *v = frame->fields;
            link->diagnostics.field_pose = (VisionFieldPose){
                .valid = true, .received_ms = now_ms, .frame_id = (uint32_t)strtoul(v[2], NULL, 10),
                .profile_id = (uint16_t)strtoul(v[3], NULL, 10),
                .x_mm = (int32_t)strtol(v[4], NULL, 10), .y_mm = (int32_t)strtol(v[5], NULL, 10),
                .yaw_mdeg = (int32_t)strtol(v[6], NULL, 10),
                .sigma_mm = (uint16_t)strtoul(v[7], NULL, 10),
                .sigma_mdeg = (uint16_t)strtoul(v[8], NULL, 10), .age_ms = (uint16_t)strtoul(v[9], NULL, 10)
            };
        }
        else if (frame->type == 'S') ++link->diagnostics.material_frames;
    }
    link->diagnostics.rejected_frames = link->parser.rejected;
}

static bool format_tail(VisionControl *out, int body)
{
    if (body < 1 || (size_t)body + 5u > sizeof(out->data)) return false;
    uint8_t checksum = 0u;
    for (int i = 1; i < body; ++i) checksum ^= out->data[i];
    const int tail = snprintf((char *)out->data + body, sizeof(out->data) - (size_t)body,
                              "*%02X\n", (unsigned)checksum);
    if (tail != 4) return false;
    out->size = (uint16_t)(body + tail);
    return true;
}

bool VisionLink_PrepareControl(VisionLink *link, uint32_t now_ms, VisionControl *out)
{
    k230_expire(&link->parser, now_ms);
    link->diagnostics.rejected_frames = link->parser.rejected;
    if (link->diagnostics.observation.valid &&
        now_ms - link->diagnostics.observation.received_ms > VISION_OBSERVATION_TTL_MS) {
        link->diagnostics.observation = (VisionObservation){0};
    }
    if (link->pending != VISION_NO_REQUEST) {
        if (now_ms - link->request_ms <= REPLY_TIMEOUT_MS) return false;
        clear_peer(link);
    }
    if (link->next_sequence > UINT16_MAX) return false;

    const bool request_mode = link->diagnostics.peer_alive && !link->diagnostics.mode_confirmed;
    if (!request_mode && link->sent_request && now_ms - link->request_ms < PING_INTERVAL_MS) return false;
    out->kind = request_mode ? VISION_SET_MODE : VISION_PING;
    out->sequence = (uint16_t)link->next_sequence;
    const char target[] = {link->scan.target_id ? (char)('0' + link->scan.target_id) : '-', '\0'};
    const int body = request_mode ?
        snprintf((char *)out->data, sizeof(out->data), "$C,%u,MODE,%s,%s,%s", (unsigned)out->sequence,
                 modes[link->scan.mode], target, stations[link->scan.station]) :
        snprintf((char *)out->data, sizeof(out->data), "$C,%u,PING,-,-,-", (unsigned)out->sequence);
    return format_tail(out, body);
}

bool VisionLink_PreparePrior(VisionLink *link, const VisionPrior *prior, uint32_t now_ms, VisionControl *out)
{
    const uint32_t age = now_ms - prior->sample_ms;
    if (!link->diagnostics.peer_alive || link->next_sequence > UINT16_MAX || !prior->profile_id ||
        age > 120u || (link->sent_prior && now_ms - link->prior_sent_ms < 90u) ||
        prior->x_mm < -4000 || prior->x_mm > 4000 || prior->y_mm < -4000 || prior->y_mm > 4000 ||
        prior->yaw_mdeg < -180000 || prior->yaw_mdeg > 180000) return false;
    out->kind = VISION_SEND_PRIOR;
    out->sequence = (uint16_t)link->next_sequence;
    const int body = snprintf((char *)out->data, sizeof(out->data), "$P,%u,%u,%ld,%ld,%ld,%lu",
        (unsigned)out->sequence, (unsigned)prior->profile_id, (long)prior->x_mm,
        (long)prior->y_mm, (long)prior->yaw_mdeg, (unsigned long)age);
    return format_tail(out, body);
}

void VisionLink_ControlStarted(VisionLink *link, const VisionControl *control, uint32_t now_ms)
{
    ++link->next_sequence;
    if (control->kind == VISION_SEND_PRIOR) {
        link->sent_prior = true;
        link->prior_sent_ms = now_ms;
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
