#include "Radar.h"
#include <string.h>

/* Radar protocol v6 client. Contract: docs/contracts/radar-v6.md.
 * Frame envelope, COBS and counters count exactly like the original client's
 * link_decoder_feed() / decode_message() (firmware/tests/c/radar_ref). */

static uint16_t read16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static int16_t read16s(const uint8_t *p)
{
    return (int16_t)read16(p);
}

static uint32_t read32(const uint8_t *p)
{
    return (uint32_t)read16(p) | ((uint32_t)read16(p + 2) << 16);
}

static void write16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t crc16(const uint8_t *p, size_t bytes)
{
    uint16_t crc = 0xffffu;
    while (bytes--) {
        crc ^= (uint16_t)*p++ << 8;
        for (unsigned i = 0; i < 8u; ++i) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
        }
    }
    return crc;
}

/* ------------------------------------------------------------------ codec */
size_t Radar_Encode(uint8_t version, uint8_t node, uint8_t type, uint16_t sequence,
                    const uint8_t *payload, uint16_t bytes, uint8_t *wire,
                    size_t capacity)
{
    if (!wire || bytes > RADAR_V6_MAX_PAYLOAD || node > RADAR_V6_MAX_NODE ||
        (bytes && !payload)) {
        return 0;
    }
    uint8_t raw[RADAR_V6_MAX_RAW] = {'L', 'R', version, node, type};
    write16(raw + 5, sequence);
    write16(raw + 7, bytes);
    if (bytes) memcpy(raw + 9, payload, bytes);
    const size_t raw_len = 9u + bytes;
    write16(raw + raw_len, crc16(raw, raw_len));
    const size_t frame_len = raw_len + 2u;

    /* Encoded size: every byte emits one output byte, plus one extra code byte
     * per 254-byte run closure and the trailing delimiter. */
    size_t extra = 0u;
    uint8_t run = 1u;
    for (size_t i = 0; i < frame_len; ++i) {
        if (raw[i] == 0u) {
            run = 1u;
        } else if (++run == 0xffu) {
            ++extra;
            run = 1u;
        }
    }
    if (capacity < frame_len + extra + 2u) return 0;

    size_t pos = 1u, code_at = 0u;
    uint8_t code = 1u;
    wire[0] = 0u;
    for (size_t i = 0; i < frame_len; ++i) {
        if (raw[i] == 0u) {
            wire[code_at] = code;
            code_at = pos++;
            wire[code_at] = 0u;
            code = 1u;
        } else {
            wire[pos++] = raw[i];
            if (++code == 0xffu) {
                wire[code_at] = code;
                code_at = pos++;
                wire[code_at] = 0u;
                code = 1u;
            }
        }
    }
    wire[code_at] = code;
    wire[pos++] = 0u;
    return pos;
}

bool Radar_Decode(const uint8_t *block, size_t length, uint8_t *raw, size_t capacity,
                  RadarFrame *out)
{
    size_t in = 0u, o = 0u;
    while (in < length) {
        const uint8_t code = block[in++];
        const size_t count = (size_t)code - 1u;
        if (!code || count > length - in || count > capacity - o) return false;
        memcpy(raw + o, block + in, count);
        o += count;
        in += count;
        if (code != 0xffu && in < length) {
            if (o >= capacity) return false;
            raw[o++] = 0u;
        }
    }
    if (o < 11u || raw[0] != 'L' || raw[1] != 'R' || raw[2] != RADAR_V6_VERSION ||
        raw[3] > RADAR_V6_MAX_NODE) {
        return false;
    }
    const uint16_t bytes = read16(raw + 7);
    if (bytes > RADAR_V6_MAX_PAYLOAD || o != 11u + bytes) return false;
    if (crc16(raw, 9u + bytes) != read16(raw + 9u + bytes)) return false;
    if (out) {
        out->node = raw[3];
        out->type = raw[4];
        out->sequence = read16(raw + 5);
        out->bytes = bytes;
        out->payload = raw + 9;
    }
    return true;
}

/* ------------------------------------------------------------------ state */
static bool connected(const RadarStartup *link)
{
    return link->state >= RADAR_SELECT && link->state <= RADAR_READY;
}

static uint8_t transaction_command(const RadarStartup *link)
{
    switch (link->state) {
    case RADAR_SELECT: return RADAR_CMD_SELECT_ZONE;
    case RADAR_READ: return RADAR_CMD_GET_PERSISTED_STATE;
    default: return RADAR_CMD_SINGLE_MEASURE;
    }
}

static bool transaction_done(const RadarStartup *link)
{
    if (link->state == RADAR_SCAN) return link->event && link->locked;
    return link->event;
}

static void record(RadarStartup *link, uint8_t kind, uint8_t code, uint16_t detail)
{
    link->error_kind = kind;
    link->error_code = code;
    link->error_detail = detail;
    link->error_state = (uint8_t)link->state;
}

static void fail(RadarStartup *link, uint8_t kind, uint8_t code, uint16_t detail,
                 uint32_t now)
{
    record(link, kind, code, detail);
    ++link->failures;
    if (kind == RADAR_ERR_LINK_LOST) ++link->link_drops;
    link->state = RADAR_FAULT;
    link->retry_ms = now;
    link->pending = 0u;
    link->sent = link->ack = link->event = link->locked = false;
    link->overflow_retries = 0u;
}

static void advance(RadarStartup *link, RadarState next)
{
    link->state = next;
    link->pending = 0u;
    link->sent = link->ack = link->event = link->locked = link->lock_overflow = false;
}

static void connect_hello(RadarStartup *link, uint32_t now)
{
    /* Heartbeat and probe periods start at the moment of connecting. */
    link->heartbeat_ms = link->probe_ms = now;
    advance(link, link->hello.zone == link->profile.zone ? RADAR_READ : RADAR_SELECT);
}

static bool valid_hello(const RadarFrame *f)
{
    return f->bytes == 13u;
}

static bool valid_status(const RadarFrame *f)
{
    const uint8_t *p = f->payload;
    return f->bytes == 5u && p[2] <= 1u && p[4] <= 1u;
}

static bool valid_grids(const uint8_t *ids, uint8_t count)
{
    if (count > NAVIGATION_MAX_GRIDS) return false;
    for (uint8_t i = 0u; i < count; ++i) {
        if (ids[i] > 24u) return false;
    }
    return true;
}

static bool valid_grid_event(const RadarFrame *f)
{
    const uint8_t *p = f->payload;
    return f->bytes >= 5u && p[4] <= NAVIGATION_MAX_GRIDS && f->bytes == 5u + p[4] &&
           valid_grids(p + 5, p[4]);
}

static bool valid_persisted(const RadarFrame *f)
{
    const uint8_t *p = f->payload;
    /* Structure always checked. The stored grid ids are the device's own scan
     * result only while grid_valid is set: an invalid record carries stale or
     * unwritten bytes there, which are sanity-checked before accepting. */
    return f->bytes >= 33u && p[10] <= NAVIGATION_MAX_GRIDS &&
           f->bytes == 33u + p[10] && (p[9] != 0u || valid_grids(p + 33, p[10]));
}

static void complete(RadarStartup *link, uint32_t now)
{
    if (link->state == RADAR_SELECT && link->ack && link->event) {
        advance(link, RADAR_READ);
    } else if (link->state == RADAR_READ && link->ack && link->event) {
        advance(link, RADAR_SCAN);
    } else if (link->state == RADAR_SCAN && link->ack && link->event && link->locked) {
        if (!link->lock_overflow || link->overflow_retries >= RADAR_OVERFLOW_RETRIES) {
            /* Accept the staged result (overflowed after the retry budget too). */
            link->grid_count = link->new_count;
            memcpy(link->grids, link->new_grids, link->new_count);
            link->scan_sequence = link->new_sequence;
            link->scan_ms = now;
            ++link->scans;
            link->scan_overflow = link->lock_overflow;
            link->overflow_retries = 0u;
            advance(link, RADAR_READY);
        } else {
            record(link, RADAR_ERR_OVERFLOW, 0u, RADAR_CMD_SINGLE_MEASURE);
            ++link->overflow_retries;
            link->sent = link->ack = link->event = link->locked =
                link->lock_overflow = false;
        }
    }
}

static void receive(RadarStartup *link, const RadarFrame *f, uint32_t now)
{
    const uint8_t *p = f->payload;
    const uint16_t n = f->bytes;
    link->last_rx_ms = now;
    switch (f->type) {
    case RADAR_EVT_HELLO:
        if (!valid_hello(f)) break;
        if (p[2] != RADAR_V6_VERSION) {
            if (link->state == RADAR_HELLO) record(link, RADAR_ERR_PROTOCOL, p[2], 0u);
            break;
        }
        if (p[3] > 2u) break;   /* zone outside the field: not a valid hello */
        link->hello.valid = true;
        link->hello.firmware_major = p[0];
        link->hello.firmware_minor = p[1];
        link->hello.zone = p[3];
        link->hello.pose.x_mm = read16s(p + 4);
        link->hello.pose.y_mm = read16s(p + 6);
        link->hello.pose.heading_q6 = read16(p + 8);
        link->hello.running = p[10] != 0u;
        link->hello.max_scan_points = read16(p + 11);
        if (link->state == RADAR_HELLO) {
            /* `event` = valid hello awaiting connect. On the cycle that left FAULT
             * (marked by `connected`) the connect happens in the next Prepare so the
             * HELLO state stays observable for one control period. */
            link->event = true;
            if (!link->connected) connect_hello(link, now);
        } else if (link->state == RADAR_SELECT) {
            if (p[3] == link->profile.zone) link->event = true;
        } else if (link->state >= RADAR_READ && link->state <= RADAR_READY) {
            if (p[3] != link->profile.zone) fail(link, RADAR_ERR_ZONE, p[3], 0u, now);
        }
        break;
    case RADAR_EVT_ACK:
        if (n != 2u) break;
        if (link->state >= RADAR_SELECT && link->state <= RADAR_SCAN && link->sent &&
            p[0] == transaction_command(link)) {
            if (p[1]) {
                fail(link, RADAR_ERR_DEVICE, p[1], transaction_command(link), now);
            } else {
                link->ack = true;
                link->ack_ms = now;
            }
        }
        break;
    case RADAR_EVT_STATUS:
        if (!valid_status(f)) break;
        if (link->state == RADAR_SCAN && link->sent && p[0] == RADAR_STATUS_LOCKED) {
            link->locked = true;
            link->lock_overflow = p[4] != 0u;
        }
        break;
    case RADAR_EVT_OBSTACLE_GRID:
        if (link->state == RADAR_SCAN && link->sent) {
            if (!valid_grid_event(f)) {
                fail(link, RADAR_ERR_BAD_EVENT, RADAR_EVT_OBSTACLE_GRID, 0u, now);
            } else {
                link->new_count = p[4];
                memcpy(link->new_grids, p + 5, p[4]);
                link->new_sequence = read32(p);
                link->event = true;
            }
        }
        break;
    case RADAR_EVT_PERSISTED_STATE:
        if (link->state == RADAR_READ && link->sent) {
            if (!valid_persisted(f)) {
                fail(link, RADAR_ERR_BAD_EVENT, RADAR_EVT_PERSISTED_STATE, 0u, now);
            } else {
                link->persisted.valid = true;
                link->persisted.storage_version = read16(p);
                link->persisted.record_sequence = read32(p + 2);
                link->persisted.source_zone = p[6];
                link->persisted.grid_valid = p[9] != 0u;
                link->persisted.grid_count = p[10];
                link->persisted.zone1.x_mm = read16s(p + 11);
                link->persisted.zone1.y_mm = read16s(p + 13);
                link->persisted.zone1.heading_q6 = read16(p + 15);
                link->persisted.zone2.x_mm = read16s(p + 18);
                link->persisted.zone2.y_mm = read16s(p + 20);
                link->persisted.zone2.heading_q6 = read16(p + 22);
                link->event = true;
            }
        }
        break;
    case RADAR_EVT_ERROR:
        if (n != 3u) break;
        if (link->state >= RADAR_SELECT && link->state <= RADAR_SCAN && link->sent) {
            fail(link, RADAR_ERR_DEVICE, p[0], read16(p + 1), now);
        } else if (link->state == RADAR_READY) {
            if (p[0] == RADAR_ERROR_NEED_ZONE) {
                fail(link, RADAR_ERR_ZONE, RADAR_ERROR_NEED_ZONE, read16(p + 1), now);
            } else {
                record(link, RADAR_ERR_DEVICE, p[0], read16(p + 1));
            }
        }
        break;
    default:
        break;
    }
    complete(link, now);
}

/* ------------------------------------------------------------------- API */
bool Radar_Begin(RadarStartup *link, const RadarProfile *profile, uint32_t now)
{
    memset(link, 0, sizeof(*link));
    if (!profile || !profile->confirmed || !profile->node ||
        profile->node > RADAR_V6_MAX_NODE ||
        (profile->zone != 1u && profile->zone != 2u)) {
        return false;
    }
    link->profile = *profile;
    link->state = RADAR_HELLO;
    link->next_sequence = 1u;
    link->last_rx_ms = now;
    return true;
}

static size_t encode_offer(RadarStartup *link, uint8_t type, uint8_t *wire,
                           size_t capacity)
{
    const uint8_t *payload = NULL;
    uint16_t bytes = 0u;
    if (type == RADAR_CMD_SELECT_ZONE) {
        payload = &link->profile.zone;
        bytes = 1u;
    }
    return Radar_Encode(RADAR_V6_VERSION, link->profile.node, type,
                        link->next_sequence, payload, bytes, wire, capacity);
}

size_t Radar_Prepare(RadarStartup *link, uint32_t now, uint8_t *wire, size_t capacity)
{
    if (link->parked || link->state == RADAR_DISABLED) return 0;
    /* `connected` marks the single cycle in which FAULT handed over to HELLO. */
    link->connected = false;
    /* Time-outs first. */
    if (link->state == RADAR_FAULT) {
        if (now - link->retry_ms < RADAR_RETRY_MS) return 0;
        link->state = RADAR_HELLO;
        link->sent = false;
        link->connected = true;
    }
    /* A hello stored while HELLO was fresh connects now (one cycle late). */
    if (link->state == RADAR_HELLO && link->event) connect_hello(link, now);
    if (connected(link) && now - link->last_rx_ms >= RADAR_LINK_TIMEOUT_MS) {
        fail(link, RADAR_ERR_LINK_LOST, 0u, 0u, now);
        return 0;
    }
    if (link->state >= RADAR_SELECT && link->state <= RADAR_SCAN && link->sent) {
        const uint8_t command = transaction_command(link);
        if (!link->ack && now - link->tx_ms >= RADAR_ACK_TIMEOUT_MS) {
            fail(link, RADAR_ERR_TIMEOUT, 0u, command, now);
            return 0;
        }
        if (link->ack && !transaction_done(link) &&
            now - link->ack_ms >= RADAR_OPERATION_TIMEOUT_MS) {
            fail(link, RADAR_ERR_TIMEOUT, 0u, command, now);
            return 0;
        }
    }
    /* Idempotent re-offer of the last frame until the port confirms it. */
    if (link->pending) return encode_offer(link, link->pending, wire, capacity);

    uint8_t type = 0u;
    if (link->state == RADAR_HELLO) {
        if (!link->sent || now - link->hello_ms >= RADAR_HELLO_RETRY_MS) {
            type = RADAR_CMD_HELLO;
        }
    } else {
        /* Priority: transaction command, probe, heartbeat. */
        if (link->state >= RADAR_SELECT && link->state <= RADAR_SCAN && !link->sent) {
            type = transaction_command(link);
        } else if (now - link->probe_ms >= RADAR_HELLO_PROBE_MS) {
            type = RADAR_CMD_HELLO;
        } else if (now - link->heartbeat_ms >= RADAR_HEARTBEAT_MS) {
            type = RADAR_CMD_HEARTBEAT;
        }
    }
    if (!type) return 0;
    const size_t n = encode_offer(link, type, wire, capacity);
    if (n) link->pending = type;
    return n;
}

void Radar_Sent(RadarStartup *link, uint32_t now)
{
    if (!link->pending) return;
    const uint8_t sent_type = link->pending;
    link->pending = 0u;
    if (++link->next_sequence == 0u) link->next_sequence = 1u;
    if (sent_type == RADAR_CMD_HELLO) {
        if (link->state == RADAR_HELLO) {
            link->sent = true;
            link->hello_ms = now;
        } else {
            link->probe_ms = now;
        }
    } else if (sent_type == RADAR_CMD_HEARTBEAT) {
        link->heartbeat_ms = now;
    } else {
        /* Transaction command accepted by the port: its time-out starts now. */
        link->sent = true;
        link->tx_ms = now;
    }
}

void Radar_Feed(RadarStartup *link, uint8_t byte, uint32_t now)
{
    if (link->parked || link->state == RADAR_DISABLED) return;
    if (byte == 0u) {
        if (link->discarding) {
            link->discarding = false;
        } else if (link->received) {
            uint8_t raw[RADAR_V6_MAX_RAW];
            RadarFrame frame;
            if (Radar_Decode(link->encoded, link->received, raw, sizeof(raw), &frame)) {
                ++link->accepted;
                if (frame.node == link->profile.node) receive(link, &frame, now);
            } else {
                ++link->rejected;
            }
        }
        link->received = 0u;
    } else if (!link->discarding) {
        if (link->received < sizeof(link->encoded)) {
            link->encoded[link->received++] = byte;
        } else {
            ++link->rejected;
            link->received = 0u;
            link->discarding = true;
        }
    }
}

bool Radar_Rescan(RadarStartup *link, uint32_t now)
{
    (void)now;
    if (link->parked || link->state != RADAR_READY) return false;
    advance(link, RADAR_SCAN);
    return true;
}

void Radar_Park(RadarStartup *link)
{
    link->parked = true;
    link->pending = 0u;
}
