#include "Radar.h"
#include <string.h>

#define STARTUP_TIMEOUT_MS 20000u
#define RESPONSE_TIMEOUT_MS 8000u
#define HEARTBEAT_MS 500u
#define LINK_TIMEOUT_MS 5000u
#define MAX_PAYLOAD 250u
#define OVERHEAD 11u

static uint16_t read16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static void write16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

/* CRC-16/CCITT-FALSE and COBS envelope follow radar_v6.c. */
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

size_t Radar_Encode(uint8_t version, uint8_t node, uint8_t type, uint16_t sequence,
                    const uint8_t *payload, uint16_t bytes, uint8_t *wire, size_t capacity)
{
    if (!wire || bytes > MAX_PAYLOAD || (bytes && !payload) || capacity < 3u) return 0;
    uint8_t raw[MAX_PAYLOAD + OVERHEAD] = {'L', 'R', version, node, type};
    write16(raw + 5, sequence);
    write16(raw + 7, bytes);
    if (bytes) memcpy(raw + 9, payload, bytes);
    write16(raw + 9u + bytes, crc16(raw, 9u + bytes));

    size_t pos = 1u;
    size_t code_pos = 0u;
    uint8_t code = 1u;
    for (size_t i = 0; i < (size_t)bytes + OVERHEAD; ++i) {
        if (pos + 1u >= capacity) return 0;
        if (raw[i] == 0u) {
            wire[code_pos] = code;
            code_pos = pos++;
            code = 1u;
        } else {
            wire[pos++] = raw[i];
            if (++code == 255u) {
                if (pos + 1u >= capacity) return 0;
                wire[code_pos] = code;
                code_pos = pos++;
                code = 1u;
            }
        }
    }
    wire[code_pos] = code;
    wire[pos++] = 0;
    return pos;
}

static size_t decode(const uint8_t *input, size_t len, uint8_t *raw, size_t capacity)
{
    size_t in = 0u, out = 0u;
    while (in < len) {
        const uint8_t code = input[in++];
        const size_t count = (size_t)code - 1u;
        if (!code || count > len - in || count > capacity - out) return 0;
        memcpy(raw + out, input + in, count);
        out += count;
        in += count;
        if (code != 255u && in < len) {
            if (out == capacity) return 0;
            raw[out++] = 0u;
        }
    }
    return out;
}

static bool unique_ids(const uint8_t *ids, size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        for (size_t j = 0; j < i; ++j) {
            if (ids[i] == ids[j]) return false;
        }
    }
    return true;
}

bool Radar_Begin(RadarStartup *link, const RadarProfile *profile, uint32_t now)
{
    memset(link, 0, sizeof(*link));
    if (!profile || !profile->confirmed || profile->node < 1u || profile->node > 254u ||
        (profile->zone != 1u && profile->zone != 2u)) return false;
    const uint8_t commands[] = {profile->hello_cmd, profile->select_cmd, profile->read_cmd,
                                profile->scan_cmd, profile->heartbeat_cmd};
    const uint8_t events[] = {profile->hello_evt, profile->ack_evt, profile->saved_evt,
                              profile->grid_evt, profile->status_evt, profile->error_evt};
    if (!unique_ids(commands, sizeof(commands)) || !unique_ids(events, sizeof(events))) return false;
    link->profile = *profile;
    link->state = RADAR_HELLO;
    link->started_ms = now;
    link->last_rx_ms = now;
    link->next_sequence = 1u;
    return true;
}

static uint8_t command(const RadarStartup *link)
{
    switch (link->state) {
    case RADAR_HELLO: return link->profile.hello_cmd;
    case RADAR_SELECT: return link->profile.select_cmd;
    case RADAR_READ: return link->profile.read_cmd;
    case RADAR_SCAN: return link->profile.scan_cmd;
    default: return link->profile.heartbeat_cmd;
    }
}

size_t Radar_Prepare(RadarStartup *link, uint32_t now, uint8_t *wire, size_t capacity)
{
    if (link->state == RADAR_DISABLED || link->state == RADAR_FAULT) return 0;
    if ((link->state != RADAR_READY && now - link->started_ms >= STARTUP_TIMEOUT_MS) ||
        (link->state == RADAR_READY && now - link->last_rx_ms >= LINK_TIMEOUT_MS) ||
        (link->sent && link->state >= RADAR_SELECT && link->state <= RADAR_SCAN &&
         now - link->tx_ms >= RESPONSE_TIMEOUT_MS)) {
        Radar_TransportLoss(link);
        return 0;
    }
    if (link->state == RADAR_READY && now - link->heartbeat_ms < HEARTBEAT_MS) return 0;
    if (link->state == RADAR_HELLO && link->sent && now - link->tx_ms < 200u) return 0;
    if (link->state >= RADAR_SELECT && link->state <= RADAR_SCAN && link->sent) return 0;
    const uint8_t bytes = link->state == RADAR_SELECT ? 1u : 0u;
    return Radar_Encode(link->profile.version, link->profile.node, command(link),
                        link->next_sequence, &link->profile.zone, bytes, wire, capacity);
}

void Radar_Sent(RadarStartup *link, uint32_t now)
{
    if (++link->next_sequence == 0u) link->next_sequence = 1u;
    if (link->state == RADAR_READY) {
        link->heartbeat_ms = now;
    } else {
        link->sent = true;
        link->tx_ms = now;
    }
}

static void advance(RadarStartup *link, RadarState next)
{
    link->state = next;
    link->sent = false;
    link->ack = false;
    link->event = false;
    link->locked = false;
}

static bool valid_grids(const uint8_t *ids, uint8_t count)
{
    if (count > NAVIGATION_MAX_GRIDS) return false;
    for (uint8_t i = 0u; i < count; ++i) {
        if (ids[i] >= NAVIGATION_MAX_GRIDS) return false;
    }
    return true;
}

static void receive(RadarStartup *link, const uint8_t *raw, size_t len, uint32_t now)
{
    const RadarProfile *profile = &link->profile;
    const uint16_t bytes = len >= OVERHEAD ? read16(raw + 7) : 0u;
    if (len < OVERHEAD || raw[0] != 'L' || raw[1] != 'R' || raw[2] != profile->version ||
        len != OVERHEAD + bytes || crc16(raw, len - 2u) != read16(raw + len - 2u)) {
        ++link->rejected;
        return;
    }
    if (raw[3] != profile->node) return;
    const uint8_t type = raw[4];
    const uint8_t *p = raw + 9;
    if (type == profile->error_evt && bytes == 3u) {
        Radar_TransportLoss(link);
        return;
    }
    if (link->state == RADAR_READY) {
        if ((type == profile->status_evt && bytes == 5u && p[2] <= 1u && p[4] <= 1u) ||
            (type == profile->ack_evt && bytes == 2u && p[0] == profile->heartbeat_cmd && !p[1])) {
            link->last_rx_ms = now;
        }
        return;
    }
    if (!link->sent) return;
    if (type == profile->ack_evt && bytes == 2u && p[0] == command(link)) {
        if (p[1] != 0u) {
            Radar_TransportLoss(link);
            return;
        }
        link->ack = true;
    }
    if (type == profile->hello_evt && bytes == 13u && p[2] == profile->version && p[3] <= 2u) {
        if (link->state == RADAR_HELLO) {
            advance(link, p[3] == profile->zone ? RADAR_READ : RADAR_SELECT);
            return;
        }
        if (link->state == RADAR_SELECT) link->event = p[3] == profile->zone;
    }
    if (link->state == RADAR_READ && type == profile->saved_evt && bytes >= 33u &&
        bytes == 33u + p[10] && valid_grids(p + 33, p[10])) link->event = true;
    if (link->state == RADAR_SCAN) {
        if (type == profile->status_evt && bytes == 5u && p[2] <= 1u && p[4] <= 1u) {
            if (p[4]) {
                Radar_TransportLoss(link);
                return;
            }
            if (p[0] == 4u) link->locked = true;
        }
        if (type == profile->grid_evt) {
            if (bytes < 5u || bytes != 5u + p[4] || !valid_grids(p + 5, p[4])) {
                Radar_TransportLoss(link);
                return;
            }
            link->scan_sequence = (uint32_t)read16(p) | ((uint32_t)read16(p + 2) << 16);
            link->grid_count = p[4];
            memcpy(link->grids, p + 5, p[4]);
            link->event = true;
        }
    }
    if (link->ack && link->event) {
        if (link->state == RADAR_SELECT) advance(link, RADAR_READ);
        else if (link->state == RADAR_READ) advance(link, RADAR_SCAN);
        else if (link->state == RADAR_SCAN && link->locked) {
            link->last_rx_ms = now;
            link->heartbeat_ms = now;
            advance(link, RADAR_READY);
        }
    }
}

void Radar_Feed(RadarStartup *link, uint8_t byte, uint32_t now)
{
    if (link->state == RADAR_DISABLED || link->state == RADAR_FAULT) return;
    if (byte == 0u) {
        if (link->received && !link->discarding) {
            uint8_t raw[MAX_PAYLOAD + OVERHEAD];
            receive(link, raw, decode(link->encoded, link->received, raw, sizeof(raw)), now);
        }
        link->received = 0u;
        link->discarding = false;
    } else if (!link->discarding) {
        if (link->received < sizeof(link->encoded)) {
            link->encoded[link->received++] = byte;
        } else {
            ++link->rejected;
            link->discarding = true;
        }
    }
}

void Radar_TransportLoss(RadarStartup *link)
{
    if (link->state != RADAR_DISABLED) link->state = RADAR_FAULT;
    link->grid_count = 0u;
    link->received = 0u;
}
