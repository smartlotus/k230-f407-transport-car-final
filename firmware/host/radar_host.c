/* firmware/core/radar/Radar.c behind an in-memory port; shared by the radar tests and the bench tools. */
#include "Radar.h"
#include <string.h>

static RadarStartup link;
static uint8_t tx[16384];
static size_t tx_len;
static int refuse_writes;

int Core_Begin(uint8_t node, uint8_t zone, int confirmed, uint32_t now)
{
    const RadarProfile profile = {.confirmed = confirmed != 0, .node = node, .zone = zone};
    tx_len = 0u;
    refuse_writes = 0;
    return Radar_Begin(&link, &profile, now) ? 1 : 0;
}

/* One control cycle of the car: prepare, write, confirm. Returns the frame length the
 * client offered (also when the port refused it). */
size_t Core_Step(uint32_t now)
{
    uint8_t wire[280];
    const size_t n = Radar_Prepare(&link, now, wire, sizeof(wire));
    if (n && !refuse_writes && tx_len + n <= sizeof(tx)) {
        memcpy(tx + tx_len, wire, n);
        tx_len += n;
        Radar_Sent(&link, now);
    }
    return n;
}

size_t Core_Prepare(uint32_t now, uint8_t *out, size_t capacity)
{
    return Radar_Prepare(&link, now, out, capacity);
}

void Core_Feed(const uint8_t *data, size_t size, uint32_t now)
{
    for (size_t i = 0; i < size; ++i) Radar_Feed(&link, data[i], now);
}

size_t Core_Take(uint8_t *out, size_t capacity)
{
    const size_t n = tx_len < capacity ? tx_len : capacity;
    memcpy(out, tx, n);
    memmove(tx, tx + n, tx_len - n);
    tx_len -= n;
    return n;
}

int Core_Rescan(uint32_t now) { return Radar_Rescan(&link, now) ? 1 : 0; }
void Core_Park(void) { Radar_Park(&link); }
void Core_RefuseWrites(int on) { refuse_writes = on; }
void Core_SetNextSequence(uint16_t value) { link.next_sequence = value; }

int Core_State(void) { return (int)link.state; }
unsigned Core_Scans(void) { return link.scans; }
unsigned Core_GridCount(void) { return link.grid_count; }
void Core_Grids(uint8_t *out) { memcpy(out, link.grids, NAVIGATION_MAX_GRIDS); }
uint32_t Core_ScanSequence(void) { return link.scan_sequence; }
uint32_t Core_ScanMs(void) { return link.scan_ms; }
int Core_ScanOverflow(void) { return link.scan_overflow ? 1 : 0; }
unsigned Core_Failures(void) { return link.failures; }
unsigned Core_LinkDrops(void) { return link.link_drops; }
uint32_t Core_Accepted(void) { return link.accepted; }
uint32_t Core_Rejected(void) { return link.rejected; }
/* out: kind, code, detail, state */
void Core_Error(unsigned *out)
{
    out[0] = link.error_kind;
    out[1] = link.error_code;
    out[2] = link.error_detail;
    out[3] = link.error_state;
}
/* out: valid, fw major, fw minor, zone, x, y, heading_q6, running, max points */
void Core_Hello(int *out)
{
    out[0] = link.hello.valid;
    out[1] = link.hello.firmware_major;
    out[2] = link.hello.firmware_minor;
    out[3] = link.hello.zone;
    out[4] = link.hello.pose.x_mm;
    out[5] = link.hello.pose.y_mm;
    out[6] = link.hello.pose.heading_q6;
    out[7] = link.hello.running;
    out[8] = link.hello.max_scan_points;
}
/* out: valid, storage version, record sequence, source zone, grid valid, grid count,
 * zone-1 x, y, heading_q6, zone-2 x, y, heading_q6 */
void Core_Persisted(long *out)
{
    out[0] = link.persisted.valid;
    out[1] = link.persisted.storage_version;
    out[2] = (long)link.persisted.record_sequence;
    out[3] = link.persisted.source_zone;
    out[4] = link.persisted.grid_valid;
    out[5] = link.persisted.grid_count;
    out[6] = link.persisted.zone1.x_mm;
    out[7] = link.persisted.zone1.y_mm;
    out[8] = link.persisted.zone1.heading_q6;
    out[9] = link.persisted.zone2.x_mm;
    out[10] = link.persisted.zone2.y_mm;
    out[11] = link.persisted.zone2.heading_q6;
}

size_t Core_Encode(uint8_t version, uint8_t node, uint8_t type, uint16_t sequence,
                   const uint8_t *payload, uint16_t bytes, uint8_t *wire, size_t capacity)
{
    return Radar_Encode(version, node, type, sequence, bytes ? payload : NULL, bytes, wire,
                        capacity);
}

/* out: node, type, sequence, payload bytes. Returns 1 for a valid frame. */
int Core_Decode(const uint8_t *block, size_t length, unsigned *out, uint8_t *payload)
{
    uint8_t raw[RADAR_V6_MAX_RAW];
    RadarFrame frame;
    if (!Radar_Decode(block, length, raw, sizeof(raw), &frame)) return 0;
    out[0] = frame.node;
    out[1] = frame.type;
    out[2] = frame.sequence;
    out[3] = frame.bytes;
    if (frame.bytes) memcpy(payload, frame.payload, frame.bytes);
    return 1;
}
