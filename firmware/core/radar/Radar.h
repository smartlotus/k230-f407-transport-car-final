#ifndef TRANSPORT_RADAR_H
#define TRANSPORT_RADAR_H

#include "Navigation.h"
#include <stddef.h>

/* Radar protocol v6 client. Contract: docs/contracts/radar-v6.md.
 * Constants mirror docs/hardware/radar/original/radar_v6.h (LINK_* names). */
#define RADAR_V6_VERSION 6u
#define RADAR_V6_MAX_NODE 254u
#define RADAR_V6_MAX_PAYLOAD 224u
#define RADAR_V6_MAX_RAW (9u + RADAR_V6_MAX_PAYLOAD + 2u)
#define RADAR_V6_MAX_ENCODED (RADAR_V6_MAX_RAW + RADAR_V6_MAX_RAW / 254u + 2u)

#define RADAR_CMD_HELLO 0x01u
#define RADAR_CMD_HEARTBEAT 0x02u
#define RADAR_CMD_SELECT_ZONE 0x05u
#define RADAR_CMD_SINGLE_MEASURE 0x08u
#define RADAR_CMD_GET_PERSISTED_STATE 0x13u
#define RADAR_EVT_HELLO 0x81u
#define RADAR_EVT_ACK 0x82u
#define RADAR_EVT_STATUS 0x83u
#define RADAR_EVT_ERROR 0x8Au
#define RADAR_EVT_OBSTACLE_GRID 0x8Du
#define RADAR_EVT_PERSISTED_STATE 0x8Eu

#define RADAR_STATUS_LOCKED 4u        /* EVT_STATUS status byte that ends a 14-turn scan */
#define RADAR_ERROR_NEED_ZONE 10u     /* EVT_ERROR code: no working zone selected */

/* Timing, same values as the original client (CLIENT_*_MS). */
#define RADAR_HELLO_RETRY_MS 200u
#define RADAR_HELLO_PROBE_MS 2000u
#define RADAR_HEARTBEAT_MS 500u
#define RADAR_ACK_TIMEOUT_MS 1500u
#define RADAR_OPERATION_TIMEOUT_MS 8000u
#define RADAR_LINK_TIMEOUT_MS 5000u
#define RADAR_RETRY_MS 500u           /* back-off in RADAR_FAULT before a new handshake */
#define RADAR_OVERFLOW_RETRIES 2u     /* rescans after an overflowed scan before accepting one */

typedef struct {
    bool confirmed;       /* false: the client never starts */
    uint8_t node, zone;   /* node 1..254; zone 1 or 2 */
} RadarProfile;

/* Values are part of the telemetry S frame; do not renumber. */
typedef enum {
    RADAR_DISABLED,   /* not begun */
    RADAR_HELLO,      /* not connected: CMD_HELLO every RADAR_HELLO_RETRY_MS */
    RADAR_SELECT,     /* CMD_SELECT_ZONE in flight */
    RADAR_READ,       /* CMD_GET_PERSISTED_STATE in flight */
    RADAR_SCAN,       /* CMD_SINGLE_MEASURE (grid scan) in flight */
    RADAR_READY,      /* connected, zone confirmed, at least one grid result held */
    RADAR_FAULT       /* last attempt failed; back-off, then RADAR_HELLO again */
} RadarState;

typedef enum {
    RADAR_ERR_NONE,
    RADAR_ERR_DEVICE,     /* EVT_ACK with a nonzero result, or EVT_ERROR */
    RADAR_ERR_TIMEOUT,    /* no ACK in time, or no final event in time */
    RADAR_ERR_BAD_EVENT,  /* awaited event with an illegal length or field */
    RADAR_ERR_LINK_LOST,  /* RADAR_LINK_TIMEOUT_MS without a valid frame from the node */
    RADAR_ERR_ZONE,       /* EVT_HELLO reports another session zone than the confirmed one */
    RADAR_ERR_OVERFLOW,   /* scan ended with the overflow flag; rescanned or accepted */
    RADAR_ERR_PROTOCOL    /* EVT_HELLO with another protocol version */
} RadarErrorKind;

typedef struct {
    int16_t x_mm, y_mm;     /* radar frame, not the navigation frame */
    uint16_t heading_q6;    /* degrees x 64 */
} RadarPose;

typedef struct {
    bool valid;
    uint8_t firmware_major, firmware_minor;
    uint8_t zone;           /* session zone reported by the device; 0 = none */
    RadarPose pose;
    bool running;
    uint16_t max_scan_points;
} RadarHello;

typedef struct {
    bool valid;
    uint16_t storage_version;
    uint32_t record_sequence;
    uint8_t source_zone;
    bool grid_valid;
    uint8_t grid_count;
    RadarPose zone1, zone2;
} RadarPersisted;

typedef struct {
    uint8_t node, type;
    uint16_t sequence, bytes;
    const uint8_t *payload;   /* points into the caller's raw buffer */
} RadarFrame;

typedef struct {
    RadarProfile profile;
    RadarState state;

    /* Result of the last accepted grid scan. Kept through later failures and rescans. */
    uint8_t grid_count, grids[NAVIGATION_MAX_GRIDS];
    uint32_t scan_sequence;   /* device sequence of that scan */
    uint32_t scan_ms;         /* local time it was accepted */
    uint16_t scans;           /* accepted scans since Radar_Begin; 0 = no grid yet */
    bool scan_overflow;       /* that scan carried the device overflow flag */

    /* Diagnostics. */
    RadarHello hello;         /* last valid EVT_HELLO from the node */
    RadarPersisted persisted; /* last valid EVT_PERSISTED_STATE */
    uint8_t error_kind;       /* RadarErrorKind of the last recorded error */
    uint8_t error_code;       /* ACK result, EVT_ERROR code, bad event type or protocol byte */
    uint16_t error_detail;    /* command id or EVT_ERROR detail */
    uint8_t error_state;      /* RadarState when it was recorded */
    uint16_t failures;        /* attempts that ended in RADAR_FAULT */
    uint16_t link_drops;      /* of those, link time-outs */
    uint32_t accepted;        /* frames that passed CRC and layout, any node */
    uint32_t rejected;        /* malformed or over-long frames */

    /* Private. */
    bool parked, connected, sent, ack, event, locked, lock_overflow, discarding;
    uint8_t pending;          /* frame kind offered by the last Radar_Prepare; 0 = none */
    uint8_t overflow_retries;
    uint8_t new_count, new_grids[NAVIGATION_MAX_GRIDS];
    uint32_t new_sequence;
    uint16_t next_sequence, received;
    uint32_t tx_ms, ack_ms, hello_ms, heartbeat_ms, probe_ms, last_rx_ms, retry_ms;
    uint8_t encoded[RADAR_V6_MAX_ENCODED];
} RadarStartup;

/* Starts the handshake. False (state RADAR_DISABLED) for an unconfirmed profile, a node
 * outside 1..254 or a zone other than 1 or 2. */
bool Radar_Begin(RadarStartup *link, const RadarProfile *profile, uint32_t now);
/* Runs the time-outs, then returns the frame to write now (0 = nothing). Call every
 * control cycle. Until Radar_Sent confirms the write it keeps offering the same frame. */
size_t Radar_Prepare(RadarStartup *link, uint32_t now, uint8_t *wire, size_t capacity);
/* The port accepted the bytes of the last nonzero Radar_Prepare. */
void Radar_Sent(RadarStartup *link, uint32_t now);
void Radar_Feed(RadarStartup *link, uint8_t byte, uint32_t now);
/* RADAR_READY -> a new grid scan. False in any other state or when parked. The previous
 * grid stays readable until `scans` changes. */
bool Radar_Rescan(RadarStartup *link, uint32_t now);
/* Stops all traffic for good (until Radar_Begin). State and results are kept; received
 * bytes are ignored. The original firmware stops polling the radar the same way once the
 * route is planned. */
void Radar_Park(RadarStartup *link);

/* Wire codec. Radar_Encode returns the frame length including the 0x00 delimiter, or 0
 * (payload over RADAR_V6_MAX_PAYLOAD, node over RADAR_V6_MAX_NODE, buffer too small). */
size_t Radar_Encode(uint8_t version, uint8_t node, uint8_t type, uint16_t sequence,
                    const uint8_t *payload, uint16_t bytes, uint8_t *wire, size_t capacity);
/* One COBS block without its delimiter -> validated v6 frame. `raw` is scratch of at
 * least RADAR_V6_MAX_RAW bytes. Same acceptance as decode_message() in radar_v6.c. */
bool Radar_Decode(const uint8_t *block, size_t length, uint8_t *raw, size_t capacity,
                  RadarFrame *out);

#endif
