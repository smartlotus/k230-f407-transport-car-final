#ifndef TRANSPORT_RADAR_H
#define TRANSPORT_RADAR_H

#include "Navigation.h"
#include <stddef.h>

/* IDs and version must come from the peer firmware or a verified capture. */
typedef struct {
    bool confirmed;
    uint8_t version, node, zone;
    uint8_t hello_cmd, select_cmd, read_cmd, scan_cmd, heartbeat_cmd;
    uint8_t hello_evt, ack_evt, saved_evt, grid_evt, status_evt, error_evt;
} RadarProfile;

typedef enum {
    RADAR_DISABLED, RADAR_HELLO, RADAR_SELECT, RADAR_READ, RADAR_SCAN,
    RADAR_READY, RADAR_FAULT
} RadarState;

typedef struct {
    RadarProfile profile;
    RadarState state;
    uint32_t started_ms, tx_ms, heartbeat_ms, last_rx_ms, scan_sequence;
    uint16_t next_sequence, received;
    uint8_t grid_count, grids[NAVIGATION_MAX_GRIDS], encoded[266];
    bool sent, ack, event, locked, discarding;
    unsigned rejected;
} RadarStartup;

bool Radar_Begin(RadarStartup *link, const RadarProfile *profile, uint32_t now);
size_t Radar_Prepare(RadarStartup *link, uint32_t now, uint8_t *wire, size_t capacity);
void Radar_Sent(RadarStartup *link, uint32_t now);
void Radar_Feed(RadarStartup *link, uint8_t byte, uint32_t now);
void Radar_TransportLoss(RadarStartup *link);
/* Shared wire codec with the limits used by startup messages. */
size_t Radar_Encode(uint8_t version, uint8_t node, uint8_t type, uint16_t sequence,
                    const uint8_t *payload, uint16_t bytes, uint8_t *wire, size_t capacity);

#endif
