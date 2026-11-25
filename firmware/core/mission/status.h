#ifndef MISSION_STATUS_H
#define MISSION_STATUS_H

#include <stdint.h>
#include "TransportMission.h"

/* READY self-check failure reasons in check order (M3-3). SELF_OK means every
 * check passed; drill mode stops after SELF_BIAS. */
enum {
    SELF_OK = 0,
    SELF_CONFIG, SELF_ESTOP, SELF_WHEEL, SELF_IMU, SELF_BIAS,
    SELF_ROUTE, SELF_VISION, SELF_ARM, SELF_TOOL
};

/* Display name for the M-frame fault field; "" when code is SELF_OK. */
const char *SelfCheck_Name(unsigned code);

/* Round counters (02 section 5.9): a completed "load into the carrier" transfer
 * counts one pick, a completed "place on the field" transfer counts one place.
 * Picks from a station and carrier unloads never count. Both cap at 12 and
 * places never exceeds picks. Reset when a new round starts; kept after a
 * fault so the display can show the partial result. */
void StatusCounters_Reset(void);
void StatusCounters_TransferDone(const MissionTransfer *transfer);
uint8_t StatusCounters_Picks(void);
uint8_t StatusCounters_Places(void);

#endif
