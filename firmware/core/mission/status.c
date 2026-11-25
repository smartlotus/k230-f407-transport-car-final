#include "status.h"

static uint8_t picks, places;

static const char *const selfcheck_names[] = {
    "", "CONFIG", "ESTOP", "WHEEL", "IMU", "BIAS",
    "ROUTE", "VISION", "ARM", "TOOL"
};

const char *SelfCheck_Name(unsigned code)
{
    return code < sizeof(selfcheck_names) / sizeof(selfcheck_names[0])
               ? selfcheck_names[code]
               : "";
}

void StatusCounters_Reset(void)
{
    picks = 0u;
    places = 0u;
}

void StatusCounters_TransferDone(const MissionTransfer *t)
{
    if (t->pick) return;    /* taking material off a station never counts */
    if (t->carrier) {
        if (picks < 12u) ++picks;   /* field material loaded into the carrier */
    } else if (places < 12u && places < picks) {
        ++places;                   /* carrier material placed on the field */
    }
}

uint8_t StatusCounters_Picks(void)
{
    return picks;
}

uint8_t StatusCounters_Places(void)
{
    return places;
}
