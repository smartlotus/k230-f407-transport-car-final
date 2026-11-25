#ifndef TRANSPORT_SUPERVISOR_H
#define TRANSPORT_SUPERVISOR_H

#include "localizer.h"
#include "Radar.h"
#include "vision_link.h"
#include <stdbool.h>
#include <stdint.h>

/* Pure function: gathers the safety conditions of one cycle and returns the speed limit.
 * It never touches ports or module state. */
typedef enum { SUP_OK, SUP_CONFIG, SUP_NOT_STARTED, SUP_ESTOP, SUP_ROUTE, SUP_POSE,
               SUP_ARM, SUP_MISSION } SupReason;

typedef struct {
    bool config_valid;
    bool started;                 /* the start key edge was accepted */
    bool estop;
    bool radar_ready;
    bool route_ready;
    LocState loc;
    bool arm_valid;               /* feedback valid and inside the tool envelope */
    bool mission_fault;
    float cruise_mm_s, degraded_mm_s;
} SupervisorInputs;

typedef struct {
    SupReason reason;
    bool motion_allowed;
    bool motors_off;              /* caller must call motors_enable(false) */
    float speed_limit_mm_s;
} SupervisorLimits;

void Supervisor_Step(const SupervisorInputs *in, SupervisorLimits *out);

#endif
