#include "supervisor.h"
#include <string.h>

void Supervisor_Step(const SupervisorInputs *in, SupervisorLimits *out)
{
    memset(out, 0, sizeof(*out));
    if (!in || !in->config_valid) {
        out->reason = SUP_CONFIG;
        return;
    }
    if (!in->started) {
        out->reason = SUP_NOT_STARTED;
        return;
    }
    if (in->estop) {
        out->reason = SUP_ESTOP;
        out->motors_off = true;
        return;
    }
    if (!in->radar_ready || !in->route_ready) {
        out->reason = SUP_ROUTE;
        return;
    }
    if (in->loc == LOC_INIT || in->loc == LOC_LOST) {
        out->reason = SUP_POSE;
        return;
    }
    if (!in->arm_valid) {
        out->reason = SUP_ARM;
        return;
    }
    if (in->mission_fault) {
        out->reason = SUP_MISSION;
        return;
    }
    out->reason = SUP_OK;
    out->motion_allowed = true;
    out->speed_limit_mm_s = in->loc == LOC_DEGRADED ? in->degraded_mm_s : in->cruise_mm_s;
}
