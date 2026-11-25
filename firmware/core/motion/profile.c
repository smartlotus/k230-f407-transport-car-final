#include "profile.h"
#include <math.h>

float Profile_Speed(float previous, float remaining, float cap, float accel,
                    float end_speed, float stop_k, float dt_s)
{
    if (!(cap > 0.0f)) return 0.0f; /* revoked authority stops immediately */
    if (remaining < 0.0f) remaining = 0.0f;
    float brake;
    if (end_speed == 0.0f && stop_k > 0.0f) {
        /* Linear+sqrt stop curve: finite gain stop_k near rem = 0, slope never
         * above what accel allows, C1-continuous at rem = accel/stop_k^2. */
        const float knee = accel / (stop_k * stop_k);
        if (remaining <= knee) {
            brake = stop_k * remaining;
        } else {
            const float arg = 2.0f * accel * remaining -
                              accel * accel / (stop_k * stop_k);
            brake = sqrtf(arg > 0.0f ? arg : 0.0f);
        }
    } else {
        brake = sqrtf(end_speed * end_speed + 2.0f * accel * remaining);
    }
    float speed = previous + accel * dt_s;
    if (brake < speed) speed = brake;
    const float step = remaining / dt_s;
    const float floor_speed = step > end_speed ? step : end_speed;
    if (floor_speed < speed) speed = floor_speed;
    /* A lowered cap is approached at accel; the brake distance always wins. */
    float cap_floor = previous - accel * dt_s;
    if (brake < cap_floor) cap_floor = brake;
    const float effective_cap = cap > cap_floor ? cap : cap_floor;
    if (effective_cap < speed) speed = effective_cap;
    return speed > 0.0f ? speed : 0.0f;
}
