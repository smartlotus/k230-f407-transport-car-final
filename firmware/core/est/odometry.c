#include "odometry.h"

void Odom_Reset(Odometry *odom)
{
    *odom = (Odometry){0};
}

bool Odom_Delta(Odometry *odom, const MecanumConfig *wheels, const int32_t pulses[4],
                int32_t max_step_pulses, BodyDelta *out)
{
    int32_t delta[4];
    bool usable = odom->have_previous;
    *out = (BodyDelta){0};
    for (unsigned i = 0u; i < 4u; ++i) {
        /* Unsigned subtraction keeps the difference right across a counter wrap. */
        delta[i] = (int32_t)((uint32_t)pulses[i] - (uint32_t)odom->previous[i]);
        if (delta[i] > max_step_pulses || delta[i] < -max_step_pulses) usable = false;
        odom->previous[i] = pulses[i];
    }
    if (odom->have_previous && !usable) ++odom->jumps;
    odom->have_previous = true;
    if (usable) Mecanum_Forward(wheels, delta, out);
    return usable;
}
