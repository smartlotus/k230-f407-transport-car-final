#ifndef TRANSPORT_ODOMETRY_H
#define TRANSPORT_ODOMETRY_H

#include "mecanum.h"

/* Accumulated wheel pulses -> body displacement between consecutive samples. */
typedef struct {
    int32_t previous[4];
    bool have_previous;
    uint32_t jumps; /* Samples discarded because one wheel moved implausibly far. */
} Odometry;

void Odom_Reset(Odometry *odom);
/* Returns false for the first sample and for a discarded jump; out is zero then. */
bool Odom_Delta(Odometry *odom, const MecanumConfig *wheels, const int32_t pulses[4],
                int32_t max_step_pulses, BodyDelta *out);

#endif
