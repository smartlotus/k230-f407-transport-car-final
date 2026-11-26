#ifndef TRANSPORT_MECANUM_H
#define TRANSPORT_MECANUM_H

#include <stdbool.h>
#include <stdint.h>

/* Wheel order: front-left, front-right, rear-left, rear-right.
 * Body frame B: +X right, +Y front, yaw rate counter-clockwise positive (seen from above). */
typedef struct {
    float radius_mm;
    float half_span_mm;     /* (track + wheelbase) / 2 between wheel centres */
    float pulses_per_rev;
    int8_t sign[4];         /* +1 when a positive motor command rolls the wheel forward, else -1 */
    float lateral_scale;    /* real sideways travel per ideal sideways travel (RB-3 step 3); 1.0 ideal */
} MecanumConfig;

typedef struct { float vx_mm_s, vy_mm_s, yaw_rate_rad_s; } BodyTwist;
typedef struct { float dx_mm, dy_mm, dyaw_rad; } BodyDelta;

bool Mecanum_ConfigValid(const MecanumConfig *config);
/* Body twist -> motor rpm, motor signs applied. */
void Mecanum_Inverse(const MecanumConfig *config, const BodyTwist *twist, float rpm[4]);
/* Motor pulse increments -> body displacement over the same interval. */
void Mecanum_Forward(const MecanumConfig *config, const int32_t delta_pulses[4], BodyDelta *out);
/* Body displacement -> motor pulse increments for one synchronised relative move. */
void Mecanum_DeltaToPulses(const MecanumConfig *config, const BodyDelta *delta, int32_t pulses[4]);

#endif
