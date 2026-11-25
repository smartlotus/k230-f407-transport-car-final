#ifndef TRANSPORT_PROFILE_H
#define TRANSPORT_PROFILE_H

/* Trapezoid speed for one move axis. Shared by linear and angular channels. */

/* Speed for the next step of a move that has `remaining` left and must end at `end_speed`.
 * Never above cap, never more than accel*dt above previous, never above what can still brake
 * to end_speed within remaining, never further than remaining in one step. All inputs >= 0.
 * When end_speed == 0 and stop_k > 0 the brake curve is the linear+sqrt controller
 *   k*rem                    for rem <= accel/stop_k^2
 *   sqrt(2*accel*rem - accel^2/stop_k^2)  otherwise
 * (value and slope continuous at the knee, deceleration <= accel everywhere, finite
 * position gain stop_k 1/s at rem -> 0). stop_k <= 0 keeps the plain sqrt(2*a*rem)
 * curve for old-behaviour comparisons. */
float Profile_Speed(float previous, float remaining, float cap, float accel,
                    float end_speed, float stop_k, float dt_s);

#endif
