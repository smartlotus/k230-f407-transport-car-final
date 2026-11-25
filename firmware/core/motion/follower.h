#ifndef TRANSPORT_FOLLOWER_H
#define TRANSPORT_FOLLOWER_H

#include "mecanum.h"
#include "localizer.h"
#include "Navigation.h"
#include <stdbool.h>
#include <stdint.h>

/* Path follower for one mission stage: trapezoid speed, cross-track and heading
 * servos, in-place turns at nodes, pass-through on aligned nodes, dock settle
 * with an optional relative fine move. No ports, no config headers, static storage. */

typedef enum { FOLLOW_IDLE, FOLLOW_TURN, FOLLOW_MOVE, FOLLOW_SETTLE, FOLLOW_FINE, FOLLOW_DONE } FollowState;

typedef struct {
    float cruise_mm_s, accel_mm_s2;          /* 250, 500 */
    float turn_rad_s, turn_accel_rad_s2;     /* 60 deg/s, 180 deg/s^2 */
    float via_mm, via_rad;                   /* 20 mm, 3 deg: acceptance at a pass-through node */
    float dock_mm, dock_rad;                 /* 8 mm, 1.5 deg: acceptance at the last node */
    float arrive_mm, arrive_rad;             /* 2 mm, 0.5 deg: when the servo calls a node reached */
    float k_cross, kd_cross;                 /* 3 1/s, 0.05 s */
    float k_heading, kd_heading;             /* 3 1/s, 0.05 s */
    float cross_cap_mm_s;                    /* 80 */
    float stop_gain;                         /* 1/s: linear-segment gain of the end-stop curve, 0 = legacy sqrt */
    float turn_stop_gain;                    /* 1/s: same for the angular channel */
    bool fine_stop;                          /* true */
    float fine_min_mm, fine_min_rad;         /* 1 mm, 0.2 deg: smaller residuals are left alone */
    uint32_t fine_timeout_ms;                /* 1500 */
} FollowConfig;

typedef struct {
    BodyTwist twist;        /* velocity mode output; zero while a fine move runs */
    bool fine_request;      /* true for exactly one step: issue fine_delta as one relative move */
    BodyDelta fine_delta;   /* residual in the body frame */
} FollowOutput;

struct Follower {
    FollowConfig cfg;
    NavigationPose nodes[NAVIGATION_MAX_WAYPOINTS];
    uint8_t count;
    Pose2 start;
    FollowState state;
    uint8_t idx;                 /* node currently being served; == count once all reached */
    /* planned segment geometry for node idx */
    float ax, ay, ux, uy, nx, ny, seg_len;
    float hx, hy;                /* position-hold point while turning (segment A, or the dock on re-approach) */
    float node_heading;          /* rad */
    bool pass_through;
    float v_prev, w_prev;
    bool pd_init;
    float prev_e, prev_pe;
    uint32_t fine_since_ms;
    uint8_t fine_moves;
    bool fine_off;
};
typedef struct Follower Follower;

void Follow_Init(Follower *f, const FollowConfig *config);
/* points: nodes with heading in degrees (NavigationPose). `start` is the planned pose the path
 * leaves from (not the estimate), so the cross-track error of the first segment is measured
 * from the planned line. */
bool Follow_Begin(Follower *f, const NavigationPose *points, uint8_t count, Pose2 start);
void Follow_Abort(Follower *f);                      /* -> IDLE, zero twist */
/* stationary: chassis at rest (localizer wheels_still). fine_done: the relative move issued
 * earlier finished. fine_refused: the port did not accept it. speed_cap_mm_s: 0 holds position
 * without losing the path. */
void Follow_Step(Follower *f, uint32_t now_ms, float dt_s, Pose2 estimate, float speed_cap_mm_s,
                 bool stationary, bool fine_done, bool fine_refused, FollowOutput *out);
FollowState Follow_State(const Follower *f);
uint8_t Follow_Reached(const Follower *f);           /* nodes reached so far, 0..count */
/* Active segment for the lane lookup. False when there is none (turning in place, idle). */
bool Follow_Segment(const Follower *f, float *ax, float *ay, float *bx, float *by);

#endif
