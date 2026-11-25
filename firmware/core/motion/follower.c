#include "follower.h"
#include "localizer.h"
#include "profile.h"
#include <math.h>
#include <string.h>

#define FOLLOW_POS_K 2.0f          /* 1/s, position hold during turns */
#define FOLLOW_POS_CAP 50.0f       /* mm/s */
#define FOLLOW_MAX_STEPS 16u
#define TWO_PI_F 6.28318530717958647692f

static float rad(float deg) { return deg * 0.017453292519943295f; }
static float wrap(float a) { return remainderf(a, TWO_PI_F); }

void Follow_Init(Follower *f, const FollowConfig *config)
{
    memset(f, 0, sizeof(*f));
    if (config) f->cfg = *config;
    f->state = FOLLOW_IDLE;
}

static void setup_segment(Follower *f, uint8_t i)
{
    const NavigationPose *prev = i == 0u ? NULL : &f->nodes[i - 1u];
    const NavigationPose *b = &f->nodes[i];
    f->ax = i == 0u ? f->start.x_mm : prev->x_mm;
    f->ay = i == 0u ? f->start.y_mm : prev->y_mm;
    const float dx = b->x_mm - f->ax, dy = b->y_mm - f->ay;
    f->seg_len = hypotf(dx, dy);
    if (f->seg_len > 1e-6f) {
        f->ux = dx / f->seg_len; f->uy = dy / f->seg_len;
        f->nx = -f->uy; f->ny = f->ux;   /* left normal */
    } else {
        f->ux = f->uy = f->nx = f->ny = 0.0f;
    }
    f->hx = f->ax;
    f->hy = f->ay;
    f->node_heading = rad(b->yaw_deg);
    /* Pass through node i without stopping when the next segment continues smoothly. */
    f->pass_through = false;
    if (i + 1u < f->count && f->seg_len > 1.0f) {
        const NavigationPose *n1 = &f->nodes[i + 1u];
        const float sx = n1->x_mm - b->x_mm, sy = n1->y_mm - b->y_mm;
        const float l2 = hypotf(sx, sy);
        if (l2 > 1.0f) {
            const float turn = fabsf(wrap(rad(n1->yaw_deg) - f->node_heading));
            const float bend = fabsf(wrap(atan2f(sy / l2, sx / l2) - atan2f(f->uy, f->ux)));
            f->pass_through = turn <= f->cfg.via_rad && bend <= f->cfg.via_rad;
        }
    }
    f->pd_init = false;
    f->v_prev = 0.0f;
    f->w_prev = 0.0f;
}

bool Follow_Begin(Follower *f, const NavigationPose *points, uint8_t count, Pose2 start)
{
    if (!f || !points || count == 0u || count > NAVIGATION_MAX_WAYPOINTS) return false;
    memcpy(f->nodes, points, (size_t)count * sizeof(NavigationPose));
    f->count = count;
    f->start = start;
    f->idx = 0u;
    f->state = FOLLOW_TURN;
    f->v_prev = f->w_prev = 0.0f;
    f->fine_moves = 0u;
    f->fine_off = false;
    f->pd_init = false;
    setup_segment(f, 0u);
    return true;
}

void Follow_Abort(Follower *f)
{
    if (!f) return;
    f->state = FOLLOW_IDLE;
    f->idx = f->count;
    f->v_prev = f->w_prev = 0.0f;
    f->fine_moves = 0u;
    f->fine_off = false;
}

FollowState Follow_State(const Follower *f) { return f ? f->state : FOLLOW_IDLE; }
uint8_t Follow_Reached(const Follower *f) { return f ? (f->idx < f->count ? f->idx : f->count) : 0u; }

bool Follow_Segment(const Follower *f, float *ax, float *ay, float *bx, float *by)
{
    if (!f || f->state != FOLLOW_MOVE || f->idx >= f->count) return false;
    const NavigationPose *b = &f->nodes[f->idx];
    *ax = f->ax; *ay = f->ay; *bx = b->x_mm; *by = b->y_mm;
    return true;
}

static void body_twist(const Pose2 *est, float v_field_x, float v_field_y,
                       float yaw_rate, FollowOutput *out)
{
    const float c = cosf(est->yaw_rad), s = sinf(est->yaw_rad);
    out->twist.vx_mm_s = c * v_field_x + s * v_field_y;
    out->twist.vy_mm_s = -s * v_field_x + c * v_field_y;
    out->twist.yaw_rate_rad_s = yaw_rate;
}

/* Rotate a field-frame residual into the body frame: dx right, dy forward. */
static void body_delta(const Pose2 *est, float fx, float fy, float dyaw, BodyDelta *out)
{
    const float c = cosf(est->yaw_rad), s = sinf(est->yaw_rad);
    out->dx_mm = c * fx + s * fy;
    out->dy_mm = -s * fx + c * fy;
    out->dyaw_rad = dyaw;
}

static void reapproach(Follower *f)
{
    /* Re-drive the final leg from its planned start so the settle residual is rebuilt cleanly. */
    f->idx = f->count - 1u;
    f->state = FOLLOW_TURN;
    f->fine_moves = 0u;
    f->fine_off = false;
    setup_segment(f, f->idx);
    /* Hold at the dock point itself: the car may be far from the segment start A. */
    const NavigationPose *last = &f->nodes[f->count - 1u];
    f->hx = last->x_mm;
    f->hy = last->y_mm;
}

static void turn_step(Follower *f, uint32_t now_ms, float dt_s, const Pose2 *est,
                      float cap, FollowOutput *out)
{
    (void)now_ms;
    if (cap <= 0.0f) {
        /* Authority revoked mid-turn: burn the yaw rate at turn_accel and hold
         * position. The path and w_prev survive, so turning resumes on return. */
        const float decay = f->cfg.turn_accel_rad_s2 * dt_s;
        f->w_prev = fabsf(f->w_prev) <= decay ? 0.0f
            : (f->w_prev > 0.0f ? f->w_prev - decay : f->w_prev + decay);
        body_twist(est, 0.0f, 0.0f, f->w_prev, out);
        return;
    }
    const float psi_e = wrap(f->node_heading - est->yaw_rad);
    const float w = (psi_e >= 0.0f ? 1.0f : -1.0f) *
        Profile_Speed(fabsf(f->w_prev), fabsf(psi_e), f->cfg.turn_rad_s,
                      f->cfg.turn_accel_rad_s2, 0.0f, f->cfg.turn_stop_gain, dt_s);
    f->w_prev = w;
    /* Hold the planned hold point with a capped proportional correction. */
    float fx = FOLLOW_POS_K * (f->hx - est->x_mm);
    float fy = FOLLOW_POS_K * (f->hy - est->y_mm);
    const float lin = hypotf(fx, fy);
    if (lin > FOLLOW_POS_CAP) { fx *= FOLLOW_POS_CAP / lin; fy *= FOLLOW_POS_CAP / lin; }
    body_twist(est, fx, fy, w, out);
    if (fabsf(psi_e) <= f->cfg.arrive_rad &&
        fabsf(w) <= f->cfg.turn_accel_rad_s2 * dt_s) {
        if (f->seg_len <= 1.0f) {
            ++f->idx;                       /* heading-only node: reached by turning */
            if (f->idx >= f->count) f->state = FOLLOW_SETTLE;
            else { setup_segment(f, f->idx); }
        } else {
            f->state = FOLLOW_MOVE;
        }
    }
}

static void move_step(Follower *f, float dt_s, const Pose2 *est, float cap,
                      FollowOutput *out)
{
    const float rx = est->x_mm - f->ax, ry = est->y_mm - f->ay;
    const float s = rx * f->ux + ry * f->uy;
    const float e = rx * f->nx + ry * f->ny;
    const float rem = f->seg_len - s;
    const float end_speed = f->pass_through ? f->cfg.cruise_mm_s : 0.0f;
    const float v_cap = cap < f->cfg.cruise_mm_s ? cap : f->cfg.cruise_mm_s;
    const float v_before = f->v_prev;
    float v_new = Profile_Speed(v_before, rem > 0.0f ? rem : 0.0f, v_cap,
                                f->cfg.accel_mm_s2, end_speed, f->cfg.stop_gain, dt_s);
    float de = 0.0f, dpsi = 0.0f;
    const float psi_e = wrap(f->node_heading - est->yaw_rad);
    if (f->pd_init && dt_s > 0.0f) {
        de = (e - f->prev_e) / dt_s;
        dpsi = wrap(psi_e - f->prev_pe) / dt_s;
    }
    f->prev_e = e; f->prev_pe = psi_e; f->pd_init = true;

    float v_cross = -(f->cfg.k_cross * e + f->cfg.kd_cross * de);
    if (v_cross > f->cfg.cross_cap_mm_s) v_cross = f->cfg.cross_cap_mm_s;
    if (v_cross < -f->cfg.cross_cap_mm_s) v_cross = -f->cfg.cross_cap_mm_s;
    float w = f->cfg.k_heading * psi_e + f->cfg.kd_heading * dpsi;
    if (w > f->cfg.turn_rad_s) w = f->cfg.turn_rad_s;
    if (w < -f->cfg.turn_rad_s) w = -f->cfg.turn_rad_s;

    /* A stop node is reached only at the node itself, or once the brake profile has
     * already slowed the command to one accel step — never mid-brake at rem<=arrive_mm. */
    const bool arrived = f->pass_through ? (s >= f->seg_len)
        : (s >= f->seg_len ||
           (rem <= f->cfg.arrive_mm && v_new <= f->cfg.accel_mm_s2 * dt_s));
    if (arrived && !f->pass_through && v_cap > 0.0f &&
        v_before <= 16.0f * f->cfg.accel_mm_s2 * dt_s) {
        /* The profile's rem/dt cap lands the last move at a phase-dependent speed
         * (~6-12 mm/s); dropping straight to the next state's ~0 output is a
         * commanded-speed step. Decelerate at accel until the stop instead — every
         * step then stays within accel*dt. Guarded so a gross pose jump at cruise
         * speed cannot keep the car driving past the node. */
        float v_out = v_before - f->cfg.accel_mm_s2 * dt_s;
        if (v_out < 0.0f) v_out = 0.0f;
        if (v_out > 0.0f) {
            f->v_prev = v_out;
            body_twist(est, v_out * f->ux + v_cross * f->nx,
                       v_out * f->uy + v_cross * f->ny, w, out);
            return;                      /* stay in MOVE; `arrived` re-fires next step */
        }
    }
    if (arrived) {
        ++f->idx;
        if (f->idx >= f->count) {
            f->state = FOLLOW_SETTLE;
        } else if (f->pass_through) {
            /* Keep the profile speed: a pass-through node must not brake and re-accelerate. */
            const float v_keep = v_new;
            setup_segment(f, f->idx);
            f->v_prev = v_keep;
        } else {
            setup_segment(f, f->idx);
            f->state = FOLLOW_TURN;
            v_new = 0.0f;   /* the turn starts from rest: no profile speed leaks in */
        }
    }
    f->v_prev = v_new;

    body_twist(est, f->v_prev * f->ux + v_cross * f->nx,
               f->v_prev * f->uy + v_cross * f->ny, w, out);
}

static void settle_step(Follower *f, uint32_t now_ms, float dt_s, const Pose2 *est,
                        bool stationary, FollowOutput *out)
{
    (void)dt_s;
    out->twist.vx_mm_s = out->twist.vy_mm_s = out->twist.yaw_rate_rad_s = 0.0f;
    const NavigationPose *last = &f->nodes[f->count - 1u];
    const float ex = last->x_mm - est->x_mm, ey = last->y_mm - est->y_mm;
    const float dpos = hypotf(ex, ey);
    const float dyaw = fabsf(wrap(rad(last->yaw_deg) - est->yaw_rad));
    if (!stationary) return;
    if (dpos <= f->cfg.fine_min_mm && dyaw <= f->cfg.fine_min_rad) {
        f->state = FOLLOW_DONE;
        return;
    }
    if (dpos > 2.0f * f->cfg.dock_mm || dyaw > 2.0f * f->cfg.dock_rad) {
        reapproach(f);
        return;
    }
    if (f->cfg.fine_stop && !f->fine_off && f->fine_moves < 2u) {
        body_delta(est, ex, ey, wrap(rad(last->yaw_deg) - est->yaw_rad), &out->fine_delta);
        out->fine_request = true;
        f->state = FOLLOW_FINE;
        f->fine_since_ms = now_ms;
        ++f->fine_moves;
        return;
    }
    if (dpos <= f->cfg.dock_mm && dyaw <= f->cfg.dock_rad) {
        f->state = FOLLOW_DONE;
    } else {
        reapproach(f);
    }
}

static void fine_step(Follower *f, uint32_t now_ms, bool fine_done, bool fine_refused,
                      FollowOutput *out)
{
    out->twist.vx_mm_s = out->twist.vy_mm_s = out->twist.yaw_rate_rad_s = 0.0f;
    if (fine_done) {
        f->state = FOLLOW_SETTLE;
    } else if (fine_refused || now_ms - f->fine_since_ms > f->cfg.fine_timeout_ms) {
        f->fine_off = true;
        f->state = FOLLOW_SETTLE;
    }
}

void Follow_Step(Follower *f, uint32_t now_ms, float dt_s, Pose2 estimate,
                 float speed_cap_mm_s, bool stationary, bool fine_done, bool fine_refused,
                 FollowOutput *out)
{
    if (!f || !out) return;
    memset(out, 0, sizeof(*out));
    if (f->state == FOLLOW_IDLE || f->state == FOLLOW_DONE) return;
    if (speed_cap_mm_s <= 0.0f && f->state != FOLLOW_TURN) {
        /* Authorization revoked: hold position, keep the path, clear rate profiles.
         * TURN is exempt: it decelerates its yaw rate at turn_accel and holds. */
        f->v_prev = f->w_prev = 0.0f;
        if (f->state == FOLLOW_FINE) { f->fine_off = true; f->state = FOLLOW_SETTLE; }
        return;
    }
    for (unsigned i = 0; i < FOLLOW_MAX_STEPS; ++i) {
        const FollowState before = f->state;
        switch (f->state) {
        case FOLLOW_TURN:  turn_step(f, now_ms, dt_s, &estimate, speed_cap_mm_s, out); break;
        case FOLLOW_MOVE:  move_step(f, dt_s, &estimate, speed_cap_mm_s, out); break;
        case FOLLOW_SETTLE: settle_step(f, now_ms, dt_s, &estimate, stationary, out); break;
        case FOLLOW_FINE:  fine_step(f, now_ms, fine_done, fine_refused, out); break;
        default: break;
        }
        if (f->state == before || f->state == FOLLOW_IDLE || f->state == FOLLOW_DONE ||
            f->state == FOLLOW_SETTLE || f->state == FOLLOW_FINE) break;
    }
}
