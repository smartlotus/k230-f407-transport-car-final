#include "Gripper.h"
#include <math.h>

#define FEEDBACK_AGE_MS 150u
#define ACTION_TIMEOUT_MS 3000u
#define POSITION_TOL_MM 2.0f
#define YAW_TOL_DEG 2.0f
#define REAIM_YAW_DEG 0.25f
#define REAIM_SLIDE_MM 0.5f
#define REAIM_LIMIT 2u

static bool between(float value, float min, float max)
{
    return isfinite(value) && value >= min && value <= max;
}

bool Gripper_Init(Gripper *grip, const GripperLimits *l)
{
    *grip = (Gripper){0};
    if (!l || !between(l->yaw_min_deg, -360.0f, 0.0f) ||
        !between(l->yaw_max_deg, 0.0f, 360.0f) ||
        !between(l->lift_min_mm, 0.0f, 500.0f) ||
        !between(l->lift_max_mm, l->lift_min_mm, 600.0f) ||
        !between(l->travel_mm, l->lift_min_mm, l->lift_max_mm) ||
        !between(l->slide_min_mm, -100.0f, 0.0f) ||
        !between(l->slide_max_mm, 0.0f, 100.0f) ||
        !between(l->stow_slide_mm, l->slide_min_mm, l->slide_max_mm) ||
        !between(l->open_mm, 5.0f, 100.0f) || !between(l->proof_mm, 3.0f, 25.0f)) return false;
    grip->limits = *l;
    return true;
}

static bool valid_pose(const GripperLimits *l, const GripperPose *p)
{
    return between(p->yaw_deg, l->yaw_min_deg, l->yaw_max_deg) &&
           between(p->lift_mm, l->lift_min_mm, l->lift_max_mm) &&
           between(p->slide_mm, l->slide_min_mm, l->slide_max_mm) &&
           between(p->gap_mm, 0.0f, l->open_mm);
}

static void enter(Gripper *g, GripperStage stage, uint32_t now)
{
    g->stage = stage;
    g->since_ms = now;
    g->view_at_rest = false;
    g->command = (GripperCommand){.transfer_id = g->transfer_id};
}

bool Gripper_Begin(Gripper *g, bool pick, bool external_target, const GripperPose *target,
                   uint32_t transfer_id, uint32_t now)
{
    if ((g->stage != GRIP_IDLE && g->stage != GRIP_DONE) || !target ||
        transfer_id <= g->transfer_id || (pick ? g->may_hold : !g->holding) ||
        !valid_pose(&g->limits, target) ||
        target->lift_mm + (pick ? g->limits.proof_mm : 0.0f) > g->limits.travel_mm) return false;
    g->picking = pick;
    g->external_target = external_target;
    g->aim_retries = 0u;
    g->jaw_opened = false;
    g->close_reaim_used = false;
    g->close_target_locked = false;
    g->inspection_retried = false;
    g->aim_view_selected = false;
    g->target = *target;
    g->transfer_id = transfer_id;
    enter(g, GRIP_RAISE, now);
    return true;
}

void Gripper_Stop(Gripper *g, GripperFault fault)
{
    if (g->stage == GRIP_CLAMP && g->command.command_id) g->may_hold = true;
    g->stage = GRIP_FAULT;
    g->fault = fault;
    g->command = (GripperCommand){0};
}

static void issue(Gripper *g, uint8_t axes, GripperPose target, bool contact)
{
    if (g->command.command_id) return;
    g->command.axes = axes;
    g->command.target = target;
    g->command.close_until_contact = contact;
    g->command.command_id = ++g->next_id;
}

static bool arrived(const Gripper *g, const GripperFeedback *f)
{
    const GripperCommand *c = &g->command;
    if (!c->command_id || f->applied_command != c->command_id || !f->stopped) return false;
    return (!(c->axes & GRIP_YAW) ||
            fabsf(c->target.yaw_deg - f->actual.yaw_deg) <= YAW_TOL_DEG) &&
           (!(c->axes & GRIP_LIFT) ||
            fabsf(c->target.lift_mm - f->actual.lift_mm) <= POSITION_TOL_MM) &&
           (!(c->axes & GRIP_SLIDE) ||
            fabsf(c->target.slide_mm - f->actual.slide_mm) <= POSITION_TOL_MM) &&
           (!(c->axes & GRIP_JAW) || c->close_until_contact ||
            fabsf(c->target.gap_mm - f->actual.gap_mm) <= POSITION_TOL_MM);
}

static void reaim(Gripper *g, const GripperFeedback *f, uint32_t now)
{
    if (g->close_target_locked || !f->aim_valid || !f->visual_conflict ||
        (fabsf(f->aim_target.yaw_deg - g->target.yaw_deg) < REAIM_YAW_DEG &&
         fabsf(f->aim_target.slide_mm - g->target.slide_mm) < REAIM_SLIDE_MM)) return;
    if (g->aim_retries >= REAIM_LIMIT || !valid_pose(&g->limits, &f->aim_target) ||
        f->aim_target.lift_mm + g->limits.proof_mm > g->limits.travel_mm) {
        Gripper_Stop(g, GRIP_INTERLOCK);
        return;
    }
    ++g->aim_retries;
    g->target = f->aim_target;
    if (g->stage == GRIP_AIM_VIEW ||
        (g->stage == GRIP_LOWER && g->aim_view_selected)) {
        enter(g, GRIP_REAIM_RAISE, now);
    } else {
        enter(g, GRIP_AIM, now);
        issue(g, GRIP_YAW | GRIP_SLIDE, g->target, false);
    }
}

/* Apply one bounded correction before closing. A wider view still checks
 * the target on return, and new close frames must authorize the jaw. */
static bool retry_from_close_view(Gripper *g, const GripperFeedback *f, uint32_t now)
{
    if (g->close_reaim_used || g->command.command_id || !f->close_reaim ||
        !f->aim_valid || !f->stopped || !valid_pose(&g->limits, &f->aim_target) ||
        fabsf(f->actual.gap_mm - g->limits.open_mm) > POSITION_TOL_MM ||
        fabsf(f->aim_target.yaw_deg - f->actual.yaw_deg) > YAW_TOL_DEG ||
        fabsf(f->aim_target.slide_mm - f->actual.slide_mm) > 2.0f * POSITION_TOL_MM) return false;
    g->close_target_locked = f->keep_close_target;
    if (g->close_target_locked) {
        g->target.yaw_deg = f->aim_target.yaw_deg;
        g->target.slide_mm = f->aim_target.slide_mm;
    } else {
        g->target.yaw_deg = 0.5f * (f->actual.yaw_deg + f->aim_target.yaw_deg);
        g->target.slide_mm = 0.5f * (f->actual.slide_mm + f->aim_target.slide_mm);
    }
    g->close_reaim_used = true;
    enter(g, GRIP_REAIM_RAISE, now);
    return true;
}

static bool select_aim_view(Gripper *g, const GripperFeedback *f, bool enabled, bool aligned, uint32_t now)
{
    if (!enabled) return false;
    if (!g->view_at_rest) {
        g->view_at_rest = true;
        g->view_since_ms = now;
    }
    if (!f->pick_aim_wait_ms || (!aligned && now - g->view_since_ms >= f->pick_aim_wait_ms))
        g->aim_view_selected = true;
    return g->aim_view_selected;
}

void Gripper_Tick(Gripper *g, const GripperFeedback *f, uint32_t now)
{
    if (g->stage == GRIP_IDLE || g->stage == GRIP_DONE || g->stage == GRIP_FAULT) return;
    if (now - g->since_ms >= ACTION_TIMEOUT_MS) {
        Gripper_Stop(g, GRIP_TIMEOUT);
        return;
    }
    if (!f || !f->valid || now - f->sample_ms > FEEDBACK_AGE_MS || f->limit_fault ||
        !f->base_stopped || !valid_pose(&g->limits, &f->actual)) {
        Gripper_Stop(g, GRIP_INTERLOCK);
        return;
    }
    const bool releasing = g->stage == GRIP_VERIFY ||
                           (g->stage == GRIP_RELEASE && g->command.command_id);
    if (g->holding && !f->holding && !releasing) {
        Gripper_Stop(g, GRIP_LOAD_LOST);
        return;
    }
    const bool before_clamp = g->stage <= GRIP_LOWER || g->stage == GRIP_REAIM_RAISE ||
                              g->stage == GRIP_AIM_VIEW ||
                              (g->stage == GRIP_CLAMP && !g->command.command_id);
    if (g->picking && before_clamp && (f->holding || f->contact)) {
        g->may_hold = true;
        Gripper_Stop(g, GRIP_UNEXPECTED_LOAD);
        return;
    }

    const bool checked = f->checked_transfer == g->transfer_id;
    const bool aligned = checked && f->aligned;
    const bool visual_pick = g->picking && g->external_target && f->visual_pick;
    const bool aim_view = visual_pick && f->pick_aim_view_mm > 0.0f;
    if (visual_pick && !f->vision_alive &&
        ((g->stage >= GRIP_AIM && g->stage <= GRIP_CLAMP) ||
         g->stage == GRIP_REAIM_RAISE || g->stage == GRIP_AIM_VIEW)) {
        Gripper_Stop(g, GRIP_INTERLOCK);
        return;
    }
    if (visual_pick && (g->stage == GRIP_AIM || g->stage == GRIP_OPEN ||
                        (g->stage == GRIP_LOWER && !g->command.command_id)) &&
        now - g->aim_since_ms >= ACTION_TIMEOUT_MS) {
        Gripper_Stop(g, GRIP_TIMEOUT);
        return;
    }
    switch (g->stage) {
    case GRIP_RAISE:
    case GRIP_REAIM_RAISE:
    case GRIP_RETRACT:
        issue(g, GRIP_LIFT, (GripperPose){.lift_mm = g->limits.travel_mm}, false);
        if (arrived(g, f)) {
            const bool aiming = g->stage != GRIP_RETRACT;
            if (aiming) g->aim_since_ms = now;
            enter(g, aiming ? GRIP_AIM : GRIP_STOW, now);
        }
        break;
    case GRIP_AIM:
        issue(g, GRIP_YAW | GRIP_SLIDE, g->target, false);
        if (arrived(g, f)) {
            const bool use_view = select_aim_view(g, f, aim_view, aligned, now);
            if (visual_pick && !use_view && !aligned) reaim(g, f, now);
            else enter(g, g->picking && !g->jaw_opened ? GRIP_OPEN :
                       use_view ? GRIP_AIM_VIEW : GRIP_LOWER, now);
        } else g->view_at_rest = false;
        break;
    case GRIP_OPEN:
        issue(g, GRIP_JAW, (GripperPose){.gap_mm = g->limits.open_mm}, false);
        if (arrived(g, f)) {
            g->jaw_opened = true;
            const bool use_view = select_aim_view(g, f, aim_view, aligned, now);
            if (visual_pick && !use_view && !aligned) reaim(g, f, now);
            else enter(g, use_view ? GRIP_AIM_VIEW : GRIP_LOWER, now);
        } else g->view_at_rest = false;
        break;
    case GRIP_AIM_VIEW:
        if (!aim_view ||
            !between(f->pick_aim_view_mm, g->target.lift_mm + g->limits.proof_mm, g->limits.travel_mm) ||
            fabsf(f->actual.gap_mm - g->limits.open_mm) > POSITION_TOL_MM ||
            fabsf(f->actual.yaw_deg - g->target.yaw_deg) > YAW_TOL_DEG ||
            fabsf(f->actual.slide_mm - g->target.slide_mm) > POSITION_TOL_MM) {
            Gripper_Stop(g, GRIP_INTERLOCK);
            return;
        }
        issue(g, GRIP_LIFT, (GripperPose){.lift_mm = f->pick_aim_view_mm}, false);
        if (arrived(g, f)) {
            if (aligned) {
                g->aim_since_ms = now;
                enter(g, GRIP_LOWER, now);
            } else reaim(g, f, now);
        }
        break;
    case GRIP_LOWER:
    case GRIP_CLAMP:
    case GRIP_RELEASE:
        if (visual_pick) {
            /* Once an axis command starts, its target is locked. The optical
             * streak is rebuilt at rest and must authorize the next command. */
            if (g->command.command_id || g->stage == GRIP_CLAMP) {
                if (fabsf(f->actual.yaw_deg - g->target.yaw_deg) > YAW_TOL_DEG ||
                    fabsf(f->actual.slide_mm - g->target.slide_mm) > POSITION_TOL_MM) {
                    Gripper_Stop(g, GRIP_INTERLOCK);
                    return;
                }
                if (f->visual_conflict) {
                    if (g->stage != GRIP_CLAMP || !retry_from_close_view(g, f, now))
                        Gripper_Stop(g, GRIP_INTERLOCK);
                    return;
                }
            }
            if (!g->command.command_id && !aligned) {
                if (g->stage == GRIP_LOWER) reaim(g, f, now);
                return;
            }
        } else if (f->visual_ring && g->external_target) {
            /* Ring admission precedes aiming because cargo can obscure the
             * ring. Keep the admitted horizontal target through release. */
            if (!f->vision_alive ||
                fabsf(f->actual.yaw_deg - g->target.yaw_deg) > YAW_TOL_DEG ||
                fabsf(f->actual.slide_mm - g->target.slide_mm) > POSITION_TOL_MM) {
                Gripper_Stop(g, GRIP_INTERLOCK);
                return;
            }
        } else if (g->external_target && !aligned) {
            if (g->command.command_id || g->stage == GRIP_RELEASE) Gripper_Stop(g, GRIP_INTERLOCK);
            return;
        }
        if (g->stage == GRIP_LOWER) {
            issue(g, GRIP_LIFT, g->target, false);
            if (arrived(g, f)) enter(g, g->picking ? GRIP_CLAMP : GRIP_RELEASE, now);
        } else if (g->stage == GRIP_CLAMP) {
            issue(g, GRIP_JAW, (GripperPose){0}, true);
            if (arrived(g, f)) {
                if (!f->contact || f->actual.gap_mm < POSITION_TOL_MM ||
                    f->actual.gap_mm >= g->limits.open_mm - POSITION_TOL_MM) {
                    if (!f->contact && !f->holding && f->actual.gap_mm < POSITION_TOL_MM) {
                        g->command.command_id = 0u;
                    }
                    Gripper_Stop(g, GRIP_NO_CONTACT);
                } else {
                    g->may_hold = true;
                    enter(g, GRIP_PROOF, now);
                }
            }
        } else {
            issue(g, GRIP_JAW, (GripperPose){.gap_mm = g->limits.open_mm}, false);
            if (arrived(g, f)) enter(g, GRIP_VERIFY, now);
        }
        break;
    case GRIP_PROOF:
        issue(g, GRIP_LIFT, (GripperPose){.lift_mm = g->target.lift_mm + g->limits.proof_mm}, false);
        if (arrived(g, f)) {
            if (!f->holding || !f->contact) Gripper_Stop(g, GRIP_LOAD_LOST);
            else {
                g->holding = true;
                enter(g, GRIP_RETRACT, now);
            }
        }
        break;
    case GRIP_VERIFY:
        if (f->holding || f->contact ||
            fabsf(f->actual.gap_mm - g->limits.open_mm) > POSITION_TOL_MM) break;
        if (f->visual_placement) {
            if (!g->command.command_id && !f->stopped) break;
            const float height = g->inspection_retried ? f->inspection_alt_mm : f->inspection_lift_mm;
            if (!between(height, g->limits.lift_min_mm, g->limits.travel_mm) ||
                (!g->command.command_id && height - g->target.lift_mm <= POSITION_TOL_MM) ||
                (!g->inspection_retried && !g->command.command_id &&
                 height - f->actual.lift_mm <= POSITION_TOL_MM)) {
                Gripper_Stop(g, GRIP_INTERLOCK);
                break;
            }
            issue(g, GRIP_LIFT, (GripperPose){.lift_mm = height}, false);
            if (!arrived(g, f)) {
                g->view_at_rest = false;
                break;
            }
            if (!g->view_at_rest) {
                g->view_at_rest = true;
                g->view_since_ms = now;
            }
            if (!g->inspection_retried && f->inspection_alt_mm > 0.0f && f->inspection_wait_ms &&
                now - g->view_since_ms >= f->inspection_wait_ms && !(checked && f->placement_confirmed)) {
                g->inspection_retried = true;
                g->view_at_rest = false;
                g->command.command_id = 0u;
                break;
            }
        }
        if (checked && f->placement_confirmed && f->stopped) {
            g->holding = false;
            g->may_hold = false;
            enter(g, GRIP_RETRACT, now);
        }
        break;
    case GRIP_STOW:
        /* M2-3: stow the rail and return the gimbal to the drive view; both must arrive. */
        issue(g, GRIP_SLIDE | GRIP_YAW,
              (GripperPose){.slide_mm = g->limits.stow_slide_mm,
                            .yaw_deg = g->limits.drive_yaw_deg}, false);
        if (arrived(g, f)) enter(g, GRIP_DONE, now);
        break;
    default:
        break;
    }
}
