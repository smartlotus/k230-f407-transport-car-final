#include "Gripper.h"
#include <math.h>

#define FEEDBACK_AGE_MS 150u
#define ACTION_TIMEOUT_MS 3000u
#define POSITION_TOL_MM 2.0f
#define YAW_TOL_DEG 2.0f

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
    if (g->picking && g->stage <= GRIP_LOWER && (f->holding || f->contact)) {
        g->may_hold = true;
        Gripper_Stop(g, GRIP_UNEXPECTED_LOAD);
        return;
    }

    const bool checked = f->checked_transfer == g->transfer_id;
    switch (g->stage) {
    case GRIP_RAISE:
    case GRIP_RETRACT:
        issue(g, GRIP_LIFT, (GripperPose){.lift_mm = g->limits.travel_mm}, false);
        if (arrived(g, f)) enter(g, g->stage == GRIP_RAISE ? GRIP_AIM : GRIP_STOW, now);
        break;
    case GRIP_AIM:
        issue(g, GRIP_YAW | GRIP_SLIDE, g->target, false);
        if (arrived(g, f)) enter(g, g->picking ? GRIP_OPEN : GRIP_LOWER, now);
        break;
    case GRIP_OPEN:
        issue(g, GRIP_JAW, (GripperPose){.gap_mm = g->limits.open_mm}, false);
        if (arrived(g, f)) enter(g, GRIP_LOWER, now);
        break;
    case GRIP_LOWER:
    case GRIP_CLAMP:
    case GRIP_RELEASE:
        if (g->external_target && !(checked && f->aligned) &&
            (g->command.command_id || g->stage == GRIP_RELEASE)) {
            Gripper_Stop(g, GRIP_INTERLOCK);
            return;
        }
        if (g->external_target && !(checked && f->aligned)) return;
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
        if (checked && f->placement_confirmed && !f->holding && !f->contact &&
            fabsf(f->actual.gap_mm - g->limits.open_mm) <= POSITION_TOL_MM && f->stopped) {
            g->holding = false;
            g->may_hold = false;
            enter(g, GRIP_RETRACT, now);
        }
        break;
    case GRIP_STOW:
        issue(g, GRIP_SLIDE, (GripperPose){.slide_mm = g->limits.stow_slide_mm}, false);
        if (arrived(g, f)) enter(g, GRIP_DONE, now);
        break;
    default:
        break;
    }
}
