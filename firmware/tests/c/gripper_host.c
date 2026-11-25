/* Gripper drive-view fixture (M2-3): STOW must command both rail retract and
 * gimbal return to drive_yaw_deg; DONE only when both have arrived. */
#include "Gripper.h"
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(cond) do { if (!(cond)) { ++failures; \
    printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); } } while (0)

static GripperLimits limits(void)
{
    return (GripperLimits){
        .yaw_min_deg = -90.0f, .yaw_max_deg = 145.0f,
        .lift_min_mm = 100.0f, .lift_max_mm = 400.0f,
        .travel_mm = 400.0f, .slide_min_mm = -25.0f, .slide_max_mm = 35.0f,
        .stow_slide_mm = -20.0f, .open_mm = 60.0f, .proof_mm = 5.0f,
        .drive_yaw_deg = -90.0f};
}

static GripperFeedback fb(uint32_t now, uint32_t cmd, float yaw_deg)
{
    GripperFeedback f;
    memset(&f, 0, sizeof(f));
    f.sample_ms = now;
    f.applied_command = cmd;
    f.valid = true;
    f.stopped = true;
    f.base_stopped = true;
    f.actual = (GripperPose){.yaw_deg = yaw_deg, .lift_mm = 400.0f,
                             .slide_mm = -20.0f, .gap_mm = 60.0f};
    return f;
}

static void tick_close_retry(Gripper *g, GripperFeedback *f, uint32_t *now)
{
    *now += 10u;
    f->sample_ms = *now;
    Gripper_Tick(g, f, *now);
}

static void check_close_retry(void)
{
    Gripper g;
    GripperLimits lim = limits();
    uint32_t now = 1000u;
    CHECK(Gripper_Init(&g, &lim));
    const GripperPose initial = {-60.0f, 153.0f, 3.0f, 60.0f};
    const GripperPose corrected = {-59.5f, 153.0f, 6.0f, 60.0f};
    CHECK(Gripper_Begin(&g, true, true, &initial, 1u, now));
    g.stage = GRIP_CLAMP;
    g.jaw_opened = true;
    GripperFeedback f = fb(now, 0u, initial.yaw_deg);
    f.actual = initial;
    f.visual_pick = f.vision_alive = true;
    f.aim_valid = f.visual_conflict = true;
    f.close_reaim = f.keep_close_target = true;
    f.pick_aim_view_mm = 185.0f;
    f.checked_transfer = 1u;
    f.aim_target = corrected;
    tick_close_retry(&g, &f, &now);
    CHECK(g.stage == GRIP_REAIM_RAISE && g.close_target_locked && g.close_reaim_used);
    CHECK(g.target.slide_mm == corrected.slide_mm && g.target.yaw_deg == corrected.yaw_deg);

    tick_close_retry(&g, &f, &now);
    CHECK(g.command.axes == GRIP_LIFT && g.command.target.lift_mm == lim.travel_mm);
    f.actual.lift_mm = lim.travel_mm;
    f.applied_command = g.command.command_id;
    tick_close_retry(&g, &f, &now);
    CHECK(g.stage == GRIP_AIM);
    tick_close_retry(&g, &f, &now);
    CHECK(g.command.axes == (GRIP_YAW | GRIP_SLIDE) && g.command.target.slide_mm == corrected.slide_mm);
    f.applied_command = g.command.command_id;
    f.actual.yaw_deg = corrected.yaw_deg;
    f.actual.slide_mm = corrected.slide_mm;
    tick_close_retry(&g, &f, &now);
    CHECK(g.stage == GRIP_AIM_VIEW);

    tick_close_retry(&g, &f, &now);
    CHECK(g.command.axes == GRIP_LIFT && g.command.target.lift_mm == 185.0f);
    f.applied_command = g.command.command_id;
    f.actual.lift_mm = 185.0f;
    f.aim_target = initial;
    tick_close_retry(&g, &f, &now);
    CHECK(g.stage == GRIP_AIM_VIEW && g.target.slide_mm == corrected.slide_mm);
    f.aligned = true;
    f.visual_conflict = false;
    tick_close_retry(&g, &f, &now);
    CHECK(g.stage == GRIP_LOWER);
    tick_close_retry(&g, &f, &now);
    CHECK(g.command.axes == GRIP_LIFT && g.command.target.lift_mm == corrected.lift_mm);
    f.applied_command = g.command.command_id;
    f.actual.lift_mm = corrected.lift_mm;
    tick_close_retry(&g, &f, &now);
    CHECK(g.stage == GRIP_CLAMP);
    f.aligned = false;
    tick_close_retry(&g, &f, &now);
    CHECK(!g.command.command_id);
    f.aligned = true;
    tick_close_retry(&g, &f, &now);
    CHECK(g.command.axes == GRIP_JAW && g.command.close_until_contact);
}

int main(void)
{
    Gripper g;
    GripperLimits lim = limits();
    uint32_t now = 1000u;
    CHECK(Gripper_Init(&g, &lim));
    /* Park the state machine directly in STOW (post pick/place tail). */
    g.stage = GRIP_STOW;
    g.since_ms = now;
    g.transfer_id = 1u;
    /* Yaw stuck at +90: STOW must still demand slide AND yaw, and not finish. */
    for (unsigned i = 0; i < 5u; ++i) {
        GripperFeedback f;
        now += 10u;
        f = fb(now, g.command.command_id, 90.0f);
        Gripper_Tick(&g, &f, now);
    }
    CHECK(g.stage == GRIP_STOW);
    CHECK(g.fault == GRIP_NO_FAULT);
    CHECK((g.command.axes & (GRIP_SLIDE | GRIP_YAW)) == (GRIP_SLIDE | GRIP_YAW));
    CHECK(g.command.target.slide_mm == -20.0f);
    CHECK(g.command.target.yaw_deg == -90.0f);
    /* Gimbal reaches the drive view: STOW completes. */
    for (unsigned i = 0; i < 5u && g.stage != GRIP_DONE; ++i) {
        GripperFeedback f;
        now += 10u;
        f = fb(now, g.command.command_id, -90.0f);
        Gripper_Tick(&g, &f, now);
    }
    CHECK(g.stage == GRIP_DONE);
    check_close_retry();
    if (failures) { printf("%d failures\n", failures); return 1; }
    printf("gripper drive-view OK\n");
    printf("gripper close-target retry OK\n");
    return 0;
}
