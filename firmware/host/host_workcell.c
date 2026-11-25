#include "host_workcell.h"
#include "app/car.h"
#include <assert.h>
#include <math.h>
#include <string.h>

typedef struct {
    GripperPose arm;                    /* yaw_deg, lift_mm, slide_mm, gap_mm */
    uint8_t raw[2][7], tray[3], process[3], buffer[3], layers[3];
    uint8_t holding;
    bool contact, placed;
    unsigned pickups, drops;
    uint32_t last_command;
    const char *fault;
} Workcell;

static Workcell cell_model;

/* M3-4: the model starts with the gimbal stowed (arm.stow_theta_deg); the
 * launch expand command swings it to the drive view. "arm-stuck" ignores
 * every command so tests can drive the EXPAND timeout. */
static float stow_theta_deg = 90.0f;
static bool arm_commanded;

void HostWorkcell_SetStowTheta(float deg)
{
    stow_theta_deg = deg;
    if (!arm_commanded) cell_model.arm.yaw_deg = deg;
}

/* M1-7 replay: when armed, sense() returns the recorded evidence (or false)
 * instead of running the cell model. */
static int replay_sense_armed;
static int replay_sense_ok;
static ManipEvidence replay_sense_ev;

static bool fault_is(const char *name)
{
    return cell_model.fault && strcmp(cell_model.fault, name) == 0;
}

static GripperPose geometry(const MissionTransfer *t)
{
    if (t->carrier) {
        const float x = -100.0f;
        const float y[] = {65.0f, -10.0f, -85.0f};
        const float reach = sqrtf(180.0f * 180.0f - 33.0f * 33.0f);
        const float dx = x - (140.0f + 116.0f - reach);
        const float dy = y[t->slot - 1u] - 33.0f;
        const float along = sqrtf(dx * dx + dy * dy - 33.0f * 33.0f);
        const float yaw = (atan2f(dy, dx) - atan2f(along, 33.0f)) * 180.0f / 3.14159265358979323846f;
        return (GripperPose){yaw < -90.0f ? yaw + 360.0f : yaw, 208, along - reach - 15, 60};
    }
    if (t->station == VISION_RAW) return (GripperPose){-90, t->color == 5 ? 229 : 225, 18, 60};
    /* Optical height: 3 mm floor + 80 mm TCP offset + 47 mm hold offset.
     * Clearance at release and the new layer add 1 and 60 mm respectively. */
    return (GripperPose){-90, 130 + (!t->pick) + 60 * (t->layer - 1u), 8 + 4 * t->slot, 60};
}

static uint8_t *cell(const MissionTransfer *t)
{
    if (t->carrier) return &cell_model.tray[t->slot - 1u];
    if (t->station == VISION_RAW) return &cell_model.raw[t->batch - 1u][t->color];
    if (t->station == VISION_PROCESS) return &cell_model.process[t->slot - 1u];
    return &cell_model.buffer[t->slot - 1u];
}

static void apply_tool(const ArmCommand *c, const CarStatus *st)
{
    const MissionTransfer *t = &st->transfer;
    if (c->axes & GRIP_YAW) cell_model.arm.yaw_deg = c->target.yaw_deg;
    if (c->axes & GRIP_SLIDE) cell_model.arm.slide_mm = c->target.slide_mm;
    if (c->axes & GRIP_LIFT) {
        cell_model.arm.lift_mm = c->target.lift_mm;
        if (st->grip_stage == GRIP_PROOF && cell_model.contact && !fault_is("slip")) {
            uint8_t *source = cell(t);
            assert(*source == t->color);
            cell_model.holding = *source;
            *source = 0;
            ++cell_model.pickups;
        }
    }
    if (c->axes & GRIP_JAW) {
        if (c->close_until_contact) {
            cell_model.contact = *cell(t) == t->color && !fault_is("no-contact");
            cell_model.arm.gap_mm = cell_model.contact ? 40.0f : 0.0f;
        } else {
            cell_model.arm.gap_mm = c->target.gap_mm;
            if (cell_model.holding) {
                uint8_t *dest = cell(t);
                assert(!t->pick && cell_model.holding == t->color);
                if (t->station != VISION_BUFFER || t->carrier) {
                    assert(!*dest);
                } else {
                    assert(t->layer == cell_model.layers[t->slot - 1u] + 1u);
                    assert(t->layer == 1u || *dest == t->color);
                    cell_model.layers[t->slot - 1u] = t->layer;
                }
                *dest = cell_model.holding;
                cell_model.holding = 0;
                cell_model.placed = !fault_is("no-placement");
                ++cell_model.drops;
            }
            cell_model.contact = false;
        }
    }
}

bool HostWorkcell_ArmCommand(const ArmCommand *command)
{
    if (!command || command->id == 0u || command->id == cell_model.last_command) return true;
    if (fault_is("arm-stuck")) {
        cell_model.last_command = command->id;
        arm_commanded = true;
        return true;
    }
    CarStatus st;
    Car_GetStatus(&st);
    apply_tool(command, &st);
    cell_model.last_command = command->id;
    arm_commanded = true;
    return true;
}

bool HostWorkcell_ArmRead(ArmFeedback *out)
{
    CarStatus st;
    Car_GetStatus(&st);
    memset(out, 0, sizeof(*out));
    out->ms = st.now_ms;
    if (fault_is("stale-feedback") && st.grip_stage == GRIP_CLAMP) out->ms = st.now_ms - 151u;
    out->applied_id = cell_model.last_command;
    out->actual = cell_model.arm;
    out->valid = true;
    out->moving = false;
    out->limit_fault = fault_is("limit") && st.grip_stage == GRIP_LOWER;
    out->contact = cell_model.contact;
    out->holding = cell_model.holding != 0;
    return true;
}

static bool workcell_sense(void *context, const MissionTransfer *transfer,
                           const VisionObservation *observation, const ArmFeedback *arm,
                           uint32_t now_ms, ManipEvidence *out)
{
    CarStatus st;
    Car_GetStatus(&st);
    (void)context;
    (void)arm;
    (void)now_ms;
    if (replay_sense_armed) {
        if (!replay_sense_ok) return false;
        *out = replay_sense_ev;
        return true;
    }
    memset(out, 0, sizeof(*out));
    out->target_id = transfer->id;
    out->checked_transfer = transfer->id;
    out->target_frame_id = observation->frame_id;
    out->alignment_frame_id = observation->frame_id;
    out->target_camera_id = observation->camera_id;
    out->alignment_camera_id = observation->camera_id;
    out->target = geometry(transfer);
    out->aligned = !fault_is("misaligned");
    out->placement_confirmed = cell_model.placed;
    if (fault_is("stale-projection")) out->target_frame_id = observation->frame_id - 1u;
    /* The fixture clears `placed` on every TARGET step, after the feedback was built. */
    if (st.mission == MISSION_TARGET) cell_model.placed = false;
    return true;
}

const ManipProvider host_workcell_provider = {.context = NULL, .sense = workcell_sense};

void HostWorkcell_ReplaySense(int armed, int ok, const ManipEvidence *ev)
{
    replay_sense_armed = armed != 0;
    replay_sense_ok = ok != 0;
    if (ev) replay_sense_ev = *ev;
    else memset(&replay_sense_ev, 0, sizeof(replay_sense_ev));
}

void HostWorkcell_Reset(void)
{
    memset(&cell_model, 0, sizeof(cell_model));
    replay_sense_armed = replay_sense_ok = 0;
    memset(&replay_sense_ev, 0, sizeof(replay_sense_ev));
    cell_model.arm = (GripperPose){stow_theta_deg, 400, 35, 60};
    arm_commanded = false;
    cell_model.fault = "";
    for (uint8_t batch = 0; batch < 2u; ++batch) {
        for (uint8_t color = 1; color <= 6u; ++color) cell_model.raw[batch][color] = color;
    }
}

int HostWorkcell_SetFault(const char *name)
{
    static const char *const names[] = {"misaligned", "stale-projection", "stale-feedback",
                                        "limit", "no-contact", "slip", "no-placement",
                                        "arm-stuck"};
    if (!name || !*name) {
        cell_model.fault = "";
        return 1;
    }
    for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); ++i) {
        if (strcmp(name, names[i]) == 0) {
            cell_model.fault = names[i];
            return 1;
        }
    }
    return 0;
}

void HostWorkcell_SetPose(float yaw_deg, float lift_mm, float slide_mm, float gap_mm)
{
    cell_model.arm = (GripperPose){yaw_deg, lift_mm, slide_mm, gap_mm};
}

void HostWorkcell_Counts(unsigned *pickups, unsigned *drops)
{
    if (pickups) *pickups = cell_model.pickups;
    if (drops) *drops = cell_model.drops;
}
