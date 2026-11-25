#ifndef TRANSPORT_GRIPPER_H
#define TRANSPORT_GRIPPER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float yaw_deg, lift_mm, slide_mm, gap_mm;
} GripperPose;

typedef struct {
    float yaw_min_deg, yaw_max_deg, lift_min_mm, lift_max_mm;
    float travel_mm, slide_min_mm, slide_max_mm, stow_slide_mm;
    float open_mm, proof_mm;
    float drive_yaw_deg;                /* gimbal angle of the drive camera view (M2-3) */
} GripperLimits;

typedef enum {
    GRIP_IDLE, GRIP_RAISE, GRIP_AIM, GRIP_OPEN, GRIP_LOWER, GRIP_CLAMP,
    GRIP_PROOF, GRIP_RELEASE, GRIP_VERIFY, GRIP_RETRACT, GRIP_STOW, GRIP_DONE, GRIP_FAULT,
    GRIP_REAIM_RAISE, GRIP_AIM_VIEW
} GripperStage;

typedef enum {
    GRIP_NO_FAULT, GRIP_TIMEOUT, GRIP_INTERLOCK, GRIP_UNEXPECTED_LOAD,
    GRIP_NO_CONTACT, GRIP_LOAD_LOST
} GripperFault;

enum {GRIP_YAW = 1, GRIP_LIFT = 2, GRIP_SLIDE = 4, GRIP_JAW = 8};

typedef struct {
    uint32_t command_id;
    uint32_t transfer_id;
    uint8_t axes;
    GripperPose target;
    bool close_until_contact;
} GripperCommand;

typedef struct {
    uint32_t sample_ms, applied_command, checked_transfer;
    GripperPose actual;
    bool valid, stopped, base_stopped, limit_fault;
    bool contact, holding, aligned, placement_confirmed;
    bool visual_pick, vision_alive, visual_conflict, aim_valid, close_reaim;
    bool keep_close_target;
    GripperPose aim_target;
    bool visual_placement, visual_ring;
    float inspection_lift_mm, inspection_alt_mm, pick_aim_view_mm;
    uint32_t inspection_wait_ms, pick_aim_wait_ms;
} GripperFeedback;

typedef struct {
    GripperLimits limits;
    GripperPose target;
    GripperCommand command;
    GripperStage stage;
    GripperFault fault;
    uint32_t since_ms, next_id, transfer_id;
    uint32_t aim_since_ms, view_since_ms;
    uint8_t aim_retries;
    bool jaw_opened, close_reaim_used, close_target_locked;
    bool inspection_retried, aim_view_selected, view_at_rest;
    bool picking, external_target, holding, may_hold;
} Gripper;

bool Gripper_Init(Gripper *grip, const GripperLimits *limits);
bool Gripper_Begin(Gripper *grip, bool pick, bool external_target, const GripperPose *target,
                   uint32_t transfer_id, uint32_t now);
void Gripper_Tick(Gripper *grip, const GripperFeedback *fb, uint32_t now);
void Gripper_Stop(Gripper *grip, GripperFault fault);

#endif
