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
} GripperLimits;

typedef enum {
    GRIP_IDLE, GRIP_RAISE, GRIP_AIM, GRIP_OPEN, GRIP_LOWER, GRIP_CLAMP,
    GRIP_PROOF, GRIP_RELEASE, GRIP_VERIFY, GRIP_RETRACT, GRIP_STOW, GRIP_DONE, GRIP_FAULT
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
} GripperFeedback;

typedef struct {
    GripperLimits limits;
    GripperPose target;
    GripperCommand command;
    GripperStage stage;
    GripperFault fault;
    uint32_t since_ms, next_id, transfer_id;
    bool picking, external_target, holding, may_hold;
} Gripper;

bool Gripper_Init(Gripper *grip, const GripperLimits *limits);
bool Gripper_Begin(Gripper *grip, bool pick, bool external_target, const GripperPose *target,
                   uint32_t transfer_id, uint32_t now);
void Gripper_Tick(Gripper *grip, const GripperFeedback *fb, uint32_t now);
void Gripper_Stop(Gripper *grip, GripperFault fault);

#endif
