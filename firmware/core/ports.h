#ifndef TRANSPORT_PORTS_H
#define TRANSPORT_PORTS_H
#include "Gripper.h"
#include "imu_sample.h"
#include <stddef.h>

/* The only seam between the portable core and a machine. Every function is non-blocking and is
 * called from Car_Step alone. A port that is not wired returns false (or 0). */
typedef struct {
    uint32_t ms;        /* sample time on the now_ms clock */
    int32_t pulses[4];  /* accumulated motor pulses: front-left, front-right, rear-left, rear-right */
    uint32_t move_id;   /* newest relative move the drivers accepted, 0 when none */
    bool move_done;     /* that move reached its target */
} WheelSample;

typedef struct {
    uint32_t id;        /* a repeated id means "continue", never a new action */
    uint8_t axes;       /* GRIP_YAW | GRIP_LIFT | GRIP_SLIDE | GRIP_JAW */
    GripperPose target;
    bool close_until_contact;
} ArmCommand;

typedef struct {
    uint32_t ms, applied_id;
    GripperPose actual;
    bool valid, moving, limit_fault;
    bool contact, holding;  /* gripper feedback where the hardware has it */
} ArmFeedback;

typedef struct {
    uint32_t (*now_ms)(void);
    /* Contract: while a wheels_move_rel move is active the core writes no rpm; the
     * moment wheels_set_rpm is called the port must abort the relative move at once. */
    bool   (*wheels_set_rpm)(const float rpm[4]);
    bool   (*wheels_move_rel)(const int32_t pulses[4], uint32_t move_id);   /* relative move; see contract above */
    bool   (*wheels_read)(WheelSample *out);
    void   (*motors_enable)(bool on);
    bool   (*arm_command)(const ArmCommand *command);
    bool   (*arm_read)(ArmFeedback *out);
    bool   (*imu_take)(PoseImuSample *out);                               /* each sample once */
    size_t (*vision_read)(uint8_t *buffer, size_t capacity);
    bool   (*vision_write)(const uint8_t *data, size_t size);
    size_t (*radar_read)(uint8_t *buffer, size_t capacity);
    bool   (*radar_write)(const uint8_t *data, size_t size);
    bool    (*start_pressed)(void);
    bool    (*estop_active)(void);
    uint8_t (*start_zone)(void);                                          /* 1 or 2 */
    /* Telemetry (contract v1, docs/contracts/telemetry.md): called once per
     * Car_Step with the step's whole frame block. Returning true means the port
     * took every byte; returning false means it took nothing and the core drops
     * the block into the X-frame accounting. A port that is not wired returns
     * false. A NULL telemetry port means the core does not encode at all and
     * counts no drops. */
    bool    (*telemetry)(const uint8_t *data, size_t size);               /* used from M1-7 */
} CarPorts;
#endif
