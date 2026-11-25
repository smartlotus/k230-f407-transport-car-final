#ifndef TRANSPORT_TELEMETRY_H
#define TRANSPORT_TELEMETRY_H

#include "car.h"
#include "ports.h"
#include <stddef.h>
#include <stdint.h>

/* Telemetry contract v1 (docs/contracts/telemetry.md): one text frame per line,
 * `$T,<type>,<fields>*XX\n`, XOR8 checksum like protocol v2. The core records what
 * it actually read from and wrote to the ports during Car_Step, encodes the step's
 * frames at step end and hands the whole block to ports.telemetry once.
 *
 * Levels: 0 none, 1 H+S, 2 everything. Telemetry never feeds back into control:
 * the same scenario must produce the same trace at level 0 and level 2. */

/* What the core actually saw and did during one Car_Step. car.c fills it; fields a
 * port never produced stay zero (a failed read leaves the zeroed struct, which is
 * what the core used). */
typedef struct {
    uint32_t step;              /* Car_Step count since Car_Init, first is 1 */
    uint32_t now_ms;
    uint8_t buttons;            /* bit0 start, bit1 estop, bit2 zone read, bits4-5 zone value */
    bool wheel_ok;
    WheelSample wheel;
    bool arm_ok;
    ArmFeedback arm;            /* ms is the only field the I frame does not carry */
    uint8_t gyro_count;
    PoseImuSample gyro[8];
    uint16_t vision_len;        /* bytes vision_read returned this step, <= 512 */
    uint8_t vision[512];
    uint16_t radar_len;
    uint8_t radar[512];
    bool sense_called;          /* manip->sense was invoked this step */
    bool sense_ok;              /* and it returned true */
    ManipEvidence sense;
    uint16_t calls;             /* O-frame write-port call/return bits */
    uint8_t wheel_kind;         /* 0 none, 1 rpm write, 2 relative move (2 wins) */
    float rpm[4];               /* last rpm write, float bits */
    int32_t rel_pulses[4];      /* last relative move pulses */
    uint32_t rel_move_id;
    bool arm_cmd_called;
    ArmCommand arm_cmd;         /* last arm_command content, for the C frame */
    uint16_t vision_out_len, radar_out_len;
    uint16_t vision_out_crc, radar_out_crc;   /* CRC-16/CCITT-FALSE of written bytes */
} TelemetryStep;

/* Reset all step-independent encoder state (previous A/C/S contents, drop
 * accounting) and record the CarPorts bitmask the H frame reports: bit i set
 * when CarPorts field i is non-NULL, in declaration order. Car_Init calls this. */
void Telemetry_Init(uint32_t port_mask);

/* Encode one step into out. Returns the byte count, 0 when the level produces no
 * frames for this step, or (size_t)-1 when the block did not fit: in that case the
 * step is dropped and the dropped-frame/byte out-params report what was discarded
 * so the caller can feed Telemetry_PortResult(false, ...). *frame_count always gets
 * the number of complete frames produced (for drop accounting). */
size_t Telemetry_Encode(const TelemetryStep *step, const CarStatus *status,
                        const CarConfig *config, uint8_t *out, size_t capacity,
                        uint16_t *frame_count,
                        uint32_t *dropped_frames, uint32_t *dropped_bytes);

/* CRC-16/CCITT-FALSE of bytes the core hands to a write port (O frame). */
uint16_t Telemetry_Crc16(const uint8_t *data, size_t size);

/* Report the port's answer for the block Encode just produced. accepted=false
 * accumulates the block into the pending drop counters that the next accepted
 * step reports in its X frame; accepted=true clears them. */
void Telemetry_PortResult(bool accepted, uint32_t frames, uint32_t bytes);

#endif
