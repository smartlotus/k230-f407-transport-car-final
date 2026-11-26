#ifndef TRANSPORT_ZDT_SIM_H
#define TRANSPORT_ZDT_SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Host-side model of the four ZDT wheel motors on the shared bus
 * (docs/contracts/zdt-bus.md section 4). Simulation only — none of its numbers
 * are bench-verified (assumptions Z-01..Z-09).
 *
 * Times are microseconds on a monotonic bus clock. A byte occupies 10 bit-times
 * on the wire (86.8055 us at 115200 8N1). ZdtSim_Feed receives the bytes of one
 * request together with the wire time of its LAST byte; the reply's first byte
 * starts one byte-time later. ZdtSim_Poll returns the reply bytes whose wire
 * time has completed. */
typedef struct {
    uint8_t address[4];          /* wheel order: FL FR RL RR */
    uint8_t ack_writes;          /* answer write commands (Z-04) */
    uint8_t silent_addr;         /* this address never answers; 0 = everyone does */
    uint16_t drop_every;         /* drop every Nth reply byte; 0 = never */
    uint8_t enabled;             /* power-on enable state (Z-07) */
    int32_t position[4];         /* initial encoder counts */
    double byte_us;              /* 0 -> 86.8055 (115200 8N1) */
} ZdtSimConfig;

typedef struct {
    double pos;                  /* encoder counts (fractional while moving) */
    double rpm;                  /* actual speed */
    double rpm_target;
    uint8_t accel;
    uint8_t enabled;
    uint8_t in_position;
    double move_remaining;       /* encoder counts left for the relative move */
    double move_rpm;
    uint8_t move_active;
    /* sync-buffered commands applied by the broadcast trigger */
    uint8_t pend_speed, pend_move;
    double pend_rpm;
    uint8_t pend_accel;
    int32_t pend_pulses;
    uint16_t pend_move_rpm;
    uint8_t pend_move_accel;
} ZdtMotor;

typedef struct {
    ZdtSimConfig cfg;
    ZdtMotor m[4];
    double now_us;
    double byte_us;
    uint8_t rx_last_cmd;         /* command byte of the request being answered */
    /* reply queue: frames waiting to serialize onto the wire */
    struct { uint8_t buf[24]; uint8_t len; double start_us; } q[8];
    uint8_t q_head, q_count;
    double tx_free_us;
    uint32_t drop_seq;
    uint32_t rx_frames, rx_bad;
    uint8_t rx_buf[16], rx_len;
} ZdtSim;

void ZdtSim_DefaultConfig(ZdtSimConfig *out);
void ZdtSim_Init(ZdtSim *sim, const ZdtSimConfig *cfg, double now_us);
/* Integrate motor dynamics to now_us (monotonic). */
void ZdtSim_Advance(ZdtSim *sim, double now_us);
/* Request bytes as they hit the wire; first_byte_us is the wire time of the
 * first byte in `data`. */
void ZdtSim_Feed(ZdtSim *sim, const uint8_t *data, size_t n, double first_byte_us);
/* Reply bytes whose wire time has passed, up to cap. */
size_t ZdtSim_Poll(ZdtSim *sim, double now_us, uint8_t *out, size_t cap);
double ZdtSim_Rpm(const ZdtSim *sim, int wheel);        /* actual rpm */
int32_t ZdtSim_Position(const ZdtSim *sim, int wheel);  /* encoder counts */
uint8_t ZdtSim_Flags(const ZdtSim *sim, int wheel);     /* contract status bits */

#endif
