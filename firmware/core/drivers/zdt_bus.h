#ifndef TRANSPORT_ZDT_BUS_H
#define TRANSPORT_ZDT_BUS_H

#include "ports.h"
#include "zdt_frame.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Scheduled one-frame-at-a-time driver for the four ZDT wheel motors on a single
 * half-duplex UART. Behaviour: docs/contracts/zdt-bus.md section 3. The caller
 * (a 1 ms task, or the host port) feeds the bytes received since the previous
 * call into ZdtBus_Step and wires every returned frame to the UART.
 *
 * Nothing is sent until the first ZdtBus_SetRpm or ZdtBus_MoveRel; before that
 * each round only polls positions. A round is due every config.period_ms:
 * four speed frames, the broadcast sync trigger, then four position reads.
 * A round that overruns its period defers the next one and bumps overruns.
 * Motors are assumed enabled at power-on (contract Z-07, unverified);
 * ZdtBus_Enable(false) sends a zero-speed round, then the disable frames. */
#define ZDT_BUS_WHEELS 4u
#define ZDT_BUS_FRAME_MAX 13u    /* longest frame the driver emits (position) */

typedef struct {
    uint8_t  address[ZDT_BUS_WHEELS];   /* front-left, front-right, rear-left, rear-right */
    uint8_t  accel;                     /* speed-frame acceleration byte */
    uint8_t  ack;                       /* 1: write commands are answered and waited for */
    uint8_t  sync;                      /* 1: speed and position frames buffered + broadcast trigger */
    uint16_t period_ms, reply_timeout_ms, feedback_timeout_ms;
    uint32_t counts_per_rev, steps_per_rev;
    uint16_t move_rpm, move_settle_ms;
    uint32_t move_tol_counts;
} ZdtBusConfig;

typedef struct {
    uint32_t cycles, overruns, timeouts, stray, replies, errors; /* errors: E2/EE answers */
    uint32_t last_set_ms;               /* receive time of the newest complete position set */
} ZdtBusStats;

typedef enum {
    ZDT_ACT_SPEED = 0, ZDT_ACT_POSITION, ZDT_ACT_ENABLE, ZDT_ACT_TRIGGER, ZDT_ACT_READ
} ZdtBusKind;

typedef struct { uint8_t kind, wheel; } ZdtBusAction;

typedef struct {
    ZdtBusConfig cfg;
    ZdtBusStats stats;

    /* commanded state */
    float    rpm[ZDT_BUS_WHEELS];
    uint8_t  rpm_valid;                 /* SetRpm seen at least once */
    uint8_t  enabled;                   /* tracked motor enable state (power-on: 1) */
    uint8_t  pending_zero;              /* disable sequence: one zero-speed round first */
    uint8_t  pending_enable, pending_enable_on;
    int32_t  move_counts[ZDT_BUS_WHEELS];
    int32_t  move_start[ZDT_BUS_WHEELS];
    uint8_t  move_start_have[ZDT_BUS_WHEELS];
    uint32_t move_id;
    uint8_t  move_active, move_done, move_pending;
    uint32_t move_enter_ms;             /* when every wheel was last inside the tolerance */
    uint8_t  move_entered;              /* move_enter_ms is valid */

    /* round scheduling */
    ZdtBusAction acts[9];
    uint8_t  act_count, act_idx;
    uint8_t  round_active;
    uint32_t round_start_ms;
    uint32_t next_send_ms;

    /* one-question-one-answer receive */
    uint8_t  waiting;                   /* a frame needing a reply is in flight */
    uint8_t  wait_addr, wait_cmd;
    uint32_t wait_ms;
    uint8_t  rxbuf[8];
    uint8_t  rx_len, rx_expect;         /* rx_expect: known total reply length, 0 = unknown */

    /* feedback */
    int32_t  pos_counts[ZDT_BUS_WHEELS];
    uint32_t pos_ms[ZDT_BUS_WHEELS];
    uint8_t  pos_have[ZDT_BUS_WHEELS];
    uint8_t  fresh[ZDT_BUS_WHEELS];     /* position newer than the last delivered set */
    uint32_t last_seen_ms;              /* newest now_ms ZdtBus_Step ran with */
} ZdtBus;

void   ZdtBus_DefaultConfig(ZdtBusConfig *out);
bool   ZdtBus_Init(ZdtBus *bus, const ZdtBusConfig *config, uint32_t now_ms);  /* false: invalid config */
void   ZdtBus_SetRpm(ZdtBus *bus, const float rpm[ZDT_BUS_WHEELS]);
bool   ZdtBus_MoveRel(ZdtBus *bus, const int32_t counts[ZDT_BUS_WHEELS], uint32_t move_id);
void   ZdtBus_Enable(ZdtBus *bus, bool on);
/* Once per millisecond. `rx` are the bytes received since the previous call. Returns the
 * number of bytes written to `tx` (one whole frame or 0); the caller must send them all. */
size_t ZdtBus_Step(ZdtBus *bus, uint32_t now_ms, const uint8_t *rx, size_t rx_bytes,
                   uint8_t *tx, size_t tx_capacity);
bool   ZdtBus_Read(ZdtBus *bus, WheelSample *out);      /* ports.h semantics, each set once */
const ZdtBusStats *ZdtBus_Stats(const ZdtBus *bus);

#endif
