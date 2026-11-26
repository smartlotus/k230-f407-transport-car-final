/* ZDT wheel bus driver; behaviour per docs/contracts/zdt-bus.md section 3.
 *
 * One question one answer: a frame that needs a reply blocks the schedule until
 * the reply is complete, the wait times out (reply_timeout_ms), or it needed no
 * reply (then a 1 ms gap before the next frame). Replies are only accepted for
 * the awaited address and command; everything else counts into stats.stray.
 * All time arithmetic is unsigned-subtraction safe across the 32-bit wrap. */
#include "zdt_bus.h"
#include <string.h>

#define TAIL        0x6Bu
#define CMD_SPEED   0xF6u
#define CMD_ENABLE  0xF3u
#define CMD_SYNC    0xFFu
#define CMD_READ    0x36u
#define R_OK        0x02u
#define R_COND      0xE2u
#define R_BAD       0xEEu

void ZdtBus_DefaultConfig(ZdtBusConfig *out)
{
    memset(out, 0, sizeof(*out));
    for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) {
        out->address[i] = (uint8_t)(i + 1u);
        out->sign[i] = 1;
    }
    out->accel = 0u;
    out->ack = 0u;
    out->sync = 1u;
    out->period_ms = 10u;
    out->reply_timeout_ms = 3u;
    out->feedback_timeout_ms = 100u;
    out->counts_per_rev = 65536u;
    out->steps_per_rev = 3200u;
    out->move_rpm = 60u;
    out->move_settle_ms = 50u;
    out->move_tol_counts = 200u;
}

bool ZdtBus_Init(ZdtBus *bus, const ZdtBusConfig *config, uint32_t now_ms)
{
    if (!bus || !config) return false;
    for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) {
        if (!config->address[i]) return false;
        if (config->sign[i] != 1 && config->sign[i] != -1) return false;
    }
    if (!config->period_ms || !config->reply_timeout_ms || !config->feedback_timeout_ms ||
        !config->counts_per_rev || !config->steps_per_rev || !config->move_rpm) return false;
    memset(bus, 0, sizeof(*bus));
    bus->cfg = *config;
    bus->enabled = 1u;                  /* Z-07: motors power up enabled (unverified) */
    bus->move_enter_ms = 0u;
    bus->round_start_ms = now_ms - config->period_ms;  /* first Step opens a round */
    bus->next_send_ms = now_ms;
    bus->pos_ms[0] = bus->pos_ms[1] = bus->pos_ms[2] = bus->pos_ms[3] = 0u;
    return true;
}

void ZdtBus_SetRpm(ZdtBus *bus, const float rpm[ZDT_BUS_WHEELS])
{
    for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) bus->rpm[i] = rpm[i];
    bus->rpm_valid = 1u;
    bus->move_active = 0u;              /* a speed command aborts a pending move at once */
    bus->move_pending = 0u;
}

bool ZdtBus_MoveRel(ZdtBus *bus, const int32_t counts[ZDT_BUS_WHEELS], uint32_t move_id)
{
    if ((bus->move_active || bus->move_pending) && bus->move_id == move_id) return true;
    for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) {
        bus->move_counts[i] = counts[i];
        bus->move_start_have[i] = bus->pos_have[i];
        bus->move_start[i] = bus->pos_counts[i];
    }
    bus->move_id = move_id;
    bus->move_active = 1u;
    bus->move_pending = 1u;             /* frames go out with the next round */
    bus->move_done = 0u;
    bus->move_enter_ms = 0u;
    return true;
}

void ZdtBus_Enable(ZdtBus *bus, bool on)
{
    if (bus->pending_enable && bus->pending_enable_on == (uint8_t)on) return;
    if (!bus->pending_enable && bus->enabled == (uint8_t)on) return;
    if (!on) {
        for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) bus->rpm[i] = 0.0f;
        bus->rpm_valid = 1u;
        bus->pending_zero = 1u;         /* one zero-speed round before the off frames */
    } else {
        bus->pending_zero = 0u;
    }
    bus->pending_enable = 1u;
    bus->pending_enable_on = (uint8_t)on;
}

/* ---- round construction -------------------------------------------------*/

static uint8_t push(ZdtBus *bus, uint8_t n, ZdtBusKind kind, uint8_t wheel)
{
    bus->acts[n].kind = kind;
    bus->acts[n].wheel = wheel;
    return (uint8_t)(n + 1u);
}

static uint8_t reads(ZdtBus *bus, uint8_t n)
{
    for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) n = push(bus, n, ZDT_ACT_READ, i);
    return n;
}

static uint8_t build_round(ZdtBus *bus)
{
    uint8_t n = 0u;
    const uint8_t sync = bus->cfg.sync;
    if (bus->pending_zero) {
        bus->pending_zero = 0u;                 /* consumed by this round's frames */
        for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) n = push(bus, n, ZDT_ACT_SPEED, i);
        if (sync) n = push(bus, n, ZDT_ACT_TRIGGER, 0u);
        n = reads(bus, n);
    } else if (bus->pending_enable) {
        bus->pending_enable = 0u;               /* consumed by this round's frames */
        bus->enabled = bus->pending_enable_on;
        for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) n = push(bus, n, ZDT_ACT_ENABLE, i);
        if (sync) n = push(bus, n, ZDT_ACT_TRIGGER, 0u);
        n = reads(bus, n);
    } else if (bus->move_pending) {
        bus->move_pending = 0u;                 /* consumed by this round's frames */
        for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) n = push(bus, n, ZDT_ACT_POSITION, i);
        n = push(bus, n, ZDT_ACT_TRIGGER, 0u);
        n = reads(bus, n);
    } else if (bus->move_active || !bus->enabled) {
        n = reads(bus, n);
    } else if (bus->rpm_valid) {
        for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) n = push(bus, n, ZDT_ACT_SPEED, i);
        if (sync) n = push(bus, n, ZDT_ACT_TRIGGER, 0u);
        n = reads(bus, n);
    } else {
        n = reads(bus, n);              /* power-on: reads only until the first SetRpm */
    }
    return n;
}

/* ---- frame emit ---------------------------------------------------------*/

static size_t frame_for(const ZdtBus *bus, const ZdtBusAction *act, uint8_t *out)
{
    const ZdtBusConfig *c = &bus->cfg;
    const uint8_t w = act->wheel;
    switch (act->kind) {
    case ZDT_ACT_SPEED:
        return Zdt_EncodeSpeed(c->address[w], bus->rpm[w] * (float)c->sign[w],
                               c->accel, c->sync != 0u, out, ZDT_BUS_FRAME_MAX);
    case ZDT_ACT_POSITION: {
        const int64_t pulses = (int64_t)bus->move_counts[w] * (int64_t)c->steps_per_rev
                               / (int64_t)c->counts_per_rev;
        return Zdt_EncodePosition(c->address[w], (int32_t)pulses, c->move_rpm,
                                  c->accel, false, true, out, ZDT_BUS_FRAME_MAX);
    }
    case ZDT_ACT_ENABLE:
        out[0] = c->address[w]; out[1] = CMD_ENABLE; out[2] = 0xABu;
        out[3] = bus->pending_enable_on; out[4] = c->sync; out[5] = TAIL;
        return 6u;
    case ZDT_ACT_TRIGGER:
        out[0] = 0u; out[1] = CMD_SYNC; out[2] = 0x66u; out[3] = TAIL;
        return 4u;
    default: /* ZDT_ACT_READ */
        out[0] = c->address[w]; out[1] = CMD_READ; out[2] = TAIL;
        return 3u;
    }
}

static uint8_t reply_of(const ZdtBus *bus, const ZdtBusAction *act,
                        uint8_t *addr, uint8_t *cmd)
{
    if (act->kind == ZDT_ACT_READ) {
        *addr = bus->cfg.address[act->wheel];
        *cmd = CMD_READ;
        return 1u;
    }
    if (bus->cfg.ack && (act->kind == ZDT_ACT_SPEED || act->kind == ZDT_ACT_POSITION ||
                         act->kind == ZDT_ACT_ENABLE)) {
        *addr = bus->cfg.address[act->wheel];
        *cmd = act->kind == ZDT_ACT_SPEED ? CMD_SPEED :
               act->kind == ZDT_ACT_ENABLE ? CMD_ENABLE : 0xFDu;
        return 1u;
    }
    return 0u;
}

/* ---- reply matching -----------------------------------------------------*/

static void rx_stray(ZdtBus *bus, uint8_t n)
{
    bus->stats.stray += n;
    bus->rx_len = 0u;
    bus->rx_expect = 0u;
}

static void reply_done(ZdtBus *bus, uint32_t now)
{
    const uint8_t *b = bus->rxbuf;
    const uint8_t n = bus->rx_len;
    if (b[n - 1u] != TAIL) { rx_stray(bus, n); return; }
    uint8_t wheel = bus->acts[bus->act_idx - 1u].wheel;
    if (b[1] == 0x00u && b[2] == R_BAD) {
        bus->stats.errors++;
        bus->stats.replies++;
    } else if (b[2] == R_COND) {
        bus->stats.errors++;
        bus->stats.replies++;
    } else if (bus->wait_cmd == CMD_READ && n == 8u) {
        int32_t pulses;
        if (!Zdt_ParsePositionReport(b + 1u, 7u, &pulses)) { rx_stray(bus, n); return; }
        bus->pos_counts[wheel] = pulses;
        bus->pos_ms[wheel] = now;
        bus->pos_have[wheel] = 1u;
        bus->fresh[wheel] = 1u;
        if (bus->move_active && !bus->move_start_have[wheel]) {
            /* The move predates the first report on this address: take the
             * first reading as the base so the settle check can run at all. */
            bus->move_start[wheel] = pulses;
            bus->move_start_have[wheel] = 1u;
        }
        if (bus->fresh[0] && bus->fresh[1] && bus->fresh[2] && bus->fresh[3]) {
            uint32_t newest = bus->pos_ms[0];
            for (uint8_t i = 1u; i < ZDT_BUS_WHEELS; ++i)
                if (bus->pos_ms[i] > newest) newest = bus->pos_ms[i];
            bus->stats.last_set_ms = newest;
        }
        bus->stats.replies++;
    } else if (b[1] == bus->wait_cmd && b[2] == R_OK) {
        bus->stats.replies++;
    } else {
        rx_stray(bus, n);               /* well-formed but not for us: count, keep waiting */
        return;
    }
    bus->rx_len = 0u;
    bus->rx_expect = 0u;
    bus->waiting = 0u;
    bus->next_send_ms = now;            /* the next frame may go out at once */
}

static void rx_byte(ZdtBus *bus, uint8_t b, uint32_t now)
{
    if (!bus->waiting) { bus->stats.stray++; return; }
    const uint8_t n = bus->rx_len;
    if (n == 0u) {
        if (b != bus->wait_addr) { bus->stats.stray++; return; }
    } else if (n == 1u) {
        if (b != bus->wait_cmd && b != 0x00u) { rx_stray(bus, 2u); return; }
    } else if (n == 2u) {
        const uint8_t cmd = bus->rxbuf[1];
        if (cmd == 0x00u) {
            if (b != R_BAD) { rx_stray(bus, 3u); return; }
            bus->rx_expect = 4u;
        } else if (b == R_COND) {
            bus->rx_expect = 4u;
        } else if (bus->wait_cmd == CMD_READ) {
            bus->rx_expect = 8u;
        } else {
            bus->rx_expect = 4u;
        }
    }
    bus->rxbuf[n] = b;
    bus->rx_len = (uint8_t)(n + 1u);
    if (bus->rx_expect && bus->rx_len >= bus->rx_expect) reply_done(bus, now);
}

/* ---- step ---------------------------------------------------------------*/

static void move_check(ZdtBus *bus, uint32_t now)
{
    if (!bus->move_active || bus->move_done) return;
    uint8_t inside = 1u;
    for (uint8_t i = 0u; i < ZDT_BUS_WHEELS && inside; ++i) {
        if (!bus->move_start_have[i] || !bus->pos_have[i]) inside = 0u;
        else {
            const int64_t target = (int64_t)bus->move_start[i] + bus->move_counts[i];
            const int64_t delta = (int64_t)bus->pos_counts[i] - target;
            if (delta < -(int64_t)bus->cfg.move_tol_counts ||
                delta > (int64_t)bus->cfg.move_tol_counts) inside = 0u;
        }
    }
    if (!inside) { bus->move_enter_ms = 0u; return; }
    if (!bus->move_enter_ms) { bus->move_enter_ms = now; return; }
    if (now - bus->move_enter_ms >= bus->cfg.move_settle_ms) bus->move_done = 1u;
}

size_t ZdtBus_Step(ZdtBus *bus, uint32_t now_ms, const uint8_t *rx, size_t rx_bytes,
                   uint8_t *tx, size_t tx_capacity)
{
    bus->last_seen_ms = now_ms;
    for (size_t i = 0u; i < rx_bytes; ++i) rx_byte(bus, rx[i], now_ms);
    if (bus->waiting && now_ms - bus->wait_ms >= bus->cfg.reply_timeout_ms) {
        bus->stats.timeouts++;
        bus->waiting = 0u;
        bus->rx_len = 0u;
        bus->rx_expect = 0u;
        bus->next_send_ms = now_ms;
    }
    move_check(bus, now_ms);

    if (bus->round_active && bus->act_idx >= bus->act_count && !bus->waiting) {
        bus->round_active = 0u;
        bus->stats.cycles++;
        if (now_ms - bus->round_start_ms > bus->cfg.period_ms) bus->stats.overruns++;
    }
    if (!bus->round_active && now_ms - bus->round_start_ms >= bus->cfg.period_ms) {
        bus->round_start_ms = now_ms;
        bus->act_count = build_round(bus);
        bus->act_idx = 0u;
        bus->round_active = 1u;
    }
    if (bus->round_active && bus->act_idx < bus->act_count && !bus->waiting &&
        (int32_t)(now_ms - bus->next_send_ms) >= 0) {
        uint8_t frame[ZDT_BUS_FRAME_MAX];
        const ZdtBusAction *act = &bus->acts[bus->act_idx];
        const size_t len = frame_for(bus, act, frame);
        if (!len) {
            ++bus->act_idx;             /* unencodable input (e.g. NaN rpm): skip, don't stall */
        } else if (len <= tx_capacity) {
            uint8_t addr = 0u, cmd = 0u;
            ++bus->act_idx;
            if (reply_of(bus, act, &addr, &cmd)) {
                bus->waiting = 1u;
                bus->wait_addr = addr;
                bus->wait_cmd = cmd;
                bus->wait_ms = now_ms;
                bus->rx_len = 0u;
                bus->rx_expect = 0u;
            } else {
                bus->next_send_ms = now_ms + 1u;   /* 1 ms gap after an unanswered frame */
            }
            memcpy(tx, frame, len);
            return len;
        }
    }
    return 0u;
}

bool ZdtBus_Read(ZdtBus *bus, WheelSample *out)
{
    /* Staleness is judged against the newest Step time (Read takes no clock). */
    for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) {
        if (!bus->fresh[i]) return false;     /* not newer than the last delivered set */
        if (bus->last_seen_ms - bus->pos_ms[i] > bus->cfg.feedback_timeout_ms) return false;
    }
    uint32_t newest = bus->pos_ms[0];
    for (uint8_t i = 1u; i < ZDT_BUS_WHEELS; ++i)
        if (bus->pos_ms[i] > newest) newest = bus->pos_ms[i];
    out->ms = newest;
    for (uint8_t i = 0u; i < ZDT_BUS_WHEELS; ++i) {
        out->pulses[i] = bus->pos_counts[i] * bus->cfg.sign[i];
        bus->fresh[i] = 0u;
    }
    out->move_id = bus->move_id;
    out->move_done = bus->move_done != 0u;
    return true;
}

const ZdtBusStats *ZdtBus_Stats(const ZdtBus *bus) { return &bus->stats; }
