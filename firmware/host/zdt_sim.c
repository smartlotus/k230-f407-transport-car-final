/* Host model of the ZDT wheel motor bus; docs/contracts/zdt-bus.md section 4.
 * Unverified model — the numbers come from the contract's RECALLED frames.
 *
 * Wire timing: ZdtSim_Feed takes the time the request's FIRST byte hits the
 * wire; its last byte begins at first + (n-1) * byte_us. A queued reply's
 * first byte occupies the wire starting one byte-time after that, so reply
 * byte k completes at first + (n + k + 1) * byte_us. */
#include "zdt_sim.h"
#include <math.h>
#include <string.h>

#define TAIL       0x6Bu
#define CMD_SPEED  0xF6u
#define CMD_POS    0xFDu
#define CMD_ENA    0xF3u
#define CMD_STOP   0xFEu
#define CMD_SYNC   0xFFu
#define CMD_RPOS   0x36u
#define CMD_RFLAG  0x3Au
#define CMD_RVER   0x1Fu
#define CMD_RPARAM 0x42u
#define R_OK       0x02u
#define R_BAD      0xEEu
#define COUNTS_PER_REV 65536.0
#define STEPS_PER_REV   3200.0
#define RPM_US       (COUNTS_PER_REV / 60000000.0)   /* counts per rpm per us */

void ZdtSim_DefaultConfig(ZdtSimConfig *out)
{
    memset(out, 0, sizeof(*out));
    for (uint8_t i = 0u; i < 4u; ++i) out->address[i] = (uint8_t)(i + 1u);
    out->ack_writes = 0u;
    out->enabled = 1u;
    out->byte_us = 868.055 / 10.0;      /* 10 bit-times at 115200 baud */
}

void ZdtSim_Init(ZdtSim *sim, const ZdtSimConfig *cfg, double now_us)
{
    memset(sim, 0, sizeof(*sim));
    sim->cfg = *cfg;
    sim->byte_us = cfg->byte_us > 0.0 ? cfg->byte_us : 868.055 / 10.0;
    sim->now_us = now_us;
    sim->tx_free_us = now_us;
    for (int i = 0; i < 4; ++i) {
        sim->m[i].pos = cfg->position[i];
        sim->m[i].enabled = cfg->enabled;
    }
}

static int wheel_of(const ZdtSim *sim, uint8_t addr)
{
    for (int i = 0; i < 4; ++i) if (sim->cfg.address[i] == addr) return i;
    return -1;
}

/* ---- request framing -----------------------------------------------------*/

static size_t request_len(uint8_t cmd)
{
    switch (cmd) {
    case CMD_SPEED: return 8u;
    case CMD_POS: return 13u;
    case CMD_ENA: return 6u;
    case CMD_STOP: return 5u;
    case CMD_SYNC: return 4u;
    case CMD_RPOS: case CMD_RFLAG: case CMD_RVER: return 3u;
    case CMD_RPARAM: return 4u;
    default: return 0u;
    }
}

static void queue_reply(ZdtSim *sim, const uint8_t *buf, uint8_t len, double req_first_us)
{
    if (sim->q_count >= 8u) return;
    /* one byte-time after the request's last byte, and behind any queued reply */
    const size_t req_len = request_len(sim->rx_last_cmd);
    double start = req_first_us + req_len * sim->byte_us;
    if (start < sim->tx_free_us) start = sim->tx_free_us;
    uint8_t slot = (uint8_t)((sim->q_head + sim->q_count) % 8u);
    memcpy(sim->q[slot].buf, buf, len);
    sim->q[slot].len = len;
    sim->q[slot].start_us = start;
    sim->tx_free_us = start + len * sim->byte_us;
    ++sim->q_count;
}

static void ack(ZdtSim *sim, uint8_t addr, uint8_t cmd, double req_first_us)
{
    if (!sim->cfg.ack_writes) return;
    const uint8_t r[4] = {addr, cmd, R_OK, TAIL};
    queue_reply(sim, r, 4u, req_first_us);
}

static void speed(ZdtMotor *m, int dir_byte, uint16_t rpm, uint8_t accel, uint8_t sync)
{
    const double target = (double)rpm * (dir_byte ? 1.0 : -1.0);
    if (sync) {
        m->pend_speed = 1u;
        m->pend_rpm = target;
        m->pend_accel = accel;
    } else {
        m->rpm_target = target;
        m->accel = accel;
        m->move_active = 0u;
        m->in_position = 0u;
        if (!accel) m->rpm = target;
    }
}

static void apply_move(ZdtMotor *m, int32_t pulses, uint16_t rpm, uint8_t accel)
{
    m->move_remaining = (double)pulses * (COUNTS_PER_REV / STEPS_PER_REV);
    m->move_rpm = rpm ? (double)rpm : 60.0;
    m->move_active = 1u;
    m->in_position = 0u;
    m->rpm_target = 0.0;
    m->accel = accel;
    if (!accel) m->rpm = m->move_remaining > 0.0 ? m->move_rpm :
                       m->move_remaining < 0.0 ? -m->move_rpm : 0.0;
}

static void command(ZdtSim *sim, const uint8_t *f, double req_first_us)
{
    ++sim->rx_frames;
    const uint8_t addr = f[0], cmd = f[1];
    sim->rx_last_cmd = cmd;
    if (addr == 0u) {
        if (cmd == CMD_SYNC)                        /* broadcast trigger: no reply */
            for (int i = 0; i < 4; ++i) {
                ZdtMotor *m = &sim->m[i];
                if (m->pend_speed) {
                    m->rpm_target = m->pend_rpm;
                    m->accel = m->pend_accel;
                    m->move_active = 0u;
                    m->in_position = 0u;
                    if (!m->pend_accel) m->rpm = m->pend_rpm;
                    m->pend_speed = 0u;
                }
                if (m->pend_move) {
                    apply_move(m, m->pend_pulses, m->pend_move_rpm, m->pend_move_accel);
                    m->pend_move = 0u;
                }
            }
        return;
    }
    const int w = wheel_of(sim, addr);
    if (w < 0) { ++sim->rx_bad; return; }
    ZdtMotor *m = &sim->m[w];
    const uint8_t silent = sim->cfg.silent_addr == addr;
    uint8_t r[24];
    switch (cmd) {
    case CMD_SPEED: {
        const uint16_t rpm = (uint16_t)(((uint16_t)f[3] << 8) | f[4]);
        speed(m, f[2], rpm, f[5], f[6]);
        if (!silent) ack(sim, addr, cmd, req_first_us);
        break;
    }
    case CMD_POS: {
        const uint32_t mag = (uint32_t)f[6] << 24 | (uint32_t)f[7] << 16 |
                             (uint32_t)f[8] << 8 | f[9];
        const int32_t pulses = f[2] ? (int32_t)mag : -(int32_t)mag;
        const uint16_t rpm = (uint16_t)(((uint16_t)f[3] << 8) | f[4]);
        if (f[11]) {                                  /* sync flag buffers the move */
            m->pend_pulses = pulses; m->pend_move_rpm = rpm;
            m->pend_move_accel = f[5]; m->pend_move = 1u;
        } else {
            apply_move(m, pulses, rpm, f[5]);
        }
        if (!silent) ack(sim, addr, cmd, req_first_us);
        break;
    }
    case CMD_ENA:
        m->enabled = f[3] != 0u;
        if (!m->enabled) {
            m->rpm = 0.0; m->rpm_target = 0.0;
            m->move_active = 0u; m->in_position = 0u;
        }
        if (!silent) ack(sim, addr, cmd, req_first_us);
        break;
    case CMD_STOP:
        m->rpm = 0.0; m->rpm_target = 0.0; m->move_active = 0u;
        if (!silent) ack(sim, addr, cmd, req_first_us);
        break;
    case CMD_RPOS: {
        const long long p = (long long)sim->m[w].pos;
        const uint32_t mag = (uint32_t)(p < 0 ? -p : p);
        r[0] = addr; r[1] = CMD_RPOS; r[2] = p < 0 ? 1u : 0u;
        r[3] = (uint8_t)(mag >> 24); r[4] = (uint8_t)(mag >> 16);
        r[5] = (uint8_t)(mag >> 8); r[6] = (uint8_t)mag; r[7] = TAIL;
        if (!silent) queue_reply(sim, r, 8u, req_first_us);
        break;
    }
    case CMD_RFLAG:
        r[0] = addr; r[1] = CMD_RFLAG;
        r[2] = (uint8_t)(m->enabled | (m->in_position ? 2u : 0u));
        r[3] = TAIL;
        if (!silent) queue_reply(sim, r, 4u, req_first_us);
        break;
    case CMD_RVER:
        r[0] = addr; r[1] = CMD_RVER; r[2] = 5u; r[3] = 7u; r[4] = 1u; r[5] = 0u;
        r[6] = TAIL;
        if (!silent) queue_reply(sim, r, 7u, req_first_us);
        break;
    case CMD_RPARAM: {
        /* A plausible parameter dump; real firmware varies (RECALLED). */
        r[0] = addr; r[1] = CMD_RPARAM;
        for (int i = 0; i < 12; ++i) r[2 + i] = (uint8_t)(i + 1u);
        r[14] = TAIL;
        if (!silent) queue_reply(sim, r, 15u, req_first_us);
        break;
    }
    default:
        r[0] = addr; r[1] = 0x00u; r[2] = R_BAD; r[3] = TAIL;
        if (!silent) queue_reply(sim, r, 4u, req_first_us);
        break;
    }
}

void ZdtSim_Feed(ZdtSim *sim, const uint8_t *data, size_t n, double first_byte_us)
{
    for (size_t i = 0u; i < n; ++i) {
        const uint8_t b = data[i];
        if (sim->rx_len == 0u) {
            /* a frame starts with an address (0 broadcast or a motor's) */
            if (b != 0u && wheel_of(sim, b) < 0) { ++sim->rx_bad; continue; }
            sim->rx_buf[0] = b;
            sim->rx_len = 1u;
            continue;
        }
        if (sim->rx_len == 1u) {
            if (!request_len(b)) { ++sim->rx_bad; sim->rx_len = 0u; continue; }
            sim->rx_buf[1] = b;
            sim->rx_len = 2u;
            continue;
        }
        sim->rx_buf[sim->rx_len] = b;
        ++sim->rx_len;
        const size_t len = request_len(sim->rx_buf[1]);
        if (sim->rx_len >= len) {
            if (sim->rx_buf[len - 1u] == TAIL) command(sim, sim->rx_buf, first_byte_us);
            else ++sim->rx_bad;
            sim->rx_len = 0u;
        }
    }
}

/* ---- dynamics -------------------------------------------------------------*/

void ZdtSim_Advance(ZdtSim *sim, double now_us)
{
    const double dt = now_us - sim->now_us;
    if (dt <= 0.0) { sim->now_us = now_us; return; }
    for (int i = 0; i < 4; ++i) {
        ZdtMotor *m = &sim->m[i];
        if (!m->enabled) { m->rpm = 0.0; continue; }
        const double rate = m->accel ? 1.0 / ((256.0 - m->accel) * 50.0) : 1e9; /* rpm per us */
        if (m->move_active) {
            /* trapezoid: cap the speed so the move can still stop inside its target */
            const double dir = m->move_remaining >= 0.0 ? 1.0 : -1.0;
            double cap = sqrt(2.0 * rate * fabs(m->move_remaining) / RPM_US);
            if (cap > m->move_rpm) cap = m->move_rpm;
            m->rpm_target = dir * cap;
        }
        if (m->rpm < m->rpm_target)
            m->rpm = (m->rpm + rate * dt < m->rpm_target) ? m->rpm + rate * dt : m->rpm_target;
        else if (m->rpm > m->rpm_target)
            m->rpm = (m->rpm - rate * dt > m->rpm_target) ? m->rpm - rate * dt : m->rpm_target;
        const double moved = m->rpm * RPM_US * dt;
        m->pos += moved;
        if (m->move_active) {
            const double before = m->move_remaining;
            m->move_remaining -= moved;
            const double rem = m->move_remaining;
            const uint8_t crossed = (before < 0.0) != (rem < 0.0);
            if (crossed || (fabs(rem) < 1.0 && fabs(m->rpm) < 0.5)) {
                m->pos -= rem;                  /* clamp exactly onto the target */
                m->move_remaining = 0.0;
                m->rpm = 0.0;
                m->rpm_target = 0.0;
                m->move_active = 0u;
                m->in_position = 1u;
            }
        }
    }
    sim->now_us = now_us;
}

size_t ZdtSim_Poll(ZdtSim *sim, double now_us, uint8_t *out, size_t cap)
{
    size_t n = 0u;
    while (sim->q_count && n < cap) {
        const uint8_t slot = sim->q_head;
        /* byte k completes at start + (k + 1) * byte_us */
        int complete = (int)((now_us - sim->q[slot].start_us) / sim->byte_us);
        if (complete <= 0) break;
        if (complete > sim->q[slot].len) complete = sim->q[slot].len;
        for (int i = 0; i < complete && n < cap; ++i) {
            ++sim->drop_seq;
            if (sim->cfg.drop_every && sim->drop_seq % sim->cfg.drop_every == 0u)
                continue;                       /* the byte never made it onto the wire */
            out[n++] = sim->q[slot].buf[i];
        }
        if (complete >= sim->q[slot].len) {
            sim->q_head = (uint8_t)((sim->q_head + 1u) % 8u);
            --sim->q_count;
        } else {
            /* partial drain: the emitted prefix is gone, the wire keeps the rest */
            memmove(sim->q[slot].buf, sim->q[slot].buf + complete,
                    (size_t)(sim->q[slot].len - complete));
            sim->q[slot].len = (uint8_t)(sim->q[slot].len - complete);
            sim->q[slot].start_us += complete * sim->byte_us;
            break;
        }
    }
    return n;
}

double ZdtSim_Rpm(const ZdtSim *sim, int w) { return sim->m[w].rpm; }
int32_t ZdtSim_Position(const ZdtSim *sim, int w) { return (int32_t)sim->m[w].pos; }
uint8_t ZdtSim_Flags(const ZdtSim *sim, int w)
{
    return (uint8_t)(sim->m[w].enabled | (sim->m[w].in_position ? 2u : 0u));
}
