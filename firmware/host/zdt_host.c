/* ctypes glue over zdt_bus (driver) and zdt_sim (model) for tests and bench
 * tools. Scalar arguments only — no struct layout crossing the boundary. */
#include "drivers/zdt_bus.h"
#include "zdt_sim.h"
#include <string.h>

static ZdtBus bus;
static ZdtBusConfig bus_cfg;
static ZdtSim sim;
static ZdtSimConfig sim_cfg;

int Zdt_BusInit(const uint8_t address[4], const int8_t sign[4], uint8_t accel,
                uint8_t ack, uint8_t sync, uint32_t period_ms,
                uint32_t reply_timeout_ms, uint32_t feedback_timeout_ms,
                uint32_t counts_per_rev, uint32_t steps_per_rev,
                uint32_t move_rpm, uint32_t move_settle_ms, uint32_t move_tol_counts,
                uint32_t now_ms)
{
    ZdtBus_DefaultConfig(&bus_cfg);
    memcpy(bus_cfg.address, address, 4u);
    memcpy(bus_cfg.sign, sign, 4u);
    bus_cfg.accel = accel;
    bus_cfg.ack = ack;
    bus_cfg.sync = sync;
    bus_cfg.period_ms = (uint16_t)period_ms;
    bus_cfg.reply_timeout_ms = (uint16_t)reply_timeout_ms;
    bus_cfg.feedback_timeout_ms = (uint16_t)feedback_timeout_ms;
    bus_cfg.counts_per_rev = counts_per_rev;
    bus_cfg.steps_per_rev = steps_per_rev;
    bus_cfg.move_rpm = (uint16_t)move_rpm;
    bus_cfg.move_settle_ms = (uint16_t)move_settle_ms;
    bus_cfg.move_tol_counts = move_tol_counts;
    memset(&bus, 0, sizeof(bus));
    return ZdtBus_Init(&bus, &bus_cfg, now_ms) ? 1 : 0;
}

void Zdt_BusSetRpm(const float rpm[4]) { ZdtBus_SetRpm(&bus, rpm); }
int Zdt_BusMoveRel(const int32_t counts[4], uint32_t move_id)
{
    return ZdtBus_MoveRel(&bus, counts, move_id) ? 1 : 0;
}
void Zdt_BusEnable(int on) { ZdtBus_Enable(&bus, on != 0); }

size_t Zdt_BusStep(uint32_t now_ms, const uint8_t *rx, size_t rx_len,
                   uint8_t *tx, size_t capacity)
{
    return ZdtBus_Step(&bus, now_ms, rx, rx_len, tx, capacity);
}

int Zdt_BusRead(uint32_t *ms, int32_t pulses[4], uint32_t *move_id, int *move_done)
{
    WheelSample s;
    if (!ZdtBus_Read(&bus, &s)) return 0;
    *ms = s.ms;
    memcpy(pulses, s.pulses, sizeof(s.pulses));
    *move_id = s.move_id;
    *move_done = s.move_done;
    return 1;
}

void Zdt_BusStats(uint32_t out[7])
{
    const ZdtBusStats *s = ZdtBus_Stats(&bus);
    out[0] = s->cycles; out[1] = s->overruns; out[2] = s->timeouts;
    out[3] = s->stray; out[4] = s->replies; out[5] = s->errors;
    out[6] = s->last_set_ms;
}

int Zdt_SimInit(const uint8_t address[4], uint8_t ack_writes, uint8_t silent_addr,
                uint32_t drop_every, uint8_t enabled, const int32_t position[4],
                double now_us)
{
    ZdtSim_DefaultConfig(&sim_cfg);
    memcpy(sim_cfg.address, address, 4u);
    sim_cfg.ack_writes = ack_writes;
    sim_cfg.silent_addr = silent_addr;
    sim_cfg.drop_every = (uint16_t)drop_every;
    sim_cfg.enabled = enabled;
    memcpy(sim_cfg.position, position, sizeof(sim_cfg.position));
    memset(&sim, 0, sizeof(sim));
    ZdtSim_Init(&sim, &sim_cfg, now_us);
    return 1;
}

void Zdt_SimFeed(const uint8_t *data, size_t n, double first_byte_us)
{
    ZdtSim_Feed(&sim, data, n, first_byte_us);
}
void Zdt_SimAdvance(double now_us) { ZdtSim_Advance(&sim, now_us); }
size_t Zdt_SimPoll(double now_us, uint8_t *out, size_t cap)
{
    return ZdtSim_Poll(&sim, now_us, out, cap);
}
double Zdt_SimRpm(int wheel) { return ZdtSim_Rpm(&sim, wheel); }
int32_t Zdt_SimPosition(int wheel) { return ZdtSim_Position(&sim, wheel); }
int Zdt_SimFlags(int wheel) { return ZdtSim_Flags(&sim, wheel); }
void Zdt_SimSet(int wheel, int enabled, int32_t position, double rpm)
{
    sim.m[wheel].enabled = (uint8_t)enabled;
    sim.m[wheel].pos = position;
    sim.m[wheel].rpm = rpm;
    sim.m[wheel].rpm_target = rpm;
}
