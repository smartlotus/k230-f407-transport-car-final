#include "telemetry.h"
#include <string.h>

/* Encoder for telemetry contract v1. All formatting is hand-rolled: integers and
 * hex by small appenders, floats as IEEE-754 bit patterns, never float printf.
 * The caller owns the encode buffer; it must hold the contract's worst case
 * (8 gyro samples, 512 vision + 512 radar bytes -> ~4.4 KB of frames). An
 * overflow drops the step and feeds the X accounting. */

/* ---- small appenders ---------------------------------------------------- */

typedef struct {
    uint8_t *buf;
    size_t len, cap;
    uint32_t crc;       /* CRC-32 state, fed only while crc_on */
    bool crc_on;
} Sink;

static void sk_putc(Sink *s, char c)
{
    if (s->crc_on) {
        uint32_t crc = s->crc ^ (uint8_t)c;
        for (unsigned i = 0; i < 8u; ++i)
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
        s->crc = crc;
    }
    if (s->len < s->cap) s->buf[s->len] = (uint8_t)c;
    ++s->len;
}

static void sk_str(Sink *s, const char *text)
{
    while (*text) sk_putc(s, *text++);
}

static void sk_u32(Sink *s, uint32_t v)
{
    char tmp[10];
    unsigned n = 0;
    do { tmp[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) sk_putc(s, tmp[--n]);
}

static void sk_i32(Sink *s, int32_t v)
{
    if (v < 0) {
        sk_putc(s, '-');
        sk_u32(s, 0u - (uint32_t)v);
    } else {
        sk_u32(s, (uint32_t)v);
    }
}

static void sk_hex(Sink *s, uint32_t v, unsigned digits)
{
    static const char digits_hex[] = "0123456789ABCDEF";
    for (unsigned i = digits; i-- > 0u;)
        sk_putc(s, digits_hex[(v >> (i * 4u)) & 0xFu]);
}

static void sk_f32(Sink *s, float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    sk_hex(s, u, 8u);
}

static void sk_bytehex(Sink *s, const uint8_t *data, size_t size)
{
    static const char digits_hex[] = "0123456789ABCDEF";
    for (size_t i = 0; i < size; ++i) {
        sk_putc(s, digits_hex[data[i] >> 4]);
        sk_putc(s, digits_hex[data[i] & 0xFu]);
    }
}

/* ---- CRCs ---------------------------------------------------------------- */

/* CRC-16/CCITT-FALSE, same construction as radar/Radar.c crc16. */
static uint16_t crc16_update(uint16_t crc, const uint8_t *data, size_t size)
{
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (unsigned b = 0; b < 8u; ++b)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}

/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), for the O frame's record of
 * the bytes handed to the vision/radar write ports. */
uint16_t Telemetry_Crc16(const uint8_t *data, size_t size)
{
    return crc16_update(0xFFFFu, data, size);
}

/* CRC-32 as zlib.crc32: reflected poly 0xEDB88320, init/xorout 0xFFFFFFFF. The
 * sink keeps the pre-final-xor state; callers xor 0xFFFFFFFF on read. */

/* ---- frame helpers -------------------------------------------------------- */

static size_t frame_open(Sink *s, char type)
{
    const size_t dollar = s->len;
    sk_putc(s, '$');
    sk_putc(s, 'T');
    sk_putc(s, ',');
    sk_putc(s, type);
    sk_putc(s, ',');
    return dollar;
}

static void frame_close(Sink *s, size_t dollar)
{
    uint8_t x = 0;
    const size_t end = s->len < s->cap ? s->len : s->cap;
    for (size_t i = dollar + 1u; i < end; ++i) x ^= s->buf[i];
    sk_putc(s, '*');
    sk_hex(s, x, 2u);
    sk_putc(s, '\n');
}

static void field_sep(Sink *s, bool *first)
{
    if (!*first) sk_putc(s, ',');
    *first = false;
}

/* ---- encoder state --------------------------------------------------------- */

typedef struct {
    uint32_t applied_id;
    uint32_t yaw, lift, slide, gap;    /* float bit patterns */
    uint32_t flags;
} PrevA;

typedef struct {
    uint32_t id;
    uint32_t axes;
    uint32_t yaw, lift, slide, gap;
    uint32_t close;
} PrevC;

typedef struct {
    uint32_t state, stop, flags, loc, mission, mission_fault;
    uint32_t stage, waypoint, operation, follow_state, grip_stage, grip_fault;
} PrevS;

static bool have_prev_a, have_prev_c, have_prev_s;
static PrevA prev_a;
static PrevC prev_c;
static PrevS prev_s;
static uint32_t pending_frames, pending_bytes;
static uint32_t port_mask;

void Telemetry_Init(uint32_t mask)
{
    have_prev_a = have_prev_c = have_prev_s = false;
    memset(&prev_a, 0, sizeof(prev_a));
    memset(&prev_c, 0, sizeof(prev_c));
    memset(&prev_s, 0, sizeof(prev_s));
    pending_frames = pending_bytes = 0;
    port_mask = mask;
}

void Telemetry_PortResult(bool accepted, uint32_t frames, uint32_t bytes)
{
    if (accepted) {
        pending_frames = 0;
        pending_bytes = 0;
    } else {
        pending_frames += frames;
        pending_bytes += bytes;
    }
}

/* ---- S frame --------------------------------------------------------------- */

static uint32_t status_flags(const CarStatus *st)
{
    uint32_t f = 0;
    if (st->time_up) f |= 1u;
    if (st->stationary) f |= 2u;
    if (st->wheels_still) f |= 4u;
    if (st->slip) f |= 8u;
    if (st->motion_allowed) f |= 16u;
    if (st->motors_enabled) f |= 32u;
    if (st->route_ready) f |= 64u;
    if (st->vision_alive) f |= 128u;
    if (st->vision_mode_confirmed) f |= 256u;
    if (st->may_hold) f |= 512u;
    if (st->holding) f |= 1024u;
    if (st->bias_ready) f |= 2048u;
    return f;
}

static void s_task(Sink *s, const CarStatus *st)
{
    char task[16];
    unsigned n = 0;
    while (n < sizeof(task) - 1u && st->task[n] &&
           (unsigned char)st->task[n] >= 0x20u && (unsigned char)st->task[n] <= 0x7Eu) {
        task[n] = st->task[n];
        ++n;
    }
    task[n] = '\0';
    if (!n) sk_putc(s, '-');
    else sk_str(s, task);
}

static uint32_t f32_bits(float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

/* The S field text: everything between "S,<step>," and "*". Emitted twice per
 * step at level 2 (once crc-only for O.status_crc, once for real) and once at
 * level 1 when the frame is due. Order follows docs/contracts/telemetry.md;
 * now_ms is appended last (contract gap filled in M1-7). */
static void emit_s_fields(Sink *s, const CarStatus *st)
{
    bool first = true;
    const uint32_t flags = status_flags(st);
#define SF_INT(expr) do { field_sep(s, &first); sk_u32(s, (uint32_t)(expr)); } while (0)
#define SF_F32(expr) do { field_sep(s, &first); sk_f32(s, (expr)); } while (0)
    SF_INT(st->state); SF_INT(st->stop); SF_INT(st->zone); SF_INT(st->round_id);
    SF_INT(st->elapsed_ms); SF_INT(st->idle_ms); SF_INT(flags);
    SF_INT(st->loc);
    SF_F32(st->pose.x_mm); SF_F32(st->pose.y_mm); SF_F32(st->pose.yaw_rad);
    SF_F32(st->sigma_major_mm); SF_F32(st->sigma_yaw_rad); SF_F32(st->gyro_bias);
    SF_F32(st->speed_limit_mm_s);
    SF_F32(st->twist.vx_mm_s); SF_F32(st->twist.vy_mm_s); SF_F32(st->twist.yaw_rate_rad_s);
    SF_F32(st->lane_clearance_mm);
    SF_INT(st->radar); SF_INT(st->failed_stage); SF_INT(st->grid_count);
    SF_INT(st->turn_fallbacks);
    SF_INT(st->scan.mode); SF_INT(st->scan.station); SF_INT(st->scan.target_id);
    SF_INT(st->vision_accepted); SF_INT(st->vision_rejected); SF_INT(st->feature_frames);
    SF_INT(st->mission); SF_INT(st->mission_fault); SF_INT(st->stage);
    SF_INT(st->waypoint); SF_INT(st->operation);
    SF_INT(st->transfer.id); SF_INT(st->transfer.station); SF_INT(st->transfer.batch);
    SF_INT(st->transfer.color); SF_INT(st->transfer.slot); SF_INT(st->transfer.layer);
    SF_INT(st->transfer.pick); SF_INT(st->transfer.carrier);
    SF_F32(st->base_target.x_mm); SF_F32(st->base_target.y_mm);
    SF_F32(st->base_target.yaw_deg);
    SF_INT(st->grip_stage); SF_INT(st->grip_fault);
    for (unsigned i = 0; i < 3u; ++i) SF_INT(st->cargo[i]);
    for (unsigned i = 0; i < 3u; ++i) SF_INT(st->process[i]);
    for (unsigned i = 0; i < 3u; ++i) SF_INT(st->buffer[i]);
    for (unsigned i = 0; i < 3u; ++i) SF_INT(st->buffer_layers[i]);
    field_sep(s, &first); s_task(s, st);
    SF_INT(st->drill); SF_INT(st->follow_state); SF_INT(st->follow_reached);
    SF_INT(st->now_ms);
    SF_INT(st->loc_mode); SF_INT(st->fix_pose); SF_INT(st->fix_point);
    SF_INT(st->fix_rejected); SF_INT(st->fix_dropped);
    SF_F32(st->fix_shift_mm);
    SF_INT(st->fix_edge);
    SF_INT(st->picks); SF_INT(st->places); SF_INT(st->selfcheck);
    SF_INT(st->launch); SF_INT(st->qr_search);
    SF_INT(st->radar_scans); SF_INT(st->route_scan);
#undef SF_INT
#undef SF_F32
}

static PrevS s_triggers(const CarStatus *st)
{
    PrevS t;
    memset(&t, 0, sizeof(t));
    t.state = st->state; t.stop = st->stop; t.flags = status_flags(st);
    t.loc = st->loc; t.mission = st->mission; t.mission_fault = st->mission_fault;
    t.stage = st->stage; t.waypoint = st->waypoint; t.operation = st->operation;
    t.follow_state = st->follow_state; t.grip_stage = st->grip_stage;
    t.grip_fault = st->grip_fault;
    return t;
}

static bool s_triggers_same(const PrevS *a, const PrevS *b)
{
    return a->state == b->state && a->stop == b->stop && a->flags == b->flags &&
           a->loc == b->loc && a->mission == b->mission &&
           a->mission_fault == b->mission_fault && a->stage == b->stage &&
           a->waypoint == b->waypoint && a->operation == b->operation &&
           a->follow_state == b->follow_state && a->grip_stage == b->grip_stage &&
           a->grip_fault == b->grip_fault;
}

/* ---- frame emitters -------------------------------------------------------- */

static void emit_h(Sink *s, const TelemetryStep *step, const CarConfig *config)
{
    const size_t d = frame_open(s, 'H');
    bool first = true;
    field_sep(s, &first); sk_u32(s, 1u);                 /* ver */
    field_sep(s, &first); sk_hex(s, config->config_id, 8u);
    field_sep(s, &first); sk_u32(s, config->telemetry_level);
    field_sep(s, &first); sk_u32(s, config->drill);
    field_sep(s, &first); sk_u32(s, port_mask);          /* ports bitmask */
    (void)step;
    frame_close(s, d);
}

static void emit_i(Sink *s, const TelemetryStep *step)
{
    const size_t d = frame_open(s, 'I');
    bool first = true;
    field_sep(s, &first); sk_u32(s, step->step);
    field_sep(s, &first); sk_u32(s, step->now_ms);
    field_sep(s, &first); sk_u32(s, step->buttons);
    field_sep(s, &first); sk_u32(s, step->wheel_ok ? 1u : 0u);
    field_sep(s, &first); sk_u32(s, step->wheel.ms);
    for (unsigned i = 0; i < 4u; ++i) {
        field_sep(s, &first); sk_i32(s, step->wheel.pulses[i]);
    }
    field_sep(s, &first); sk_u32(s, step->wheel.move_id);
    field_sep(s, &first); sk_u32(s, step->wheel.move_done ? 1u : 0u);
    field_sep(s, &first); sk_u32(s, step->arm_ok ? 1u : 0u);
    field_sep(s, &first); sk_u32(s, step->arm.ms);
    frame_close(s, d);
}

static void emit_a(Sink *s, const TelemetryStep *step)
{
    const size_t d = frame_open(s, 'A');
    bool first = true;
    const ArmFeedback *a = &step->arm;
    uint32_t flags = (a->valid ? 1u : 0u) | (a->moving ? 2u : 0u) |
                     (a->limit_fault ? 4u : 0u) | (a->contact ? 8u : 0u) |
                     (a->holding ? 16u : 0u);
    field_sep(s, &first); sk_u32(s, step->step);
    field_sep(s, &first); sk_u32(s, a->applied_id);
    field_sep(s, &first); sk_f32(s, a->actual.yaw_deg);
    field_sep(s, &first); sk_f32(s, a->actual.lift_mm);
    field_sep(s, &first); sk_f32(s, a->actual.slide_mm);
    field_sep(s, &first); sk_f32(s, a->actual.gap_mm);
    field_sep(s, &first); sk_u32(s, flags);
    frame_close(s, d);
}

static void emit_g(Sink *s, const TelemetryStep *step, unsigned index)
{
    const PoseImuSample *g = &step->gyro[index];
    const size_t d = frame_open(s, 'G');
    bool first = true;
    field_sep(s, &first); sk_u32(s, step->step);
    field_sep(s, &first); sk_u32(s, g->ms);
    field_sep(s, &first); sk_f32(s, g->ax_mps2);
    field_sep(s, &first); sk_f32(s, g->ay_mps2);
    field_sep(s, &first); sk_f32(s, g->yaw_rate_rad_s);
    field_sep(s, &first); sk_u32(s, g->stationary ? 1u : 0u);
    frame_close(s, d);
}

static void emit_vr(Sink *s, char type, const TelemetryStep *step,
                    const uint8_t *data, uint16_t size)
{
    for (uint16_t off = 0; off < size; off += 96u) {
        const unsigned rem = (unsigned)size - (unsigned)off;
        const uint16_t n = (uint16_t)(rem < 96u ? rem : 96u);
        const size_t d = frame_open(s, type);
        bool first = true;
        field_sep(s, &first); sk_u32(s, step->step);
        field_sep(s, &first); sk_bytehex(s, data + off, n);
        frame_close(s, d);
    }
}

static void emit_e(Sink *s, const TelemetryStep *step)
{
    const size_t d = frame_open(s, 'E');
    bool first = true;
    const ManipEvidence *e = &step->sense;
    const uint32_t flags = step->sense_ok
        ? ((e->aligned ? 1u : 0u) | (e->placement_confirmed ? 2u : 0u)) : 0u;
    field_sep(s, &first); sk_u32(s, step->step);
    field_sep(s, &first); sk_u32(s, step->sense_ok ? 1u : 0u);
    field_sep(s, &first); sk_u32(s, step->sense_ok ? e->target_id : 0u);
    field_sep(s, &first); sk_u32(s, step->sense_ok ? e->target_frame_id : 0u);
    field_sep(s, &first); sk_u32(s, step->sense_ok ? e->alignment_frame_id : 0u);
    field_sep(s, &first); sk_u32(s, step->sense_ok ? e->target_camera_id : 0u);
    field_sep(s, &first); sk_u32(s, step->sense_ok ? e->alignment_camera_id : 0u);
    field_sep(s, &first); sk_f32(s, step->sense_ok ? e->target.yaw_deg : 0.0f);
    field_sep(s, &first); sk_f32(s, step->sense_ok ? e->target.lift_mm : 0.0f);
    field_sep(s, &first); sk_f32(s, step->sense_ok ? e->target.slide_mm : 0.0f);
    field_sep(s, &first); sk_f32(s, step->sense_ok ? e->target.gap_mm : 0.0f);
    field_sep(s, &first); sk_u32(s, step->sense_ok ? e->checked_transfer : 0u);
    field_sep(s, &first); sk_u32(s, flags);
    frame_close(s, d);
}

static void emit_o(Sink *s, const TelemetryStep *step, uint32_t status_crc)
{
    const size_t d = frame_open(s, 'O');
    bool first = true;
    field_sep(s, &first); sk_u32(s, step->step);
    field_sep(s, &first); sk_u32(s, step->calls);
    field_sep(s, &first); sk_u32(s, step->wheel_kind);
    for (unsigned i = 0; i < 4u; ++i) {
        field_sep(s, &first);
        if (step->wheel_kind == 2u) sk_i32(s, step->rel_pulses[i]);
        else sk_f32(s, step->wheel_kind == 1u ? step->rpm[i] : 0.0f);
    }
    field_sep(s, &first); sk_u32(s, step->wheel_kind == 2u ? step->rel_move_id : 0u);
    field_sep(s, &first); sk_u32(s, step->vision_out_len);
    field_sep(s, &first); sk_hex(s, step->vision_out_crc, 4u);
    field_sep(s, &first); sk_u32(s, step->radar_out_len);
    field_sep(s, &first); sk_hex(s, step->radar_out_crc, 4u);
    field_sep(s, &first); sk_hex(s, status_crc, 8u);
    frame_close(s, d);
}

static void emit_c(Sink *s, const TelemetryStep *step)
{
    const size_t d = frame_open(s, 'C');
    bool first = true;
    const ArmCommand *c = &step->arm_cmd;
    field_sep(s, &first); sk_u32(s, step->step);
    field_sep(s, &first); sk_u32(s, c->id);
    field_sep(s, &first); sk_u32(s, c->axes);
    field_sep(s, &first); sk_f32(s, c->target.yaw_deg);
    field_sep(s, &first); sk_f32(s, c->target.lift_mm);
    field_sep(s, &first); sk_f32(s, c->target.slide_mm);
    field_sep(s, &first); sk_f32(s, c->target.gap_mm);
    field_sep(s, &first); sk_u32(s, c->close_until_contact ? 1u : 0u);
    frame_close(s, d);
}

static PrevA a_content(const TelemetryStep *step)
{
    const ArmFeedback *a = &step->arm;
    PrevA p;
    memset(&p, 0, sizeof(p));
    p.applied_id = a->applied_id;
    p.yaw = f32_bits(a->actual.yaw_deg);
    p.lift = f32_bits(a->actual.lift_mm);
    p.slide = f32_bits(a->actual.slide_mm);
    p.gap = f32_bits(a->actual.gap_mm);
    p.flags = (a->valid ? 1u : 0u) | (a->moving ? 2u : 0u) |
              (a->limit_fault ? 4u : 0u) | (a->contact ? 8u : 0u) |
              (a->holding ? 16u : 0u);
    return p;
}

static bool a_same(const PrevA *a, const PrevA *b)
{
    return a->applied_id == b->applied_id && a->yaw == b->yaw &&
           a->lift == b->lift && a->slide == b->slide && a->gap == b->gap &&
           a->flags == b->flags;
}

static PrevC c_content(const TelemetryStep *step)
{
    const ArmCommand *c = &step->arm_cmd;
    PrevC p;
    memset(&p, 0, sizeof(p));
    p.id = c->id; p.axes = c->axes;
    p.yaw = f32_bits(c->target.yaw_deg);
    p.lift = f32_bits(c->target.lift_mm);
    p.slide = f32_bits(c->target.slide_mm);
    p.gap = f32_bits(c->target.gap_mm);
    p.close = c->close_until_contact ? 1u : 0u;
    return p;
}

static bool c_same(const PrevC *a, const PrevC *b)
{
    return a->id == b->id && a->axes == b->axes && a->yaw == b->yaw &&
           a->lift == b->lift && a->slide == b->slide && a->gap == b->gap &&
           a->close == b->close;
}

/* ---- entry point ------------------------------------------------------------ */

size_t Telemetry_Encode(const TelemetryStep *step, const CarStatus *status,
                        const CarConfig *config, uint8_t *out, size_t capacity,
                        uint16_t *frame_count,
                        uint32_t *dropped_frames, uint32_t *dropped_bytes)
{
    Sink s;
    uint16_t frames = 0;
    const uint8_t level = config->telemetry_level;

    *frame_count = 0;
    *dropped_frames = 0;
    *dropped_bytes = 0;
    if (!level || !out) return 0;

    s.buf = out;
    s.len = 0;
    s.cap = capacity;
    s.crc = 0xFFFFFFFFu;
    s.crc_on = false;

    /* status_crc covers the S field text regardless of whether S is emitted. */
    uint32_t status_crc = 0;
    if (level >= 2u) {
        Sink crc_sink = {NULL, 0, 0, 0xFFFFFFFFu, true};
        emit_s_fields(&crc_sink, status);
        status_crc = crc_sink.crc ^ 0xFFFFFFFFu;
    }

    const bool h_due = step->step == 1u || step->step % 500u == 1u;
    if (level >= 1u && h_due) {
        emit_h(&s, step, config);
        ++frames;
    }
    if (level >= 2u) {
        emit_i(&s, step);
        ++frames;
        if (!have_prev_a) {
            prev_a = a_content(step);
            have_prev_a = true;
            emit_a(&s, step);
            ++frames;
        } else {
            const PrevA cur = a_content(step);
            if (!a_same(&prev_a, &cur)) {
                prev_a = cur;
                emit_a(&s, step);
                ++frames;
            }
        }
        for (unsigned i = 0; i < step->gyro_count && i < 8u; ++i) {
            emit_g(&s, step, i);
            ++frames;
        }
        emit_vr(&s, 'V', step, step->vision, step->vision_len);
        frames += (uint16_t)((step->vision_len + 95u) / 96u);
        emit_vr(&s, 'R', step, step->radar, step->radar_len);
        frames += (uint16_t)((step->radar_len + 95u) / 96u);
        if (step->sense_called) {
            emit_e(&s, step);
            ++frames;
        }
        emit_o(&s, step, status_crc);
        ++frames;
        if (step->arm_cmd_called) {
            const PrevC cur = c_content(step);
            if (!have_prev_c || !c_same(&prev_c, &cur)) {
                prev_c = cur;
                have_prev_c = true;
                emit_c(&s, step);
                ++frames;
            }
        }
    }
    if (level >= 1u) {
        const PrevS cur = s_triggers(status);
        const bool s_due = step->step == 1u || step->step % 5u == 0u ||
                           !have_prev_s || !s_triggers_same(&prev_s, &cur);
        if (s_due) {
            const size_t d = frame_open(&s, 'S');
            sk_u32(&s, step->step);
            sk_putc(&s, ',');   /* emit_s_fields carries its own separators */
            emit_s_fields(&s, status);
            frame_close(&s, d);
            ++frames;
        }
        prev_s = cur;
        have_prev_s = true;
    }
    if (pending_frames) {
        const size_t d = frame_open(&s, 'X');
        bool first = true;
        field_sep(&s, &first); sk_u32(&s, step->step);
        field_sep(&s, &first); sk_u32(&s, pending_frames);
        field_sep(&s, &first); sk_u32(&s, pending_bytes);
        frame_close(&s, d);
        ++frames;
    }

    *frame_count = frames;
    if (s.len > s.cap) {
        /* Overflow: drop the whole step; count the complete frames and the
         * full encoded size (same accounting as a refused port block). */
        *dropped_frames = frames;
        *dropped_bytes = (uint32_t)s.len;
        return (size_t)-1;
    }
    if (!frames) return 0;
    return s.len;
}
