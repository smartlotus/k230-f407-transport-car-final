#include "protocol.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int uint_value(const char *s, uint32_t maximum, uint32_t *out) {
    uint32_t n = 0;
    if (!*s) return 0;
    for (; *s; ++s) {
        unsigned d;
        if (*s < '0' || *s > '9') return 0;
        d = (unsigned)(*s - '0');
        if (n > maximum / 10u || (n == maximum / 10u && d > maximum % 10u)) return 0;
        n = n * 10u + d;
    }
    *out = n;
    return 1;
}
static int member(const char *s, const char *const *values, unsigned count) {
    unsigned i;
    for (i = 0; i < count; ++i) if (!strcmp(s, values[i])) return 1;
    return 0;
}
static int numeric(const char *s, double *value, int *missing) {
    const char *p;
    char *end;
    *missing = !strcmp(s, "-");
    if (*missing) return 1;
    if (!*s) return 0;
    for (p = s; *p; ++p) if (!strchr("0123456789+-.eE", *p)) return 0;
    *value = strtod(s, &end);
    return end != s && !*end && isfinite(*value) && fabs(*value) <= 10000000.0;
}
static int hex(char c) {
    if (c >= '0' && c <= '9') return c-'0';
    if (c >= 'A' && c <= 'F') return c-'A'+10;
    return -1;
}
static int escaped(const char *s) {
    /* Validate decoded UTF-8 as Python does, retaining the encoded token. */
    unsigned remaining = 0;
    uint32_t codepoint = 0, minimum = 0;
    while (*s) {
        unsigned byte = (unsigned char)*s++;
        if (byte == '%') {
            int a, b;
            if (!s[0] || !s[1]) return 0;
            a = hex(s[0]); b = hex(s[1]);
            if (a < 0 || b < 0) return 0;
            byte = (unsigned)((a<<4)|b);
            s += 2;
        }
        if (remaining) {
            if (byte < 0x80 || byte > 0xBF) return 0;
            codepoint = (codepoint<<6) | (byte & 0x3F);
            if (!--remaining && (codepoint < minimum || codepoint > 0x10FFFF ||
                                 (codepoint >= 0xD800 && codepoint <= 0xDFFF))) return 0;
        } else if (byte > 0x7F) {
            if (byte >= 0xC2 && byte <= 0xDF) {
                remaining = 1; codepoint = byte & 0x1F; minimum = 0x80;
            } else if (byte >= 0xE0 && byte <= 0xEF) {
                remaining = 2; codepoint = byte & 0x0F; minimum = 0x800;
            } else if (byte >= 0xF0 && byte <= 0xF4) {
                remaining = 3; codepoint = byte & 0x07; minimum = 0x10000;
            } else {
                return 0;
            }
        }
    }
    return remaining == 0;
}
static int task_text(const char *s) {
    unsigned i;
    if (!strcmp(s, "-")) return 1;
    if (strlen(s) != 15u) return 0;
    for (i = 0; i < 15u; ++i) {
        if (i % 4u == 3u ? s[i] != '+' : (s[i] < '1' || s[i] > '6')) return 0;
    }
    return 1;
}
static int fault_text(const char *s) {
    size_t n = strlen(s);
    if (!strcmp(s, "-")) return 1;
    if (n < 1u || n > 16u) return 0;
    for (; *s; ++s) if (!((*s >= 'A' && *s <= 'Z') || *s == '_')) return 0;
    return 1;
}
static int features(const k230_frame *f) {
    const char *const *v = f->fields;
    uint32_t n, points, edges;
    unsigned i, at = 7u;
    if (f->count < 7u || !uint_value(v[2], UINT32_MAX, &n) || !n || strcmp(v[3], "ARM") ||
        !uint_value(v[4], 250u, &n) || !uint_value(v[5], 12u, &points) || !uint_value(v[6], 2u, &edges) ||
        f->count != 7u + 4u * points + 6u * edges) return 0;
    for (i = 0; i < points; ++i, at += 4u) {
        if (!uint_value(v[at], 3u, &n) || !uint_value(v[at+1u], 6399u, &n) ||
            !uint_value(v[at+2u], 3599u, &n) || !uint_value(v[at+3u], 100u, &n)) return 0;
    }
    for (i = 0; i < edges; ++i, at += 6u) {
        if (!uint_value(v[at], 2u, &n) || !uint_value(v[at+1u], 6399u, &n) ||
            !uint_value(v[at+2u], 3599u, &n) || !uint_value(v[at+3u], 6399u, &n) ||
            !uint_value(v[at+4u], 3599u, &n) || !uint_value(v[at+5u], 100u, &n)) return 0;
    }
    return 1;
}
static int validate(k230_frame *f, int *hello) {
    static const char *const modes[] = {"IDLE", "DRIVE", "QR", "COLOR", "RING", "TOP"};
    static const char *const stations[] = {"-", "RAW", "PROCESS", "BUFFER"};
    static const char *const acks[] = {"ACK", "BUSY", "DONE", "ERROR", "UNKNOWN", "STOPPED", "PONG"};
    static const char *const statuses[] = {"OK", "NOT_FOUND", "UNCALIBRATED", "UNAVAILABLE", "ERROR"};
    static const char *const kinds[] = {"QR", "COLOR", "RING", "TOP"};
    static const char *const cameras[] = {"ARM", "QR", "-"};
    static const char *const states[] = {"BOOT", "READY", "RUN", "RETURN", "DONE", "FAULT"};
    uint32_t n, picks, places;
    const char *const *v = f->fields;
    unsigned i;
    if (!uint_value(v[1], 65535u, &n)) return 0;
    f->seq = (uint16_t)n;
    if (!strcmp(v[0], "C")) {
        f->type = 'C';
        if (f->count != 6) return 0;
        if (!strcmp(v[2], "MODE")) {
            return member(v[3], modes, 6) && member(v[5], stations, 4) &&
                   (!strcmp(v[4], "-") || (uint_value(v[4], 6u, &n) && n >= 1u));
        }
        if (!strcmp(v[2], "HELLO")) {
            if (!uint_value(v[3], 255u, &n) || strlen(v[4]) != 8u || strcmp(v[5], "-")) return 0;
            for (i = 0; i < 8u; ++i) if (!strchr("0123456789abcdef", v[4][i])) return 0;
            *hello = 1;
            return 1;
        }
        if (strcmp(v[2], "STOP") && strcmp(v[2], "PING")) return 0;
        return !strcmp(v[3], "-") && !strcmp(v[4], "-") && !strcmp(v[5], "-");
    }
    if (!strcmp(v[0], "A")) {
        f->type = 'A';
        return f->count == 5 && uint_value(v[2], 65535u, &n) && member(v[3], acks, 7) && escaped(v[4]);
    }
    if (!strcmp(v[0], "V")) {
        double values[6];
        int missing[6];
        f->type = 'V';
        if (f->count != 24 || !member(v[2], statuses, 5) || !member(v[3], kinds, 4) ||
            !member(v[4], cameras, 3) || (strcmp(v[8], "IMAGE_PX") && strcmp(v[8], "NONE"))) return 0;
        if ((!uint_value(v[5], UINT32_MAX, &n) && (strcmp(v[5], "-") || !strcmp(v[2], "OK"))) || !uint_value(v[6], UINT32_MAX, &n)) return 0;
        for (i = 0; i < 6; ++i) if (!numeric(v[9+i], &values[i], &missing[i])) return 0;
        for (i = 15; i <= 16; ++i) if (strcmp(v[i], "0") && strcmp(v[i], "1")) return 0;
        if (strcmp(v[21], "0") && strcmp(v[21], "1")) return 0;
        if (!escaped(v[20]) || !escaped(v[22]) || !escaped(v[23])) return 0;
        if (!missing[5] && (values[5] < 0 || values[5] > 100)) return 0;
        return missing[2] && missing[3]; /* v2 observations never carry millimetres */
    }
    if (!strcmp(v[0], "K")) {
        f->type = 'K';
        return features(f);
    }
    if (!strcmp(v[0], "M")) {
        f->type = 'M';
        return f->count == 10 && uint_value(v[2], 65535u, &n) && member(v[3], states, 6) &&
               (!strcmp(v[4], "1") || !strcmp(v[4], "2")) && task_text(v[5]) &&
               uint_value(v[6], 12u, &picks) && uint_value(v[7], 12u, &places) && places <= picks &&
               uint_value(v[8], 65535u, &n) && fault_text(v[9]);
    }
    return 0;
}
void k230_init(k230_parser *p, uint32_t timeout_ms) {
    memset(p, 0, sizeof(*p));
    p->timeout_ms = timeout_ms;
}
void k230_reset_session(k230_parser *p) {
    p->length = 0;
    p->has_seq = 0;
}
void k230_expire(k230_parser *p, uint32_t now_ms) {
    if (p->length && now_ms - p->started_ms > p->timeout_ms) {
        p->length = 0;
        ++p->rejected;
    }
}
int k230_feed(k230_parser *p, uint8_t byte, uint32_t now_ms) {
    size_t i, start;
    unsigned checksum = 0;
    int h1, h2, hello = 0;
    k230_expire(p, now_ms);
    if (byte == '$') {
        p->length = 1;
        p->line[0] = '$';
        p->started_ms = now_ms;
        return 0;
    }
    if (!p->length) return 0;
    if (p->length >= K230_MAX_LINE) goto reject;
    p->line[p->length++] = (char)byte;
    if (byte != '\n') return 0;
    if (p->length < 7 || p->line[p->length-4] != '*') goto reject;
    h1 = hex(p->line[p->length-3]); h2 = hex(p->line[p->length-2]);
    if (h1 < 0 || h2 < 0) goto reject;
    for (i = 1; i < p->length-4; ++i) checksum ^= (unsigned char)p->line[i];
    if (checksum != (unsigned)((h1<<4)|h2)) goto reject;
    p->line[p->length-4] = '\0';
    p->frame.count = 0;
    start = 1;
    for (i = 1; i <= p->length-4; ++i) {
        char c = p->line[i];
        if (!c && i != p->length-4) goto reject;
        if (c == ',' || !c) {
            size_t limit = p->frame.count == 20 && p->line[1] == 'V' ? 384u : 96u;
            if (i == start || i-start > limit || p->frame.count >= K230_MAX_FIELDS) goto reject;
            p->frame.fields[p->frame.count++] = p->line+start;
            p->line[i] = '\0';
            start = i+1;
        } else if ((unsigned char)c < 32 || (unsigned char)c > 126 || c == '*' || c == '$') goto reject;
    }
    if (p->frame.count < 2 || !validate(&p->frame, &hello)) goto reject;
    if (p->has_seq && !hello && (uint16_t)(p->frame.seq - p->last_seq - 1u) >= 32767u) goto reject;
    p->last_seq = p->frame.seq;
    p->has_seq = 1;
    p->length = 0;
    return 1;
reject:
    p->length = 0;
    ++p->rejected;
    return 0;
}
size_t k230_finish(char *out, size_t capacity, int body_end) {
    unsigned checksum = 0;
    int i, tail;
    if (body_end < 2 || (size_t)body_end + 5u > capacity || out[0] != '$') return 0;
    for (i = 1; i < body_end; ++i) checksum ^= (unsigned char)out[i];
    tail = snprintf(out + body_end, capacity - (size_t)body_end, "*%02X\n", checksum);
    return tail == 4 ? (size_t)(body_end + tail) : 0;
}
