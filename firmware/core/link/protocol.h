#ifndef K230_MVP_PROTOCOL_H
#define K230_MVP_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>
/* Wire contract: docs/contracts/protocol-v2.md. */
#define K230_PROTOCOL_VERSION 2u
#define K230_MAX_LINE 768u
#define K230_MAX_FIELDS 72u /* K: 7 header fields + 12 points x 4 + 2 edges x 6 = 67 */
typedef struct {
    char type;
    uint16_t seq;
    unsigned count;
    const char *fields[K230_MAX_FIELDS]; /* valid only until next feed */
} k230_frame;
typedef struct {
    char line[K230_MAX_LINE + 1u];
    size_t length;
    uint32_t started_ms;
    uint32_t rejected;
    uint16_t last_seq;
    unsigned has_seq;
    uint32_t timeout_ms;
    k230_frame frame;
} k230_parser;
void k230_init(k230_parser *parser, uint32_t timeout_ms);
/* Forget the last accepted sequence so that the next valid frame starts a session. */
void k230_reset_session(k230_parser *parser);
void k230_expire(k230_parser *parser, uint32_t now_ms);
/* Returns 1 on a complete valid new frame, otherwise 0. No motor side effects.
 * Sequences wrap: a frame is new when it is 1..32767 ahead of the last one.
 * A valid C HELLO is always accepted and starts a session. */
int k230_feed(k230_parser *parser, uint8_t byte, uint32_t now_ms);
/* Wrap body bytes already placed at out[1..body) as $BODY*HH\n. Returns the frame size or 0. */
size_t k230_finish(char *out, size_t capacity, int body_end);
#endif
