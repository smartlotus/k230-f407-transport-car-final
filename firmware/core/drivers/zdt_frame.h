#ifndef TRANSPORT_ZDT_FRAME_H
#define TRANSPORT_ZDT_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Frame codec for the ZDT closed-loop stepper drivers. No peripheral access.
 * Speed and position command layouts are the ones the legacy firmware transmitted
 * (Bsp/Source/bsp_usart.c). The position report layout follows the legacy CAN receive
 * path (Bsp/Source/bsp_can.c); its sign byte is unverified until bench card H1. */
#define ZDT_SPEED_FRAME_BYTES 8u
#define ZDT_POSITION_FRAME_BYTES 13u
#define ZDT_AUTO_REPORT_BYTES 6u
#define ZDT_REPORT_BYTES 7u
#define ZDT_MAX_RPM 3000.0f

/* addr F6 dir rpm_hi rpm_lo accel sync 6B; dir 1 for rpm >= 0. Returns 0 on invalid input. */
size_t Zdt_EncodeSpeed(uint8_t address, float rpm, uint8_t accel, bool sync, uint8_t *out, size_t capacity);
/* addr FD dir rpm_hi rpm_lo accel p3 p2 p1 p0 absolute sync 6B; dir 1 for pulses >= 0. */
size_t Zdt_EncodePosition(uint8_t address, int32_t pulses, uint16_t rpm, uint8_t accel,
                          bool absolute, bool sync, uint8_t *out, size_t capacity);
/* 11 18 36 interval_hi interval_lo 6B: ask the driver to report its position every interval_ms. */
size_t Zdt_EncodeAutoReport(uint16_t interval_ms, uint8_t *out, size_t capacity);
/* 36 sign p3 p2 p1 p0 6B -> signed accumulated pulses. sign 1 is negative. */
bool Zdt_ParsePositionReport(const uint8_t *payload, size_t size, int32_t *pulses);

#endif
