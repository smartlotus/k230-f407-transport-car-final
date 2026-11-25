#include "zdt_frame.h"
#include <math.h>

#define TAIL 0x6Bu

size_t Zdt_EncodeSpeed(uint8_t address, float rpm, uint8_t accel, bool sync, uint8_t *out, size_t capacity)
{
    if (!out || capacity < ZDT_SPEED_FRAME_BYTES || !address || !isfinite(rpm)) return 0u;
    const uint16_t magnitude = (uint16_t)(fminf(fabsf(rpm), ZDT_MAX_RPM) + 0.5f);
    out[0] = address;
    out[1] = 0xF6u;
    out[2] = rpm >= 0.0f ? 1u : 0u;
    out[3] = (uint8_t)(magnitude >> 8);
    out[4] = (uint8_t)magnitude;
    out[5] = accel;
    out[6] = sync ? 1u : 0u;
    out[7] = TAIL;
    return ZDT_SPEED_FRAME_BYTES;
}

size_t Zdt_EncodePosition(uint8_t address, int32_t pulses, uint16_t rpm, uint8_t accel,
                          bool absolute, bool sync, uint8_t *out, size_t capacity)
{
    if (!out || capacity < ZDT_POSITION_FRAME_BYTES || !address || rpm > (uint16_t)ZDT_MAX_RPM) return 0u;
    const uint32_t magnitude = pulses >= 0 ? (uint32_t)pulses : 0u - (uint32_t)pulses;
    out[0] = address;
    out[1] = 0xFDu;
    out[2] = pulses >= 0 ? 1u : 0u;
    out[3] = (uint8_t)(rpm >> 8);
    out[4] = (uint8_t)rpm;
    out[5] = accel;
    out[6] = (uint8_t)(magnitude >> 24);
    out[7] = (uint8_t)(magnitude >> 16);
    out[8] = (uint8_t)(magnitude >> 8);
    out[9] = (uint8_t)magnitude;
    out[10] = absolute ? 1u : 0u;
    out[11] = sync ? 1u : 0u;
    out[12] = TAIL;
    return ZDT_POSITION_FRAME_BYTES;
}

size_t Zdt_EncodeAutoReport(uint16_t interval_ms, uint8_t *out, size_t capacity)
{
    if (!out || capacity < ZDT_AUTO_REPORT_BYTES || !interval_ms) return 0u;
    out[0] = 0x11u;
    out[1] = 0x18u;
    out[2] = 0x36u;
    out[3] = (uint8_t)(interval_ms >> 8);
    out[4] = (uint8_t)interval_ms;
    out[5] = TAIL;
    return ZDT_AUTO_REPORT_BYTES;
}

bool Zdt_ParsePositionReport(const uint8_t *payload, size_t size, int32_t *pulses)
{
    if (!payload || !pulses || size != ZDT_REPORT_BYTES || payload[0] != 0x36u ||
        payload[1] > 1u || payload[6] != TAIL) return false;
    const uint32_t magnitude = ((uint32_t)payload[2] << 24) | ((uint32_t)payload[3] << 16) |
                               ((uint32_t)payload[4] << 8) | payload[5];
    if (magnitude > (uint32_t)INT32_MAX) return false;
    *pulses = payload[1] ? -(int32_t)magnitude : (int32_t)magnitude;
    return true;
}
