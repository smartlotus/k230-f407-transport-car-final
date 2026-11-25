#include "yahboom_imu.h"
#include <math.h>
#include <string.h>

#define HEADER 0x55u
#define ACCEL 0x51u
#define GYRO 0x52u
#define ANGLE 0x53u
#define STANDARD_G 9.80665f
#define DEG_TO_RAD 0.017453292519943f
#define BYTE_GAP_MS 12u
#define COMPLETION_WINDOW_MS 8u

static int32_t signed_word(const uint8_t *b)
{
    const uint32_t word = (uint32_t)b[0] | (uint32_t)b[1] << 8;
    return (int32_t)word - (word >= 32768u ? 65536 : 0);
}

static bool frame_type(uint8_t type)
{
    return (type >= 0x50u && type <= 0x5au) || type == 0x5fu;
}

static void decode3(float out[3], const uint8_t *start, float scale)
{
    for (unsigned i = 0; i < 3u; ++i)
        out[i] = (float)signed_word(start + 2u*i) * scale / 32768.f;
}

static void publish(YahboomImu *r, const ImuCalibration *cal, bool stopped)
{
    if (!cal) return;
    /* Sensor measures +g on its up axis when level. Verify sign and axes on the bench. */
    const float cp = cosf(r->pitch_rad);
    const float sensor_g[3] = {-STANDARD_G*sinf(r->pitch_rad),
                               STANDARD_G*sinf(r->roll_rad)*cp, STANDARD_G*cosf(r->roll_rad)*cp};
    float body_g[3] = {0};
    for (unsigned a = 0; a < 3u; ++a)
        for (unsigned k = 0; k < 3u; ++k)
            body_g[a] += cal->body_from_sensor[a*3u+k] * sensor_g[k];
    PoseImuSample calibrated;
    if (!IMU_Convert(cal,r->acceleration_ms,r->accel,r->gyro,body_g,false,&calibrated)) return;

    float g2 = 0.f, rate2 = 0.f;
    for (unsigned i = 0; i < 3u; ++i) {
        const float g = r->accel[i]-cal->accel_bias_mps2[i];
        const float omega = r->gyro[i]-cal->gyro_bias_rad_s[i];
        g2 += g*g;
        rate2 += omega*omega;
    }
    calibrated.stationary = stopped && fabsf(sqrtf(g2)-STANDARD_G) < .15f &&
                            rate2 < .04f*.04f && hypotf(calibrated.ax_mps2,calibrated.ay_mps2) < .08f;
    r->newest = calibrated;
    r->ready = true;
    ++r->groups;
}

static void frame(YahboomImu *r, const ImuCalibration *cal, uint32_t now, bool stopped)
{
    const uint8_t *p = r->bytes + 2u;
    switch (r->bytes[1]) {
    case ACCEL:
        if (r->phase) ++r->incomplete;
        decode3(r->accel, p, 16.f*STANDARD_G);
        r->acceleration_ms = now;
        r->phase = 1u;
        break;
    case GYRO:
        if (r->phase == 1u && now - r->acceleration_ms <= COMPLETION_WINDOW_MS) {
            decode3(r->gyro, p, 2000.f*DEG_TO_RAD);
            r->phase = 2u;
        } else {
            ++r->incomplete;
            r->phase = 0;
        }
        break;
    case ANGLE:
        if (r->phase == 2u && now - r->acceleration_ms <= COMPLETION_WINDOW_MS) {
            r->roll_rad = (float)signed_word(p) * (180.f*DEG_TO_RAD/32768.f);
            r->pitch_rad = (float)signed_word(p+2u) * (180.f*DEG_TO_RAD/32768.f);
            publish(r,cal,stopped);
        } else {
            ++r->incomplete;
        }
        r->phase = 0;
        break;
    default:
        break;
    }
}

void YahboomImu_Feed(YahboomImu *r, const ImuCalibration *cal, uint8_t byte,
                     uint32_t now, bool stopped)
{
    if (now - r->last_byte_ms > BYTE_GAP_MS) {
        r->count = 0u;
        r->phase = 0u;
    }
    r->last_byte_ms = now;
    if (!r->count && byte != HEADER) return;
    if (r->count == 1u && !frame_type(byte)) {
        r->count = 0u;
        r->phase = 0u;
        return;
    }
    r->bytes[r->count++] = byte;
    if (r->count < sizeof(r->bytes)) return;
    uint8_t sum = 0;
    for (unsigned i = 0u; i < sizeof(r->bytes)-1u; ++i) sum = (uint8_t)(sum+r->bytes[i]);
    if (sum == r->bytes[10]) {
        frame(r,cal,now,stopped);
        r->count = 0u;
        return;
    }
    ++r->bad_checksum;
    r->phase = 0;
    unsigned start = 1;
    while (start < sizeof(r->bytes) && (r->bytes[start] != HEADER ||
            (start+1u < sizeof(r->bytes) && !frame_type(r->bytes[start+1u])))) ++start;
    r->count = sizeof(r->bytes)-start;
    memmove(r->bytes,r->bytes+start,r->count);
}

bool YahboomImu_Take(YahboomImu *r, uint32_t now_ms, PoseImuSample *out)
{
    if (!r->ready) return false;
    r->ready = false;
    if (now_ms - r->newest.ms > POSE_MAX_IMU_GAP_MS) return false;
    *out = r->newest;
    return true;
}
