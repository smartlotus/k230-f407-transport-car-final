#include "yahboom_imu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const ImuCalibration identity = {{1,0,0,0,1,0,0,0,1},{0,0,0},{0,0,0}};

static void wire(YahboomImu *r, uint8_t type, const int16_t value[3], uint32_t now,
                 bool stopped, bool corrupt)
{
    uint8_t bytes[] = {0x55,type,0,0,0,0,0,0,0,0,0};
    for (unsigned i=0; i<3u; ++i) {
        bytes[2u+2u*i] = (uint8_t)value[i];
        bytes[3u+2u*i] = (uint8_t)((uint16_t)value[i]>>8);
    }
    for (unsigned i=0; i<10u; ++i) bytes[10] = (uint8_t)(bytes[10]+bytes[i]);
    if (corrupt) bytes[10] ^= 1;
    for (unsigned i=0; i<sizeof(bytes); ++i) YahboomImu_Feed(r,&identity,bytes[i],now,stopped);
}

int main(void)
{
    YahboomImu r = {0};
    PoseImuSample p;
    const int16_t zero[3] = {0}, up[3] = {0,0,2048}, tilt[3] = {0,5461,0};
    const int16_t tilted_g[3] = {-1024,0,1774}, gyro[3] = {0,0,-1638};
    wire(&r,0x51,up,101,true,false);
    wire(&r,0x52,zero,102,true,false);
    wire(&r,0x53,zero,103,true,false);
    assert(YahboomImu_Take(&r,103,&p) && p.ms==101u && p.stationary);
    assert(!YahboomImu_Take(&r,103,&p));

    wire(&r,0x51,tilted_g,111,false,false);
    wire(&r,0x52,gyro,112,false,false);
    wire(&r,0x53,tilt,113,false,false);
    assert(YahboomImu_Take(&r,113,&p) && fabsf(p.ax_mps2)<.006f && fabsf(p.ay_mps2)<.006f);
    assert(!p.stationary && fabsf(p.yaw_rate_rad_s+1.745f)<.003f);

    wire(&r,0x51,up,201,true,false);
    wire(&r,0x52,zero,202,true,true);
    wire(&r,0x53,zero,203,true,false);
    assert(!YahboomImu_Take(&r,203,&p) && r.bad_checksum==1u);
    wire(&r,0x51,up,211,true,false);
    wire(&r,0x53,zero,212,true,false);
    assert(!YahboomImu_Take(&r,212,&p));
    wire(&r,0x51,up,221,true,false);
    wire(&r,0x52,zero,229,true,false);
    wire(&r,0x53,zero,230,true,false);
    assert(!YahboomImu_Take(&r,230,&p));

    wire(&r,0x51,up,241,true,false);
    wire(&r,0x52,zero,242,true,false);
    wire(&r,0x53,zero,243,true,false);
    assert(!YahboomImu_Take(&r,287,&p));
    memset(&r,0,sizeof(r));
    wire(&r,0x51,up,UINT32_MAX-1u,true,false);
    wire(&r,0x52,zero,UINT32_MAX,true,false);
    wire(&r,0x53,zero,0,true,false);
    assert(YahboomImu_Take(&r,1,&p) && p.stationary && p.ms==UINT32_MAX-1u);
    puts("PASS 7 Yahboom UART fixtures: nominal, tilt/signed units, corrupt, missing, late, stale, tick wrap");
    return 0;
}
