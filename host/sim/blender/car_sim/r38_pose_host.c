/* Host integration of the shipped STM32 localizer and Yahboom UART decoder.
 * The wheel update below is a simulation candidate, owned by this harness. */
#include "PoseLink.h"
#include "yahboom_imu.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846f
#define PROFILE 402u
#define SUBSTEP_MS 10u

static PoseFusion fused, prediction;
static VisionLink vision;
static YahboomImu imu;
static PoseState wheel;
static uint32_t clock_ms, last_imu, due_ms;
static char pending[230];
static bool wheel_enabled;
static uint32_t delivered;

static float wrap(float yaw)
{
    return remainderf(yaw,2.f*PI);
}

static void wire(uint8_t type, float x, float y, float z, float scale, uint32_t ms, bool stopped)
{
    static const ImuCalibration calibration = {
        {1,0,0,0,1,0,0,0,1}, {0,0,0}, {0,0,0}
    };
    float xyz[3] = {x,y,z};
    uint8_t packet[11] = {0x55u,type,0,0,0,0,0,0,0,0,0};
    for (unsigned i=0; i<3u; ++i) {
        const float counts = roundf(xyz[i]*32768.f/scale);
        const uint16_t word = (uint16_t)(int16_t)fminf(32767.f,fmaxf(-32768.f,counts));
        packet[i*2u+2u] = (uint8_t)word;
        packet[i*2u+3u] = (uint8_t)(word>>8u);
    }
    for (unsigned i=0; i<10u; ++i) packet[10] += packet[i];
    for (unsigned i=0; i<11u; ++i) YahboomImu_Feed(&imu,&calibration,packet[i],ms,stopped);
}

static void propagate(PoseFusion *state, const PoseImuSample *sample)
{
    if (!PoseFusion_Predict(state,sample) || !wheel_enabled) return;
    PoseState *p = &state->history[state->newest];
    /* Continuous wheel observations bound drift through landmark gaps.  The
     * correction keeps observability and weighting distinct from the R36 filter. */
    p->x_m += .022f*(wheel.x_m - p->x_m);
    p->y_m += .022f*(wheel.y_m - p->y_m);
    p->yaw_rad = wrap(p->yaw_rad + .065f*wrap(wheel.yaw_rad-p->yaw_rad));
    p->vx_mps = .20f*p->vx_mps + .80f*wheel.vx_mps;
    p->vy_mps = .20f*p->vy_mps + .80f*wheel.vy_mps;
}

static void step(uint32_t until, float ux, float uy, float wz, float ax, float ay, float gz, bool present)
{
    const bool stopped = hypotf(ux,uy) < .0001f && fabsf(wz) < .0001f;
    while (clock_ms < until) {
        clock_ms += SUBSTEP_MS;
        const float c = cosf(wheel.yaw_rad), s = sinf(wheel.yaw_rad);
        wheel.vx_mps = c*ux - s*uy;
        wheel.vy_mps = s*ux + c*uy;
        wheel.x_m += .01f*wheel.vx_mps;
        wheel.y_m += .01f*wheel.vy_mps;
        wheel.yaw_rad = wrap(wheel.yaw_rad + .01f*wz);
        if (present) {
            wire(0x51,ax,ay,9.80665f,16.f*9.80665f,clock_ms,stopped);
            wire(0x52,0,0,gz,2000.f*PI/180.f,clock_ms,stopped);
            wire(0x53,0,0,0,PI,clock_ms,stopped);
            PoseImuSample sample;
            if (YahboomImu_Take(&imu,clock_ms,&sample)) {
                last_imu = clock_ms;
                propagate(&fused,&sample);
                propagate(&prediction,&sample);
            }
        }
        if (pending[0] && clock_ms >= due_ms) {
            VisionLink_Feed(&vision,(const uint8_t*)pending,strlen(pending),clock_ms);
            if (vision.diagnostics.peer_alive)
                (void)PoseFusion_FieldFix(&fused,&vision.diagnostics.field_pose,PROFILE,clock_ms);
            pending[0] = '\0';
            ++delivered;
        }
    }
}

static void snapshot(void)
{
    const PoseState a = fused.history[fused.newest], b = prediction.history[prediction.newest];
    PoseState p;
    printf("%u %u %u %u %u %u %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n",
           imu.groups,fused.accepted,delivered,fused.last_fix_ms,
           clock_ms-last_imu <= POSE_MAX_IMU_GAP_MS && !fused.gap_fault,
           PoseFusion_Get(&fused,clock_ms,&p),
           (double)a.x_m,(double)a.y_m,(double)a.yaw_rad,
           (double)b.x_m,(double)b.y_m,(double)b.yaw_rad,
           (double)wheel.x_m,(double)wheel.y_m,(double)wheel.yaw_rad);
}

int main(void)
{
    char line[256];
    while (fgets(line,sizeof(line),stdin)) {
        if (line[0] == 'R') {
            int have_wheels;
            if (sscanf(line+1,"%f %f %f %d",&wheel.x_m,&wheel.y_m,&wheel.yaw_rad,&have_wheels)!=4) return 2;
            wheel_enabled = have_wheels != 0;
            PoseFusion_Reset(&fused,0,wheel.x_m,wheel.y_m,wheel.yaw_rad);
            PoseFusion_Reset(&prediction,0,wheel.x_m,wheel.y_m,wheel.yaw_rad);
            VisionLink_Init(&vision);
            VisionControl poll;
            if (!VisionLink_PrepareControl(&vision,0,&poll)) return 3;
            VisionLink_ControlStarted(&vision,&poll,0);
            puts("OK");
        } else if (line[0] == 'H') {
            VisionLink_Feed(&vision,(const uint8_t*)line+2,strlen(line+2),clock_ms);
            puts(vision.diagnostics.peer_alive ? "OK" : "ERR");
        } else if (line[0] == 'S') {
            unsigned until;
            int present;
            float vx,vy,wz,ax,ay,gz;
            if (sscanf(line+1,"%u %f %f %f %f %f %f %d",&until,&vx,&vy,&wz,&ax,&ay,&gz,&present)!=8 ||
                until<clock_ms || until-clock_ms>120u || until%SUBSTEP_MS!=0u) return 4;
            step(until,vx,vy,wz,ax,ay,gz,present!=0);
            snapshot();
        } else if (line[0] == 'V') {
            if (pending[0] || strlen(line+2)>=sizeof(pending)) return 5;
            strcpy(pending,line+2);
            due_ms = clock_ms+30u;
            puts("OK");
        } else return 6;
        fflush(stdout);
    }
    return ferror(stdin) ? 7 : 0;
}
