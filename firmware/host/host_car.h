#ifndef TRANSPORT_HOST_CAR_H
#define TRANSPORT_HOST_CAR_H

#include <stddef.h>
#include <stdint.h>

/* Host adapter: an in-memory CarPorts plus the exported API the Python binding uses.
 * One car per process. Host_Reset restores CarConfig_Default plus the host defaults
 * (pulses_per_rev 3200, ignore_lane_clearance on, synthetic confirmed radar peer,
 * workcell manipulator) and clears every buffer and the workcell model. */
void Host_Reset(void);
/* Configure keys before Host_Init. M1-7b additions: "ports.mask" (bit i clear
 * NULLs CarPorts field i at init, matching the H-frame ports mask),
 * "profile.board" (reset the config to CarConfig_Default with no host fixture
 * overrides; apply it as the first key), "test.dirty_reads" (read ports write
 * garbage then return false; test only). */
int  Host_Configure(const char *key, double value);   /* before Host_Init; 0 on an unknown key */
void Host_Init(void);                                /* Car_Init */
void Host_SetClock(uint32_t now_ms);
void Host_SetWheels(uint32_t sample_ms, const int32_t pulses[4],
                    uint32_t move_id, int move_done, int valid);
int  Host_WheelMove(int32_t pulses[4], uint32_t *move_id); /* take a pending relative move */
void Host_PushImu(uint32_t sample_ms, float ax_mps2, float ay_mps2,
                  float yaw_rate_rad_s, int stationary);
void Host_SetButtons(int start_pressed, int estop_active, int zone);
void Host_FeedVision(const uint8_t *data, size_t size);
void Host_FeedRadar(const uint8_t *data, size_t size);
void Host_Step(void);                                /* Car_Step */
int  Host_WheelRpm(float rpm[4]);                    /* newest wheels_set_rpm; 1 if written this step */
int  Host_MotorsEnabled(void);
/* Wheel-bus mode ("wheel_bus" configure): actual motor rpm the model is
 * running at (wire sign convention), 0 when the bus is off. */
int  Host_BusRpm(float rpm[4]);
void Host_BusStats(uint32_t out[6]);                 /* cycles,overruns,timeouts,stray,replies,errors */
size_t Host_BusWire(uint8_t *out, size_t capacity); /* drain driver->model frames, len-prefixed */
size_t Host_TakeVision(uint8_t *out, size_t capacity);
size_t Host_TakeRadar(uint8_t *out, size_t capacity);
size_t Host_StatusLine(char *out, size_t capacity);  /* "key=value key=value ..." of CarStatus */
int  Host_CameraValid(void);                       /* Cam_Valid on the configured camera model */
int  Host_WorkcellFault(const char *name);           /* "" clears; 0 on an unknown name */
void Host_WorkcellCounts(unsigned *pickups, unsigned *drops);
size_t Host_RouteDump(char *out, size_t capacity);   /* planned route nodes, "s,i,x,y,yaw;" */
size_t Host_LaneDump(char *out, size_t capacity);    /* lane table, "ax,ay,bx,by,clearance;" */
float Host_SiteRawDockDx(void);                      /* effective raw-dock offset, mm */
float Host_SiteSetRawDockDx(float dx_mm);            /* override; clamped to +-range */

/* M1-7 telemetry (docs/contracts/telemetry.md). The core emits frames only when
 * config.telemetry_level > 0 (Host_Configure "telemetry_level" before Host_Init);
 * the host default is 0. Captured bytes accumulate until Host_TakeTelemetry. */
size_t Host_TakeTelemetry(uint8_t *out, size_t capacity);
void   Host_TelemetryRefuse(int steps);   /* telemetry port answers false for the next N Car_Step calls -> X frames */

/* Replay mode: input ports and write-port results come from the setters below
 * instead of the host models, so a recorded run regenerates byte-identical
 * telemetry. Set before Host_Init; leave on for the whole replay. */
void   Host_Replay(int on);
void   Host_SetWriteResults(unsigned calls);  /* O-frame calls bitmask for the step */
void   Host_SetArm(int ok, uint32_t ms, uint32_t applied_id,
                   float yaw, float lift, float slide, float gap, unsigned flags);
                   /* flags: valid1 moving2 limit_fault4 contact8 holding16 */
void   Host_SetEvidence(int called, int ok, const uint32_t ids[3],
                        const uint8_t cameras[2], const float pose[4],
                        uint32_t checked_transfer, unsigned flags);
                        /* ids: target, target_frame, alignment_frame;
                           cameras: target, alignment; pose: yaw,lift,slide,gap;
                           flags: aligned1 placement_confirmed2.
                           called==0: sense must not run; a call still answers false. */

#endif
