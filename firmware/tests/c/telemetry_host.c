/* Host harness for the telemetry encoder differential test.
 *
 * Reads a binary stream on stdin: one u32 port_mask (the CarPorts bitmask the
 * H frame reports, fixed for the whole stream like a real Car_Init), then u32
 * "cases" (see test_telemetry.py CASE_DOC); all words are little-endian on the
 * host, floats travel as IEEE-754 bit patterns. The last word of each case is
 * port_accepted: 0xFFFFFFFF means "do not call Telemetry_PortResult for this
 * block", 0/1 means refused/accepted.
 *
 *   output per case = u32 tag: 0 -> u32 len + len bytes; 0xFFFFFFFF ->
 *   u32 dropped_frames, u32 dropped_bytes.
 *
 * argv[1] optionally fixes the encode capacity (default 16384); a small value
 * exercises the overflow/drop path. Encoder state persists across cases like
 * the real core's statics; Telemetry_Init runs once at start.
 */
#include "telemetry.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static FILE *in;

static uint32_t rd32(void)
{
    uint32_t v = 0;
    if (fread(&v, sizeof(v), 1, in) != 1) {
        fprintf(stderr, "telemetry_host: truncated input\n");
        exit(2);
    }
    return v;
}

static int32_t rdi32(void) { return (int32_t)rd32(); }

static float rdf(void)
{
    const uint32_t u = rd32();
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static bool rdb(void) { return rd32() != 0u; }

static void wr32(uint32_t v) { fwrite(&v, sizeof(v), 1, stdout); }

int main(int argc, char **argv)
{
    size_t capacity = 16384u;
    if (argc > 1) capacity = (size_t)strtoul(argv[1], NULL, 10);
    /* argv[2] "crc:<hex>" prints Telemetry_Crc16 of the decoded bytes so the
     * Python test can check crc16_ccitt against the C implementation. */
    if (argc > 2 && !strncmp(argv[2], "crc:", 4)) {
        const char *hex = argv[2] + 4;
        uint8_t buf[4096];
        size_t n = 0;
        while (hex[0] && hex[1] && n < sizeof(buf)) {
            unsigned v = 0;
            sscanf(hex, "%2x", &v);
            buf[n++] = (uint8_t)v;
            hex += 2;
        }
        printf("%04X\n", (unsigned)Telemetry_Crc16(buf, n));
        return 0;
    }
    in = stdin;

    uint32_t port_mask = 0xFFFFu;
    if (fread(&port_mask, sizeof(port_mask), 1, in) != 1) return 0;
    Telemetry_Init(port_mask);
    static uint8_t out[65536];

    for (;;) {
        /* Case boundary: the first word is config.telemetry_level; EOF here
         * ends the stream cleanly. (No peek/fseek — stdin is a pipe.) */
        uint32_t level_word;
        if (fread(&level_word, sizeof(level_word), 1, in) != 1) break;

        CarConfig config;
        memset(&config, 0, sizeof(config));
        config.telemetry_level = (uint8_t)level_word;
        config.config_id = rd32();
        config.drill = (uint8_t)rd32();

        TelemetryStep t;
        memset(&t, 0, sizeof(t));
        t.step = rd32();
        t.now_ms = rd32();
        t.buttons = (uint8_t)rd32();
        t.wheel_ok = rdb();
        t.wheel.ms = rd32();
        for (unsigned i = 0; i < 4u; ++i) t.wheel.pulses[i] = rdi32();
        t.wheel.move_id = rd32();
        t.wheel.move_done = rdb();
        t.arm_ok = rdb();
        t.arm.ms = rd32();
        t.arm.applied_id = rd32();
        t.arm.actual.yaw_deg = rdf();
        t.arm.actual.lift_mm = rdf();
        t.arm.actual.slide_mm = rdf();
        t.arm.actual.gap_mm = rdf();
        t.arm.valid = rdb();
        t.arm.moving = rdb();
        t.arm.limit_fault = rdb();
        t.arm.contact = rdb();
        t.arm.holding = rdb();
        t.gyro_count = (uint8_t)rd32();
        if (t.gyro_count > 8u) t.gyro_count = 8u;
        for (unsigned i = 0; i < t.gyro_count; ++i) {
            t.gyro[i].ms = rd32();
            t.gyro[i].ax_mps2 = rdf();
            t.gyro[i].ay_mps2 = rdf();
            t.gyro[i].yaw_rate_rad_s = rdf();
            t.gyro[i].stationary = rdb();
        }
        t.vision_len = (uint16_t)rd32();
        for (unsigned i = 0; i < t.vision_len; ++i)
            t.vision[i] = (uint8_t)rd32();
        t.radar_len = (uint16_t)rd32();
        for (unsigned i = 0; i < t.radar_len; ++i)
            t.radar[i] = (uint8_t)rd32();
        t.sense_called = rdb();
        t.sense_ok = rdb();
        t.sense.target_id = rd32();
        t.sense.target_frame_id = rd32();
        t.sense.alignment_frame_id = rd32();
        t.sense.target_camera_id = (uint8_t)rd32();
        t.sense.alignment_camera_id = (uint8_t)rd32();
        t.sense.target.yaw_deg = rdf();
        t.sense.target.lift_mm = rdf();
        t.sense.target.slide_mm = rdf();
        t.sense.target.gap_mm = rdf();
        t.sense.checked_transfer = rd32();
        t.sense.aligned = rdb();
        t.sense.placement_confirmed = rdb();
        t.calls = (uint16_t)rd32();
        t.wheel_kind = (uint8_t)rd32();
        for (unsigned i = 0; i < 4u; ++i) {
            const uint32_t u = rd32();
            memcpy(&t.rpm[i], &u, sizeof(t.rpm[i]));
        }
        for (unsigned i = 0; i < 4u; ++i) t.rel_pulses[i] = rdi32();
        t.rel_move_id = rd32();
        t.arm_cmd_called = rdb();
        t.arm_cmd.id = rd32();
        t.arm_cmd.axes = (uint8_t)rd32();
        t.arm_cmd.target.yaw_deg = rdf();
        t.arm_cmd.target.lift_mm = rdf();
        t.arm_cmd.target.slide_mm = rdf();
        t.arm_cmd.target.gap_mm = rdf();
        t.arm_cmd.close_until_contact = rdb();
        t.vision_out_len = (uint16_t)rd32();
        t.radar_out_len = (uint16_t)rd32();
        t.vision_out_crc = (uint16_t)rd32();
        t.radar_out_crc = (uint16_t)rd32();

        CarStatus st;
        memset(&st, 0, sizeof(st));
        st.state = (CarState)rd32();
        st.stop = (StopReason)rd32();
        st.zone = (uint8_t)rd32();
        st.round_id = (uint16_t)rd32();
        st.now_ms = rd32();
        st.elapsed_ms = rd32();
        st.idle_ms = rd32();
        st.time_up = rdb();
        st.stationary = rdb();
        st.wheels_still = rdb();
        st.slip = rdb();
        st.motion_allowed = rdb();
        st.motors_enabled = rdb();
        st.route_ready = rdb();
        st.vision_alive = rdb();
        st.vision_mode_confirmed = rdb();
        st.may_hold = rdb();
        st.holding = rdb();
        st.bias_ready = rdb();
        st.loc = (LocState)rd32();
        st.pose.x_mm = rdf();
        st.pose.y_mm = rdf();
        st.pose.yaw_rad = rdf();
        st.sigma_major_mm = rdf();
        st.sigma_yaw_rad = rdf();
        st.gyro_bias = rdf();
        st.speed_limit_mm_s = rdf();
        st.twist.vx_mm_s = rdf();
        st.twist.vy_mm_s = rdf();
        st.twist.yaw_rate_rad_s = rdf();
        st.lane_clearance_mm = rdf();
        st.radar = (RadarState)rd32();
        st.failed_stage = (uint8_t)rd32();
        st.grid_count = (uint8_t)rd32();
        st.turn_fallbacks = (uint8_t)rd32();
        st.scan.mode = (VisionMode)rd32();
        st.scan.station = (VisionStation)rd32();
        st.scan.target_id = (uint8_t)rd32();
        st.vision_accepted = rd32();
        st.vision_rejected = rd32();
        st.feature_frames = rd32();
        st.mission = (MissionState)rd32();
        st.mission_fault = (MissionFault)rd32();
        st.stage = (uint8_t)rd32();
        st.waypoint = (uint8_t)rd32();
        st.operation = (uint8_t)rd32();
        st.transfer.id = rd32();
        st.transfer.station = (VisionStation)rd32();
        st.transfer.batch = (uint8_t)rd32();
        st.transfer.color = (uint8_t)rd32();
        st.transfer.slot = (uint8_t)rd32();
        st.transfer.layer = (uint8_t)rd32();
        st.transfer.pick = rdb();
        st.transfer.carrier = rdb();
        st.base_target.x_mm = rdf();
        st.base_target.y_mm = rdf();
        st.base_target.yaw_deg = rdf();
        st.grip_stage = (GripperStage)rd32();
        st.grip_fault = (GripperFault)rd32();
        for (unsigned i = 0; i < 3u; ++i) st.cargo[i] = (uint8_t)rd32();
        for (unsigned i = 0; i < 3u; ++i) st.process[i] = (uint8_t)rd32();
        for (unsigned i = 0; i < 3u; ++i) st.buffer[i] = (uint8_t)rd32();
        for (unsigned i = 0; i < 3u; ++i) st.buffer_layers[i] = (uint8_t)rd32();
        {
            const uint32_t task_len = rd32();
            const unsigned n = task_len > 16u ? 16u : (unsigned)task_len;
            for (unsigned i = 0; i < n; ++i)
                st.task[i] = (char)(rd32() & 0xffu);
            if (n < 16u) st.task[n] = '\0';
        }
        st.drill = (uint8_t)rd32();
        st.follow_state = (FollowState)rd32();
        st.follow_reached = (uint8_t)rd32();
        st.radar_scans = (uint16_t)rd32();
        st.route_scan = (uint16_t)rd32();
        const uint32_t port_accepted = rd32();

        uint16_t frames = 0;
        uint32_t dframes = 0, dbytes = 0;
        const size_t n = Telemetry_Encode(&t, &st, &config, out, capacity,
                                          &frames, &dframes, &dbytes);
        if (n == (size_t)-1) {
            wr32(0xFFFFFFFFu);
            wr32(dframes);
            wr32(dbytes);
            Telemetry_PortResult(false, dframes, dbytes);
        } else {
            wr32(0u);
            wr32((uint32_t)n);
            if (n) fwrite(out, 1, n, stdout);
            /* car.c calls PortResult only for a non-empty delivered block. */
            if (n && port_accepted != 0xFFFFFFFFu)
                Telemetry_PortResult(port_accepted != 0u, frames, (uint32_t)n);
        }
        fflush(stdout);
    }
    return ferror(in) || ferror(stdout) ? 1 : 0;
}
