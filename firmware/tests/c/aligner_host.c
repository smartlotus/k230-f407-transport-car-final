/* aligner_host.c — differential-test harness for manip/aligner.c.
 *
 * stdin: u32 n_sequences; per sequence u32 n_cycles then per cycle:
 *   u32 now_ms
 *   task:  u32 transfer_id, u8 mode, u8 station, u8 target_id, u8 pad,
 *          f32 plane_z_mm, f32 grip_lift_mm, f32 gap_mm, f32 planar_tol_mm
 *   cfg:   f32 tol_px, u32 frames, u32 max_age_ms, f32 max_step_px
 *   obs:   u32 received_ms, u32 frame_id, u8 mode, u8 station, u8 target_id,
 *          u8 camera_id, f32 u_px, f32 v_px, u8 valid, u8 has_pixels,
 *          u8 stable, u8 simulated
 *   arm:   u8 valid, u8 moving, f32 yaw_deg, f32 lift_mm, f32 slide_mm, f32 gap_mm
 *   geom:  6 f32 (pivot_x,pivot_y,r_cam,tcp_out,tcp_lat,tcp_below)
 *   reach: 4 f32 (yaw_min,yaw_max,slide_min,slide_max)
 *   cam:   15 f32 model + 4 f32 arm
 * stdout per cycle: u32 ok, u32 reach, 8 f32 (target yaw,lift,slide,gap,
 *   base x,y, err u,v), u32 streak, u32 aligned, u32 target_frame_id,
 *   u32 alignment_frame_id, u32 camera_id.
 */
#include "aligner.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t ru32(void)
{
    uint32_t v;
    if (fread(&v, 4, 1, stdin) != 1) return 0;
    return v;
}

static uint8_t ru8(void)
{
    uint8_t v;
    if (fread(&v, 1, 1, stdin) != 1) return 0;
    return v;
}

static float rf32(void)
{
    uint32_t v = ru32();
    float f;
    memcpy(&f, &v, 4);
    return f;
}

static void wf32(float f)
{
    uint32_t v;
    memcpy(&v, &f, 4);
    fwrite(&v, 4, 1, stdout);
}

static void wu32(uint32_t v) { fwrite(&v, 4, 1, stdout); }

int main(void)
{
    const uint32_t nseq = ru32();
    for (uint32_t s = 0; s < nseq; ++s) {
        const uint32_t ncyc = ru32();
        Aligner a;
        Aligner_Reset(&a);
        for (uint32_t c = 0; c < ncyc; ++c) {
            AlignTask task;
            AlignConfig cfg;
            VisionObservation obs;
            ArmFeedback arm;
            ArmGeom g;
            ArmReach reach;
            CameraModel m;
            CameraArm cam_arm;
            uint32_t now_ms = ru32();
            memset(&task, 0, sizeof task);
            memset(&cfg, 0, sizeof cfg);
            memset(&obs, 0, sizeof obs);
            memset(&arm, 0, sizeof arm);
            task.transfer_id = ru32();
            task.mode = (VisionMode)ru8();
            task.station = (VisionStation)ru8();
            task.target_id = ru8();
            (void)ru8();
            task.plane_z_mm = rf32();
            task.grip_lift_mm = rf32();
            task.gap_mm = rf32();
            task.planar_tol_mm = rf32();
            cfg.tol_px = rf32();
            cfg.frames = (uint8_t)ru32();
            cfg.max_age_ms = ru32();
            cfg.max_step_px = rf32();
            obs.received_ms = ru32();
            obs.frame_id = ru32();
            obs.mode = (VisionMode)ru8();
            obs.station = (VisionStation)ru8();
            obs.target_id = ru8();
            obs.camera_id = ru8();
            obs.u_px = rf32();
            obs.v_px = rf32();
            obs.valid = ru8() != 0;
            obs.has_pixels = ru8() != 0;
            obs.stable = ru8() != 0;
            obs.simulated = ru8() != 0;
            arm.valid = ru8() != 0;
            arm.moving = ru8() != 0;
            arm.actual.yaw_deg = rf32();
            arm.actual.lift_mm = rf32();
            arm.actual.slide_mm = rf32();
            arm.actual.gap_mm = rf32();
            g.pivot_x_mm = rf32(); g.pivot_y_mm = rf32();
            g.r_cam_mm = rf32(); g.tcp_out_mm = rf32();
            g.tcp_lat_mm = rf32(); g.tcp_below_mm = rf32();
            reach.yaw_min_rad = rf32(); reach.yaw_max_rad = rf32();
            reach.slide_min_mm = rf32(); reach.slide_max_mm = rf32();
            m.fx = rf32(); m.fy = rf32(); m.cx = rf32(); m.cy = rf32();
            m.k1 = rf32(); m.k2 = rf32();
            for (unsigned k = 0; k < 9; ++k) m.mount[k] = rf32();
            cam_arm.pivot_x_mm = rf32(); cam_arm.pivot_y_mm = rf32();
            cam_arm.radius_mm = rf32(); cam_arm.lateral_mm = rf32();

            AlignResult out;
            memset(&out, 0, sizeof out);
            const bool ok = Aligner_Step(&a, &cfg, &task, &obs, &arm,
                                         now_ms, &m, &cam_arm, &g, &reach,
                                         &out);
            wu32(ok ? 1u : 0u);
            wu32((uint32_t)out.reach);
            wf32(out.target.yaw_deg); wf32(out.target.lift_mm);
            wf32(out.target.slide_mm); wf32(out.target.gap_mm);
            wf32(out.base_move_mm[0]); wf32(out.base_move_mm[1]);
            wf32(out.error_px[0]); wf32(out.error_px[1]);
            wu32(out.streak); wu32(out.aligned ? 1u : 0u);
            wu32(out.target_frame_id); wu32(out.alignment_frame_id);
            wu32(out.camera_id);
        }
    }
    return 0;
}
