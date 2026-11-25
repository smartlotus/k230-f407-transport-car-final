#include "aligner.h"
#include <math.h>

void Aligner_Reset(Aligner *a)
{
    a->streak = 0;
    a->last_frame_id = 0;
    a->alignment_frame_id = 0;
    a->transfer_id = 0;
    a->last_u_px = 0.0f;
    a->last_v_px = 0.0f;
    a->have_last = false;
    a->have_transfer = false;
}

static bool obs_usable(const AlignConfig *cfg, const AlignTask *task,
                       const VisionObservation *obs, uint32_t now_ms)
{
    if (!obs->valid || !obs->has_pixels || obs->simulated) return false;
    if (obs->camera_id != VISION_CAMERA_ARM) return false;
    if (now_ms - obs->received_ms > cfg->max_age_ms) return false;
    if (obs->mode != task->mode || obs->station != task->station) return false;
    if (task->target_id != 0 && obs->target_id != task->target_id) return false;
    return true;
}

bool Aligner_Step(Aligner *a, const AlignConfig *cfg, const AlignTask *task,
                  const VisionObservation *obs, const ArmFeedback *arm,
                  uint32_t now_ms, const CameraModel *cam,
                  const CameraArm *cam_arm, const ArmGeom *geom,
                  const ArmReach *reach, AlignResult *out)
{
    if (!a->have_transfer || task->transfer_id != a->transfer_id) {
        /* New transfer: drop all streak state. */
        a->streak = 0;
        a->last_frame_id = 0;
        a->alignment_frame_id = 0;
        a->last_u_px = 0.0f;
        a->last_v_px = 0.0f;
        a->have_last = false;
        a->transfer_id = task->transfer_id;
        a->have_transfer = true;
    }
    if (!obs_usable(cfg, task, obs, now_ms) || !arm->valid) {
        a->streak = 0;
        return false;
    }

    const float theta = (float)arm->actual.yaw_deg * 0.017453292519943295f;
    const float height = arm->actual.lift_mm;
    CameraView view = {theta, height};
    float target_xy[2];
    if (!Cam_PixelToBody(cam, cam_arm, &view, obs->u_px, obs->v_px,
                         task->plane_z_mm, target_xy)) {
        a->streak = 0;
        return false;
    }

    float theta_star, slide_star, base_move[2];
    const ArmSolveStatus status = Arm_Solve(geom, reach, target_xy,
                                            &theta_star, &slide_star,
                                            base_move);

    float tcp_uv[2];
    bool inside = false;
    if (!Arm_TcpPixel(geom, cam, cam_arm, theta, height, arm->actual.slide_mm,
                      task->plane_z_mm, tcp_uv, &inside)) {
        a->streak = 0;
        return false;
    }
    const float eu = obs->u_px - tcp_uv[0];
    const float ev = obs->v_px - tcp_uv[1];
    bool within_tolerance = eu * eu + ev * ev <= cfg->tol_px * cfg->tol_px;
    if (task->planar_tol_mm > 0.0f) {
        float tcp_xy[2];
        Arm_Tcp(geom, theta, arm->actual.slide_mm, tcp_xy);
        const float dx = target_xy[0] - tcp_xy[0];
        const float dy = target_xy[1] - tcp_xy[1];
        within_tolerance = dx * dx + dy * dy <= task->planar_tol_mm * task->planar_tol_mm;
    }

    if (obs->frame_id != a->last_frame_id || !a->have_last) {
        const float du = obs->u_px - a->last_u_px;
        const float dv = obs->v_px - a->last_v_px;
        const bool jump_ok = !a->have_last ||
            (du * du + dv * dv <= cfg->max_step_px * cfg->max_step_px);
        const bool good = within_tolerance && !arm->moving && obs->stable;
        if (good && jump_ok) {
            a->streak++;
        } else if (!jump_ok) {
            a->streak = good ? 1 : 0;   /* jump: this frame starts over */
        } else {
            a->streak = 0;
        }
        if (a->streak >= 1) a->alignment_frame_id = obs->frame_id;
        a->last_frame_id = obs->frame_id;
        a->last_u_px = obs->u_px;
        a->last_v_px = obs->v_px;
        a->have_last = true;
    }

    out->reach = status;
    out->target.yaw_deg = theta_star * 57.295779513082320876f;
    out->target.lift_mm = task->grip_lift_mm;
    out->target.slide_mm = slide_star;
    out->target.gap_mm = task->gap_mm;
    if (status == ARM_OK) {
        out->base_move_mm[0] = 0.0f;
        out->base_move_mm[1] = 0.0f;
    } else {
        out->base_move_mm[0] = base_move[0];
        out->base_move_mm[1] = base_move[1];
    }
    out->error_px[0] = eu;
    out->error_px[1] = ev;
    out->streak = a->streak;
    out->within_tolerance = within_tolerance;
    out->aligned = status == ARM_OK && a->streak >= cfg->frames;
    out->target_frame_id = obs->frame_id;
    out->alignment_frame_id = a->streak >= 1 ? a->alignment_frame_id : 0;
    out->camera_id = obs->camera_id;
    return true;
}
