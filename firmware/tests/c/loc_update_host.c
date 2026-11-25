/* Binary host for Loc_Update differential tests (docs/contracts/localizer-update.md).
 *
 * stdin: u32 ncases, then per case u32 blob_len + blob.
 * Blob layout (little-endian, cursor-parsed):
 *   u8 enabled_kind_count, u8 enabled_kinds[4], u8 landmark_count, u8 min_score, u8 pad
 *   landmarks[lm]: u8 kind, u8 pad[3], f32 x_mm, f32 y_mm
 *   f32 sigma_px, sigma_model_mm, trusted_radius_mm
 *   f32 occlude_half_x_mm, occlude_half_y_mm
 *   f32 cand_max_mm, assoc_chi2, baseline_mm, pair_residual_mm, inlier_mm
 *   f32 cost_per_mm, cost_per_rad
 *   f32 ambiguity_cost, ambiguity_mm, ambiguity_rad
 *   f32 hyp_gate_mm, hyp_gate_rad, reloc_gate_mm, reloc_gate_rad
 *   f32 pose_chi2, point_chi2
 *   f32 point_confirm_mm, point_confirm_rad, u32 point_confirm_ms   (M2-4c)
 *   u32 max_delay_ms, latency_ms
 *   f32 reloc_sigma_mm, reloc_sigma_rad
 *   f32 fx, fy, cx, cy, k1, k2, mount[9]
 *   f32 pivot_x_mm, pivot_y_mm, radius_mm, lateral_mm
 *   f32 theta_rad, height_mm
 *   u32 received_ms, age_ms; u8 point_count, u8 pad[3]
 *   points[np]: u8 kind, u8 score, u16 u, u16 v
 *   u8 hist_count, u8 pad[3]
 *   hist[nh]: u32 ms, f32 x_mm, y_mm, yaw_rad   (chronological, oldest first)
 *   f32 pose_x, pose_y, pose_yaw               (current pose)
 *   f32 P[9]                                   (row-major)
 *   u32 now_ms; u8 reloc, u8 pad[3]
 *   u8 pt_pending_valid, u8 pad[3], f32 pt_pending_d[3], u32 pt_pending_tf  (M2-4c)
 *
 * stdout per case:
 *   u8 status, usable_points, candidate_points, matches, pad
 *   u8 landmark[8], u8 pad[3]
 *   f32 d2, dx_mm, dy_mm, dyaw_rad
 *   f32 measured[3]
 *   u32 prior_ok, f32 prior[3]
 *   f32 P_new[9]
 *   f32 pose_new[3]
 *   f32 hist_new[hist_count][3]                (chronological)
 *   u8 pt_pending_valid, u8 pad[3], f32 pt_pending_d[3], u32 pt_pending_tf
 */
#include "loc_update.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct { const uint8_t *p, *end; } Cur;

static int need(Cur *c, size_t n)
{
    if ((size_t)(c->end - c->p) < n) return 0;
    c->p += n;
    return 1;
}
static uint8_t r8(Cur *c) { if (!need(c, 1)) return 0; return c->p[-1]; }
static uint16_t r16(Cur *c)
{
    uint16_t v;
    if (!need(c, 2)) return 0;
    memcpy(&v, c->p - 2, 2);
    return v;
}
static uint32_t r32(Cur *c)
{
    uint32_t v;
    if (!need(c, 4)) return 0;
    memcpy(&v, c->p - 4, 4);
    return v;
}
static float rf(Cur *c)
{
    float v;
    if (!need(c, 4)) return 0.0f;
    memcpy(&v, c->p - 4, 4);
    return v;
}
static void skip(Cur *c, size_t n) { (void)need(c, n); }

int main(void)
{
    uint32_t ncases = 0;
    if (fread(&ncases, 4, 1, stdin) != 1) return 1;
    for (uint32_t ci = 0; ci < ncases; ++ci) {
        uint32_t blen = 0;
        if (fread(&blen, 4, 1, stdin) != 1) return 1;
        uint8_t *blob = malloc(blen ? blen : 1);
        if (!blob) return 1;
        if (blen && fread(blob, 1, blen, stdin) != blen) return 1;
        Cur c = {blob, blob + blen};

        LocUpdateConfig cfg;
        LocLandmark lms[64];
        uint8_t enabled_kinds[4];
        CameraModel cam;
        CameraArm arm;
        CameraView view;
        VisionFeatures frame;
        static Localizer loc;
        uint8_t hist_count;
        uint32_t hist_ms[64];
        Pose2 hist_pose[64];
        float p_in[9];
        Pose2 pose_in;
        uint32_t now_ms;

        memset(&cfg, 0, sizeof(cfg));
        memset(&cam, 0, sizeof(cam));
        memset(&frame, 0, sizeof(frame));
        memset(&loc, 0, sizeof(loc));

        cfg.enabled_kind_count = r8(&c);
        if (cfg.enabled_kind_count > 4u) cfg.enabled_kind_count = 4u;
        for (int i = 0; i < 4; ++i) enabled_kinds[i] = r8(&c);
        cfg.enabled_kinds = enabled_kinds;
        cfg.landmark_count = r8(&c);
        if (cfg.landmark_count > 64u) cfg.landmark_count = 64u;
        cfg.min_score = r8(&c);
        skip(&c, 1);
        cfg.landmarks = lms;
        for (uint32_t i = 0; i < cfg.landmark_count && i < 64; ++i) {
            lms[i].kind = r8(&c);
            skip(&c, 3);
            lms[i].x_mm = rf(&c);
            lms[i].y_mm = rf(&c);
        }
        cfg.sigma_px = rf(&c);
        cfg.sigma_model_mm = rf(&c);
        cfg.trusted_radius_mm = rf(&c);
        cfg.occlude_half_x_mm = rf(&c);
        cfg.occlude_half_y_mm = rf(&c);
        cfg.cand_max_mm = rf(&c);
        cfg.assoc_chi2 = rf(&c);
        cfg.baseline_mm = rf(&c);
        cfg.pair_residual_mm = rf(&c);
        cfg.inlier_mm = rf(&c);
        cfg.cost_per_mm = rf(&c);
        cfg.cost_per_rad = rf(&c);
        cfg.ambiguity_cost = rf(&c);
        cfg.ambiguity_mm = rf(&c);
        cfg.ambiguity_rad = rf(&c);
        cfg.hyp_gate_mm = rf(&c);
        cfg.hyp_gate_rad = rf(&c);
        cfg.reloc_gate_mm = rf(&c);
        cfg.reloc_gate_rad = rf(&c);
        cfg.pose_chi2 = rf(&c);
        cfg.point_chi2 = rf(&c);
        cfg.point_confirm_mm = rf(&c);
        cfg.point_confirm_rad = rf(&c);
        cfg.point_confirm_ms = r32(&c);
        cfg.max_delay_ms = r32(&c);
        cfg.latency_ms = r32(&c);
        cfg.reloc_sigma_mm = rf(&c);
        cfg.reloc_sigma_rad = rf(&c);

        cam.fx = rf(&c); cam.fy = rf(&c); cam.cx = rf(&c);
        cam.cy = rf(&c); cam.k1 = rf(&c); cam.k2 = rf(&c);
        for (int i = 0; i < 9; ++i) cam.mount[i] = rf(&c);
        arm.pivot_x_mm = rf(&c); arm.pivot_y_mm = rf(&c);
        arm.radius_mm = rf(&c); arm.lateral_mm = rf(&c);
        view.theta_rad = rf(&c); view.height_mm = rf(&c);

        frame.received_ms = r32(&c);
        frame.age_ms = (uint16_t)r32(&c);
        frame.point_count = r8(&c);
        skip(&c, 3);
        for (uint32_t i = 0; i < frame.point_count && i < VISION_MAX_POINTS; ++i) {
            frame.points[i].kind = r8(&c);
            frame.points[i].score = r8(&c);
            frame.points[i].u = r16(&c);
            frame.points[i].v = r16(&c);
        }

        hist_count = r8(&c);
        skip(&c, 3);
        for (uint32_t i = 0; i < hist_count && i < 64; ++i) {
            hist_ms[i] = r32(&c);
            hist_pose[i].x_mm = rf(&c);
            hist_pose[i].y_mm = rf(&c);
            hist_pose[i].yaw_rad = rf(&c);
        }
        pose_in.x_mm = rf(&c);
        pose_in.y_mm = rf(&c);
        pose_in.yaw_rad = rf(&c);
        for (int i = 0; i < 9; ++i) p_in[i] = rf(&c);
        now_ms = r32(&c);
        /* reloc byte: 0 track update, 1 reloc update, 2 reloc solve-only
         * (Loc_Solve: fills the result, never mutates loc). */
        const uint8_t reloc_mode = r8(&c);
        const bool reloc = reloc_mode != 0u;
        const bool solve = reloc_mode == 2u;
        skip(&c, 3);
        /* M2-4c pending single-point confirm state (contract 4.2). */
        const bool pc_valid = r8(&c) != 0u;
        skip(&c, 3);
        const float pc_d0 = rf(&c), pc_d1 = rf(&c), pc_d2 = rf(&c);
        const uint32_t pc_tf = r32(&c);

        /* Optional appended edge section (M2-6a): present only in blobs
         * that carry it; old point-only cases end here. */
        LocMapEdge map_edges[32];
        uint8_t enabled_edge_kinds[4];
        uint8_t edge_mode = 0;      /* 0 none, 1 Loc_UpdateEdges only */
        uint8_t edge_count = 0;
        VisionEdge vedges[2];
        if ((size_t)(c.end - c.p) >= 4u) {
            edge_mode = r8(&c);
            cfg.enabled_edge_kind_count = r8(&c);
            if (cfg.enabled_edge_kind_count > 4u) cfg.enabled_edge_kind_count = 4u;
            for (int i = 0; i < 4; ++i) enabled_edge_kinds[i] = r8(&c);
            cfg.enabled_edge_kinds = enabled_edge_kinds;
            cfg.edge_min_score = r8(&c);
            skip(&c, 3);
            cfg.edge_min_len_mm = rf(&c);
            cfg.edge_sigma_mm = rf(&c);
            cfg.edge_sigma_rad = rf(&c);
            cfg.edge_gate_rad = rf(&c);
            cfg.edge_gate_mm = rf(&c);
            cfg.edge_end_margin_mm = rf(&c);
            cfg.edge_chi2 = rf(&c);
            uint8_t me_count = r8(&c);
            skip(&c, 3);
            if (me_count > 32u) me_count = 32u;
            cfg.map_edge_count = me_count;
            cfg.map_edges = map_edges;
            for (uint32_t i = 0; i < me_count; ++i) {
                map_edges[i].kind = r8(&c);
                skip(&c, 3);
                map_edges[i].x1_mm = rf(&c);
                map_edges[i].y1_mm = rf(&c);
                map_edges[i].x2_mm = rf(&c);
                map_edges[i].y2_mm = rf(&c);
            }
            edge_count = r8(&c);
            skip(&c, 3);
            for (uint32_t i = 0; i < edge_count && i < 2u; ++i) {
                vedges[i].kind = r8(&c);
                vedges[i].score = r8(&c);
                vedges[i].u1 = r16(&c);
                vedges[i].v1 = r16(&c);
                vedges[i].u2 = r16(&c);
                vedges[i].v2 = r16(&c);
            }
            frame.edge_count = edge_count > 2u ? 2u : edge_count;
            memcpy(frame.edges, vedges, sizeof(vedges));
        }
        free(blob);
        if (c.p != c.end) { /* tolerate trailing pad */ }

        /* Rebuild the localizer: chronological history, newest = last. */
        loc.initialised = true;
        loc.count = (uint8_t)(hist_count > 64 ? 64 : hist_count);
        loc.newest = (uint8_t)(loc.count ? loc.count - 1 : 0);
        for (uint32_t i = 0; i < loc.count; ++i) {
            loc.history[i].ms = hist_ms[i];
            loc.history[i].pose = hist_pose[i];
        }
        loc.pose = pose_in;
        memcpy(loc.P, p_in, sizeof(p_in));
        loc.pt_pending_valid = pc_valid;
        loc.pt_pending_d[0] = pc_d0; loc.pt_pending_d[1] = pc_d1;
        loc.pt_pending_d[2] = pc_d2;
        loc.pt_pending_tf = pc_tf;

        /* The prior the update used: interpolate before Loc_Update mutates. */
        Pose2 prior = {0.0f, 0.0f, 0.0f};
        const bool prior_ok = Loc_PoseAt(&loc, frame.received_ms - frame.age_ms -
                                         cfg.latency_ms, &prior);

        LocUpdateResult out;
        LocEdgeResult eout;
        LocUpdateStatus st = LOCU_CAMERA;
        if (edge_mode == 1u) {
            memset(&eout, 0, sizeof(eout));
            Loc_UpdateEdges(&loc, &cfg, &cam, &arm, &view, &frame,
                            now_ms, reloc, &eout);
            st = LOCU_CAMERA; /* marker: edge record follows */
        } else {
            st = solve
                ? Loc_Solve(&loc, &cfg, &cam, &arm, &view, &frame, now_ms, true, &out)
                : Loc_Update(&loc, &cfg, &cam, &arm, &view, &frame, now_ms,
                             reloc, &out);
        }

        /* Output. hist poses are emitted in ring-index order which equals
         * chronological order for the linear fill used here. */
        if (edge_mode == 1u) {
            /* Edge record: hdr[0]=255 marker, then count/status/map_edge/d2
             * and the summed delta; same P/pose/hist trailer as points. */
            uint8_t eh[32];
            memset(eh, 0, sizeof(eh));
            eh[0] = 255u;
            eh[1] = eout.count;
            eh[2] = (uint8_t)eout.status[0];
            eh[3] = (uint8_t)eout.status[1];
            eh[8] = eout.map_edge[0];
            eh[9] = eout.map_edge[1];
            fwrite(eh, 1, 32, stdout);
            float ev[7 + 9 + 3];
            ev[0] = eout.d2[0]; ev[1] = eout.d2[1];
            ev[2] = eout.dx_mm; ev[3] = eout.dy_mm; ev[4] = eout.dyaw_rad;
            ev[5] = prior_ok ? 1.0f : 0.0f;
            ev[6] = prior.x_mm; /* prior[0] only; py/yaw below */
            memcpy(&ev[7], loc.P, 9 * sizeof(float));
            ev[16] = loc.pose.x_mm; ev[17] = loc.pose.y_mm;
            ev[18] = loc.pose.yaw_rad;
            fwrite(ev, sizeof(float), 19, stdout);
            /* prior y/yaw packed into spare slots for completeness */
            float pr[2] = {prior.y_mm, prior.yaw_rad};
            fwrite(pr, sizeof(float), 2, stdout);
            for (uint32_t i = 0; i < loc.count; ++i) {
                float hp[3] = {loc.history[i].pose.x_mm,
                               loc.history[i].pose.y_mm,
                               loc.history[i].pose.yaw_rad};
                fwrite(hp, sizeof(float), 3, stdout);
            }
            uint8_t ph[4] = {(uint8_t)(loc.pt_pending_valid ? 1u : 0u), 0, 0, 0};
            float pd[3] = {loc.pt_pending_d[0], loc.pt_pending_d[1],
                           loc.pt_pending_d[2]};
            fwrite(ph, 1, 4, stdout);
            fwrite(pd, sizeof(float), 3, stdout);
            fwrite(&loc.pt_pending_tf, 4, 1, stdout);
            fflush(stdout);
            continue;
        }
        uint8_t hdr[32];
        memset(hdr, 0, sizeof(hdr));
        hdr[0] = (uint8_t)st;
        hdr[1] = out.usable_points;
        hdr[2] = out.candidate_points;
        hdr[3] = out.matches;
        memcpy(hdr + 8, out.landmark, 8);
        /* prior slot filled below from the pre-update state */
        fwrite(hdr, 1, 32, stdout);

        float vals[4 + 3 + 1 + 3 + 9 + 3];
        vals[0] = out.d2; vals[1] = out.dx_mm; vals[2] = out.dy_mm;
        vals[3] = out.dyaw_rad;
        vals[4] = out.measured.x_mm; vals[5] = out.measured.y_mm;
        vals[6] = out.measured.yaw_rad;
        vals[7] = prior_ok ? 1.0f : 0.0f;
        vals[8] = prior.x_mm; vals[9] = prior.y_mm; vals[10] = prior.yaw_rad;
        memcpy(&vals[11], loc.P, 9 * sizeof(float));
        vals[20] = loc.pose.x_mm; vals[21] = loc.pose.y_mm; vals[22] = loc.pose.yaw_rad;
        fwrite(vals, sizeof(float), 23, stdout);
        for (uint32_t i = 0; i < loc.count; ++i) {
            float hp[3] = {loc.history[i].pose.x_mm, loc.history[i].pose.y_mm,
                           loc.history[i].pose.yaw_rad};
            fwrite(hp, sizeof(float), 3, stdout);
        }
        uint8_t ph[4] = {(uint8_t)(loc.pt_pending_valid ? 1u : 0u), 0, 0, 0};
        float pd[3] = {loc.pt_pending_d[0], loc.pt_pending_d[1],
                       loc.pt_pending_d[2]};
        fwrite(ph, 1, 4, stdout);
        fwrite(pd, sizeof(float), 3, stdout);
        fwrite(&loc.pt_pending_tf, 4, 1, stdout);
        fflush(stdout);
    }
    return ferror(stdin) ? 1 : 0;
}
