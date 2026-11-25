#include "Navigation.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void append(NavigationRoute *route, uint8_t stage, float x, float y, float yaw)
{
    if (route->count[stage] < NAVIGATION_MAX_WAYPOINTS)
        route->points[stage][route->count[stage]++] = (NavigationPose){x, y, yaw};
}

static float wrap_deg(float deg)
{
    float d = remainderf(deg, 360.0f);
    if (d > 180.0f) d -= 360.0f;
    if (d <= -180.0f) d += 360.0f;
    return d;
}

/* A route point that can host an in-place turn: a graph node with enough measured
 * clearance, never a start-zone centre (initial pose or park point). */
typedef struct {
    float x_mm, y_mm;
    int node;
} RoutePoint;

static bool zone_center(const PathPlan_StartProfile_t *p, float x, float y)
{
    return (fabsf(x - p->initial_x_mm) <= 0.5f && fabsf(y - p->initial_y_mm) <= 0.5f) ||
           (fabsf(x - p->park_x_mm) <= 0.5f && fabsf(y - p->park_y_mm) <= 0.5f);
}

static bool turn_allowed(const PathPlan_Config *config,
                         const PathPlan_StartProfile_t *p,
                         const RoutePoint *pt)
{
    if (pt->node < 0 || pt->node >= PP_MAX_NODES ||
        zone_center(p, pt->x_mm, pt->y_mm)) return false;
    /* lane_audit measures nodes 0 and 2 at the zone gate positions the planner
     * substitutes for them (zone exits / zone1 transit), which is where route
     * points carrying those node indices actually sit. */
    return config->turn_clearance_mm[pt->node] >= config->turn_min_clearance_mm;
}

bool Navigation_Build(NavigationRoute *out, const PathPlan_Config *config,
                      bool grid_valid, const uint8_t *grids, uint8_t grid_count,
                      float raw_dock_dx_mm)
{
    static path_plan_result_t plan;
    const bool dock_dx = fabsf(raw_dock_dx_mm) >= 1.0f;
    const float dock_x = config ? config->node_x_mm[PP_RAW_NODE] : 0.0f;
    const float dock_y = config ? config->node_y_mm[PP_RAW_NODE] : 0.0f;
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    out->failed_stage = 0u;
    if (!grid_valid || grid_count > NAVIGATION_MAX_GRIDS ||
        (grid_count && grids == NULL)) return false;
    int grid_ids[NAVIGATION_MAX_GRIDS];
    for (uint8_t i = 0; i < grid_count; ++i) {
        if (grids[i] >= NAVIGATION_MAX_GRIDS) return false;
        grid_ids[i] = grids[i];
    }
    if (!path_plan_configure(config)) return false;
    path_plan_run(grid_ids, grid_count, &plan);
    const PathPlan_StartProfile_t *start = path_plan_get_start_profile();

    out->initial = (NavigationPose){start->initial_x_mm, start->initial_y_mm, start->initial_yaw_deg};

    /* Constant-heading strategy (M1-9): each stage turns at most once, at the
     * first route point whose node clearance allows an in-place turn. Points
     * before the turn keep the stage-start heading psi_s, points after it use
     * the docking heading psi_g. A 180 deg change picks the direction that keeps
     * the cumulative net turn small and inserts a psi_s +/- 90 deg heading-only
     * point to fix the direction. net_deg accumulates signed rotation over the
     * whole route (positive = yaw increasing). */
    float net_deg = 0.0f;
    float end_x = 0.0f, end_y = 0.0f;   /* previous stage's final position */
    float psi_prev = start->initial_yaw_deg;

    for (uint8_t stage = 0; stage < PP_MAX_STAGES; ++stage) {
        out->failed_stage = stage;
        if (!plan.ok[stage] || plan.length[stage] <= 0) return false;

        float psi_g;
        if (!path_plan_stage_docking_yaw(stage, &psi_g)) return false;
        const float psi_s = psi_prev;

        int from_node = -1, to_node = -1;
        (void)path_plan_stage_nodes(stage, &from_node, &to_node);
        /* M3-2 raw-dock offset: a stage leaving the raw area starts at the
         * offset dock, so its first route point returns to the node-4 dock
         * and the stage-start turn candidate moves there with it. */
        const bool dock_return = dock_dx && stage > 0u && from_node == PP_RAW_NODE;

        /* Collect the stage's real route points (no headings yet). rt[] holds
         * edge ends, then the dock point, then the park point for stage 7. */
        RoutePoint rt[NAVIGATION_MAX_WAYPOINTS];
        int n = 0, dock_idx = -1;
        if (stage == 0u) {
            rt[n++] = (RoutePoint){start->exit_x_mm, start->exit_y_mm, from_node};
        }
        float x = 0.0f, y = 0.0f;
        for (int edge = 0; edge < plan.length[stage]; ++edge) {
            float sx, sy, ex = 0.0f, ey = 0.0f;
            int ef = -1, et = -1;
            if (!path_plan_stage_edge_points(stage, plan.edge_path[stage][edge],
                                             &sx, &sy, &ex, &ey) ||
                !path_plan_edge_endpoints(plan.edge_path[stage][edge], &ef, &et) ||
                n >= NAVIGATION_MAX_WAYPOINTS - 5) return false;
            x = ex; y = ey;
            rt[n++] = (RoutePoint){x, y, et};
        }
        /* The dock point shares the last edge end's position; it exists so a
         * heading change at the dock needs no extra heading-only node. */
        dock_idx = n;
        rt[n++] = (RoutePoint){x, y, to_node};
        /* M3-2: stages ending at the raw area append the offset dock point
         * (same heading, assigned below with the rest of the psi_g tail). */
        if (dock_dx && to_node == PP_RAW_NODE)
            rt[n++] = (RoutePoint){dock_x + raw_dock_dx_mm, dock_y, to_node};
        if (dock_return) {
            /* Return to the node-4 dock before the stage's own route; the
             * injected point keeps the stage-start heading (psi_s below). */
            memmove(rt + 1, rt, (size_t)n * sizeof(rt[0]));
            rt[0] = (RoutePoint){dock_x, dock_y, from_node};
            ++n;
            ++dock_idx;                 /* memmove shifted every index */
        }
        if (stage == PP_MAX_STAGES - 1u && start->final_parking_required) {
            rt[n++] = (RoutePoint){start->park_x_mm, start->park_y_mm, -1};
        }

        const float diff = wrap_deg(psi_g - psi_s);
        const bool need_turn = fabsf(diff) > 0.01f;
        const bool is_180 = need_turn && fabsf(fabsf(diff) - 180.0f) < 0.5f;

        /* First clearance-allowed turn point: the stage start (previous dock,
         * a virtual point for stage > 0) then each real route point in order. */
        int tc = -2;                    /* -2 none, -1 stage start, >=0 rt index */
        if (need_turn) {
            /* With the raw-dock offset the stage starts at the offset dock,
             * not at a turn-cleared node: the return point rt[0] hosts the
             * turn instead (it is scanned below like any route point). */
            if (stage > 0u && !dock_return) {
                const RoutePoint st = {end_x, end_y, from_node};
                if (turn_allowed(config, start, &st)) tc = -1;
            }
            if (tc == -2) {
                for (int i = 0; i < n; ++i) {
                    if (turn_allowed(config, start, &rt[i])) { tc = i; break; }
                }
            }
        }
        bool fallback = false;
        if (need_turn && tc == -2) {
            tc = dock_idx;              /* no allowed node: turn at the dock */
            fallback = true;
            ++out->turn_fallbacks;
            out->turn_fallback_stages |= (uint8_t)(1u << stage);
        }

        /* Signed rotation for the cumulative net turn. */
        float turn_yaw_mid = 0.0f;      /* psi_s +/- 90 deg for the 180 deg split */
        if (need_turn) {
            if (is_180) {
                const float dir = fabsf(net_deg + 180.0f) <= fabsf(net_deg - 180.0f)
                                      ? 1.0f : -1.0f;
                turn_yaw_mid = wrap_deg(psi_s + dir * 90.0f);
                net_deg += dir * 180.0f;
            } else {
                net_deg += diff;
            }
        }

        if (!need_turn || tc == -1) {
            /* No turn, or the turn happens at the stage start: prepend a
             * heading-only point at the current position, then psi_g everywhere. */
            if (need_turn) {
                if (is_180) append(out, stage, end_x, end_y, turn_yaw_mid);
                append(out, stage, end_x, end_y, psi_g);
            }
            for (int i = 0; i < n; ++i)
                append(out, stage, rt[i].x_mm, rt[i].y_mm, psi_g);
        } else if (tc == dock_idx || fallback) {
            /* Turn expressed by the dock point itself: everything before keeps
             * psi_s, the dock (and park) carry psi_g. A 180 deg split inserts one
             * heading-only intermediate at the dock position first. */
            for (int i = 0; i < dock_idx; ++i)
                append(out, stage, rt[i].x_mm, rt[i].y_mm, psi_s);
            if (is_180)
                append(out, stage, rt[dock_idx].x_mm, rt[dock_idx].y_mm, turn_yaw_mid);
            for (int i = dock_idx; i < n; ++i)
                append(out, stage, rt[i].x_mm, rt[i].y_mm, psi_g);
        } else {
            /* Mid-route turn: the node keeps psi_s, heading-only point(s) after
             * it carry the new heading, the rest of the stage uses psi_g. */
            for (int i = 0; i <= tc; ++i)
                append(out, stage, rt[i].x_mm, rt[i].y_mm, psi_s);
            if (is_180) append(out, stage, rt[tc].x_mm, rt[tc].y_mm, turn_yaw_mid);
            append(out, stage, rt[tc].x_mm, rt[tc].y_mm, psi_g);
            for (int i = tc + 1; i < n; ++i)
                append(out, stage, rt[i].x_mm, rt[i].y_mm, psi_g);
        }

        end_x = rt[n - 1].x_mm;
        end_y = rt[n - 1].y_mm;
        psi_prev = psi_g;
    }
    out->zone = plan.start_zone;
    out->failed_stage = UINT8_MAX;
    return true;
}

bool Navigation_At(const NavigationPose *actual, const NavigationPose *target)
{
    return isfinite(actual->x_mm) && isfinite(actual->y_mm) && isfinite(actual->yaw_deg) &&
           hypotf(target->x_mm - actual->x_mm, target->y_mm - actual->y_mm) <= 15.0f &&
           fabsf(remainderf(target->yaw_deg - actual->yaw_deg, 360.0f)) <= 3.0f;
}

static bool pose_valid(const NavigationPose *p)
{
    return p->x_mm >= 0.0f && p->x_mm <= 2400.0f &&
           p->y_mm >= 0.0f && p->y_mm <= 2400.0f &&
           p->yaw_deg >= -180.0f && p->yaw_deg <= 180.0f;
}

static NavigationPose end_of(const NavigationRoute *route, uint8_t stage)
{
    return route->points[stage][route->count[stage] - 1u];
}

static bool reverse_waypoint(NavigationReturnSegment *segment, NavigationPose point,
                             const NavigationReturnBudget *budget, double *elapsed_ms)
{
    const NavigationPose last = segment->count == 0u ? segment->start :
                                segment->points[segment->count - 1u];
    const float distance = hypotf(point.x_mm - last.x_mm, point.y_mm - last.y_mm);
    const float rotation = fabsf(wrap_deg(point.yaw_deg - last.yaw_deg));
    if (distance == 0.0f && rotation == 0.0f) return true;
    /* The follower treats <=1 mm as an in-place turn and does not traverse it. */
    if (segment->count >= NAVIGATION_MAX_WAYPOINTS ||
        (distance > 0.0f && distance <= 1.0f) ||
        /* Ambiguous half-turns must use the outbound route's split heading. */
        rotation >= 179.5f) return false;
    segment->points[segment->count++] = point;
    if (distance > 0.0f)
        *elapsed_ms += 1000.0 * ((double)distance / budget->speed_mm_s +
                               (double)budget->speed_mm_s / budget->accel_mm_s2);
    if (rotation > 0.0f)
        *elapsed_ms += 1000.0 * ((double)rotation / budget->turn_deg_s +
                               (double)budget->turn_deg_s / budget->turn_accel_deg_s2);
    *elapsed_ms += budget->waypoint_allowance_ms;
    return true;
}

bool Navigation_BuildReturn(NavigationReturn *out, const NavigationRoute *route,
                            const PathPlan_StartProfile_t *start,
                            uint8_t completed_stage, const NavigationPose *stopped,
                            const NavigationReturnBudget *budget)
{
    if (out == NULL) return false;
    out->count = 0u;
    out->eta_ms = 0u;
    if (!route || !start || !stopped || !budget || completed_stage >= PP_MAX_STAGES - 1u ||
        route->failed_stage != UINT8_MAX || (route->zone != 1u && route->zone != 2u) ||
        route->zone != start->zone || !start->final_parking_required ||
        !pose_valid(&route->initial) || !isfinite(budget->speed_mm_s) || budget->speed_mm_s <= 0.0f ||
        !isfinite(budget->accel_mm_s2) || budget->accel_mm_s2 <= 0.0f ||
        !isfinite(budget->turn_deg_s) || budget->turn_deg_s <= 0.0f ||
        !isfinite(budget->turn_accel_deg_s2) || budget->turn_accel_deg_s2 <= 0.0f)
        return false;
    /* Use the traversed start-to-gate segment to park, including its heading.
     * Profiles with a separate park pose require a separately audited connector. */
    if (start->initial_x_mm != route->initial.x_mm || start->initial_y_mm != route->initial.y_mm ||
        start->initial_yaw_deg != route->initial.yaw_deg ||
        start->park_x_mm != route->initial.x_mm || start->park_y_mm != route->initial.y_mm ||
        start->park_yaw_deg != route->initial.yaw_deg) return false;
    for (uint8_t stage = 0u; stage <= completed_stage; ++stage) {
        if (!route->count[stage] || route->count[stage] > NAVIGATION_MAX_WAYPOINTS ||
            (route->turn_fallback_stages & (1u << stage))) return false;
        for (uint8_t i = 0u; i < route->count[stage]; ++i) {
            if (!pose_valid(&route->points[stage][i])) return false;
        }
    }
    const NavigationPose dock = end_of(route, completed_stage);
    if (!Navigation_At(stopped, &dock)) return false;

    /* Outbound follower turns at the segment START, then translates at its
     * destination heading. Reverse that event order: translate with the same
     * heading, then undo the turn in place, at its original node. */
    double elapsed_ms = budget->reserve_ms;
    const uint8_t total = completed_stage + 1u;
    for (uint8_t n = 0u; n < total; ++n) {
        const uint8_t stage = completed_stage - n;
        NavigationReturnSegment *segment = &out->segments[n];
        segment->count = 0u;
        segment->start = end_of(route, stage);
        for (uint8_t i = route->count[stage]; i > 0u; --i) {
            const NavigationPose b = route->points[stage][i - 1u];
            const NavigationPose a = i > 1u ? route->points[stage][i - 2u] :
                                     stage > 0u ? end_of(route, stage - 1u) : route->initial;
            const NavigationPose before_turn = {a.x_mm, a.y_mm, b.yaw_deg};
            if (!reverse_waypoint(segment, before_turn, budget, &elapsed_ms) ||
                !reverse_waypoint(segment, a, budget, &elapsed_ms)) return false;
        }
        if (!segment->count) return false;
        elapsed_ms += budget->segment_allowance_ms;
    }
    if (!(elapsed_ms > 0.0 && elapsed_ms <= UINT32_MAX)) return false;
    out->eta_ms = (uint32_t)ceil(elapsed_ms);
    out->count = total;
    return true;
}
