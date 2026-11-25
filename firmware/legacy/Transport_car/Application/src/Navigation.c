#include "Navigation.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void append(NavigationRoute *route, uint8_t stage, float x, float y, float yaw)
{
    route->points[stage][route->count[stage]++] = (NavigationPose){x, y, yaw};
}

bool Navigation_Build(NavigationRoute *out, const PathPlan_Config *config,
                      bool grid_valid, const uint8_t *grids, uint8_t grid_count)
{
    static path_plan_result_t plan;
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

    for (uint8_t stage = 0; stage < PP_MAX_STAGES; ++stage) {
        out->failed_stage = stage;
        if (!plan.ok[stage] || plan.length[stage] <= 0) return false;
        float x = start->exit_x_mm;
        float y = start->exit_y_mm;
        if (stage == 0u) append(out, stage, x, y, start->exit_yaw_deg);
        for (int edge = 0; edge < plan.length[stage]; ++edge) {
            float sx, sy;
            if (!path_plan_stage_edge_points(stage, plan.edge_path[stage][edge], &sx, &sy, &x, &y)) {
                return false;
            }
            const float heading = atan2f(sx - x, y - sy) * (180.0f / 3.14159265358979323846f);
            append(out, stage, x, y, heading);
        }
        float yaw;
        if (path_plan_stage_docking_yaw(stage, &yaw)) append(out, stage, x, y, yaw);
        if (stage == PP_MAX_STAGES - 1u && start->final_parking_required) {
            append(out, stage, start->park_x_mm, start->park_y_mm, start->park_yaw_deg);
        }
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
