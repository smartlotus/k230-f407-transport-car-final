/* Path planner node-configuration checks (M1-9): node coordinates must come
 * from PathPlan_Config, not be hardcoded, and out-of-field nodes must fail
 * path_plan_configure. Prints one PASS line per check. */
#include "path_plan.h"
#include <stdio.h>
#include <string.h>

static PathPlan_Config base_config(void)
{
    /* Mirrors firmware/board/car_config.c field_config() for start zone 1 with
     * the field.json M1-9 node table. */
    static const int nodes[PP_MAX_NODES][2] = {
        {150, 150}, {300, 1200}, {300, 2050}, {1200, 2050}, {1200, 340},
        {1200, 1200}, {2050, 1200}, {2050, 340}, {2050, 2050}};
    static const float turn_clearance[PP_MAX_NODES] = {
        96.6f, 96.6f, 96.6f, -3.4f, 86.7f, 77.7f, -3.4f, 88.4f, 81.3f};
    PathPlan_Config cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.start.zone = PP_START_ZONE_1;
    cfg.start.route_node = 0;
    cfg.start.initial_x_mm = 150.0f; cfg.start.initial_y_mm = 150.0f;
    cfg.start.initial_yaw_deg = 0.0f;
    cfg.start.exit_x_mm = 300.0f; cfg.start.exit_y_mm = 340.0f;
    cfg.start.exit_yaw_deg = 0.0f;
    cfg.start.park_x_mm = 150.0f; cfg.start.park_y_mm = 150.0f;
    cfg.start.park_yaw_deg = 0.0f;
    cfg.start.final_parking_required = 1u;
    cfg.zone1_transit_x_mm = 300.0f; cfg.zone1_transit_y_mm = 340.0f;
    cfg.turn_ignore_deg = 5.0f;
    cfg.turn_start_cost_mm = 75.0f;
    cfg.turn_90_cost_mm = 160.0f;
    cfg.turn_min_clearance_mm = 40.0f;
    for (int i = 0; i < PP_MAX_NODES; ++i) {
        cfg.node_x_mm[i] = nodes[i][0];
        cfg.node_y_mm[i] = nodes[i][1];
        cfg.turn_clearance_mm[i] = turn_clearance[i];
    }
    return cfg;
}

static bool plans_differ(const path_plan_result_t *a, const path_plan_result_t *b)
{
    for (int s = 0; s < PP_MAX_STAGES; ++s) {
        if (a->ok[s] != b->ok[s] || a->length[s] != b->length[s] ||
            memcmp(a->edge_path[s], b->edge_path[s],
                   (size_t)a->length[s] * sizeof(int)) != 0)
            return true;
        for (int e = 0; e < a->length[s] && e < b->length[s]; ++e) {
            float asx, asy, atx, aty, bsx, bsy, btx, bty;
            if (!path_plan_stage_edge_points(s, a->edge_path[s][e],
                                             &asx, &asy, &atx, &aty) ||
                !path_plan_stage_edge_points(s, b->edge_path[s][e],
                                             &bsx, &bsy, &btx, &bty))
                continue;
            if (asx != bsx || asy != bsy || atx != btx || aty != bty)
                return true;
        }
    }
    return false;
}

int main(void)
{
    PathPlan_Config cfg = base_config();
    path_plan_result_t base, moved;
    int fails = 0;

    if (!path_plan_configure(&cfg)) {
        puts("FAIL configure base");
        return 1;
    }
    path_plan_run(NULL, 0, &base);

    /* Moving one configured node must change the planned route. */
    cfg.node_x_mm[5] += 400;
    if (!path_plan_configure(&cfg)) {
        puts("FAIL configure moved node");
        ++fails;
    } else {
        path_plan_run(NULL, 0, &moved);
        if (!plans_differ(&base, &moved)) {
            puts("FAIL moved node did not change the route");
            ++fails;
        } else {
            puts("PASS moved node changes route");
        }
    }

    /* Out-of-field nodes are rejected. */
    cfg.node_x_mm[3] = 3000;
    if (path_plan_configure(&cfg)) {
        puts("FAIL out-of-bounds x accepted");
        ++fails;
    } else {
        puts("PASS out-of-bounds x rejected");
    }
    cfg.node_x_mm[3] = -5;
    if (path_plan_configure(&cfg)) {
        puts("FAIL negative node accepted");
        ++fails;
    } else {
        puts("PASS negative node rejected");
    }
    cfg.node_y_mm[8] = 2500;
    if (path_plan_configure(&cfg)) {
        puts("FAIL out-of-bounds y accepted");
        ++fails;
    } else {
        puts("PASS out-of-bounds y rejected");
    }

    /* A valid re-configure still works after the rejections. */
    cfg = base_config();
    if (!path_plan_configure(&cfg)) {
        puts("FAIL re-configure after rejection");
        ++fails;
    } else {
        puts("PASS re-configure after rejection");
    }

    puts(fails ? "FAILED" : "ALL PASS");
    return fails;
}
