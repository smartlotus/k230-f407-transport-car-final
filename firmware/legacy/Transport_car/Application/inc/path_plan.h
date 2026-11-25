#ifndef TRANSPORT_PATH_PLAN_H
#define TRANSPORT_PATH_PLAN_H

#include <stdbool.h>
#include <stdint.h>

#define PP_MAX_NODES 9
#define PP_MAX_EDGES 12
#define PP_MAX_STAGES 8
#define PP_MAX_OBSTACLE_EDGES PP_MAX_EDGES
#define PP_MAX_PATH_LEN (2 * PP_MAX_EDGES)
#define PP_START_ZONE_1 1u
#define PP_START_ZONE_2 2u

typedef struct {
    uint8_t zone;
    int route_node;
    float initial_x_mm, initial_y_mm, initial_yaw_deg;
    float exit_x_mm, exit_y_mm, exit_yaw_deg;
    float park_x_mm, park_y_mm, park_yaw_deg;
    uint8_t final_parking_required;
} PathPlan_StartProfile_t;

typedef struct {
    PathPlan_StartProfile_t start;
    float zone1_transit_x_mm, zone1_transit_y_mm; /* Other zone's safe pass-through. */
    float turn_ignore_deg, turn_start_cost_mm, turn_90_cost_mm;
} PathPlan_Config;

typedef struct {
    uint8_t start_zone;
    int ok[PP_MAX_STAGES], length[PP_MAX_STAGES], distance_mm[PP_MAX_STAGES];
    int turn_count[PP_MAX_STAGES], edge_path[PP_MAX_STAGES][PP_MAX_PATH_LEN];
    float turn_degrees[PP_MAX_STAGES], total_cost[PP_MAX_STAGES];
} path_plan_result_t;

/* The imported planner uses a private static workspace. Call serially. */
bool path_plan_configure(const PathPlan_Config *config);
uint8_t path_plan_get_start_zone(void);
const PathPlan_StartProfile_t *path_plan_get_start_profile(void);
int grid_to_edges(int grid_id, int edges_out[2]);
void path_plan_run(const int *grid_ids, int grid_count, path_plan_result_t *result);
int path_plan_stage_edge_points(int stage, int signed_edge,
                                float *start_x_mm, float *start_y_mm,
                                float *target_x_mm, float *target_y_mm);
int path_plan_stage_docking_yaw(int stage, float *yaw_deg);

#endif
