#ifndef TRANSPORT_NAVIGATION_H
#define TRANSPORT_NAVIGATION_H

#include "path_plan.h"

#define NAVIGATION_MAX_GRIDS 25u
#define NAVIGATION_MAX_WAYPOINTS (PP_MAX_PATH_LEN + 3)

typedef struct {
    float x_mm, y_mm, yaw_deg;
} NavigationPose;

typedef struct {
    NavigationPose initial;
    NavigationPose points[PP_MAX_STAGES][NAVIGATION_MAX_WAYPOINTS];
    uint8_t count[PP_MAX_STAGES];
    uint8_t failed_stage; /* Zero based, 0xff means all stages are valid. */
    uint8_t zone;
} NavigationRoute;

/* grid_valid designates a completed scan or an explicit model fixture. */
bool Navigation_Build(NavigationRoute *out, const PathPlan_Config *config,
                      bool grid_valid, const uint8_t *grids, uint8_t grid_count);
bool Navigation_At(const NavigationPose *actual, const NavigationPose *target);

#endif
