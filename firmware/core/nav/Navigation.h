#ifndef TRANSPORT_NAVIGATION_H
#define TRANSPORT_NAVIGATION_H

#include "path_plan.h"

#define NAVIGATION_MAX_GRIDS 25u
/* Real points plus up to two heading-only inserts per stage (M1-9). */
#define NAVIGATION_MAX_WAYPOINTS (PP_MAX_PATH_LEN + 5)

typedef struct {
    float x_mm, y_mm, yaw_deg;
} NavigationPose;

typedef struct {
    NavigationPose initial;
    NavigationPose points[PP_MAX_STAGES][NAVIGATION_MAX_WAYPOINTS];
    uint8_t count[PP_MAX_STAGES];
    uint8_t failed_stage; /* Zero based, 0xff means all stages are valid. */
    uint8_t zone;
    /* Stages whose heading change had no clearance-allowed node and fell back
     * to turning at the dock (M1-9 constant-heading strategy). */
    uint8_t turn_fallbacks;
    uint8_t turn_fallback_stages; /* bit i is set for an unaudited dock turn */
} NavigationRoute;

typedef struct {
    NavigationPose start;
    NavigationPose points[NAVIGATION_MAX_WAYPOINTS];
    uint8_t count;
} NavigationReturnSegment;

typedef struct {
    NavigationReturnSegment segments[PP_MAX_STAGES - 1];
    uint32_t eta_ms;
    uint8_t count;  /* Zero on failure. */
} NavigationReturn;

typedef struct {
    float speed_mm_s, accel_mm_s2;
    float turn_deg_s, turn_accel_deg_s2;
    uint32_t waypoint_allowance_ms, segment_allowance_ms, reserve_ms;
} NavigationReturnBudget;

/* grid_valid designates a completed scan or an explicit model fixture.
 * raw_dock_dx_mm shifts the raw-area dock along the top lane (M3-2): stages
 * ending at PP_RAW_NODE append a dock point at node4.x + dx, stages leaving
 * it return to node4 first. |dx| < 1 mm leaves the route point-identical. */
bool Navigation_Build(NavigationRoute *out, const PathPlan_Config *config,
                      bool grid_valid, const uint8_t *grids, uint8_t grid_count,
                      float raw_dock_dx_mm);
bool Navigation_At(const NavigationPose *actual, const NavigationPose *target);

/* Reverse only the uninterrupted travelled prefix returned by Navigation_Build.
 * completed_stage is the dock just reached, from 0 (QR return point) through 6.
 * Caller must prove the car stopped there, clear the tool, and retain that exact
 * route and start profile. |out| must be caller-owned static storage. Run one
 * segment at a time through the existing follower in the listed order.
 *
 * No new translation or turn is permitted. ETA uses caller-supplied conservative
 * speeds and acceleration, plus settle per waypoint/segment and an explicit
 * reserve. It is a nominal budget and does not cover future controller holds,
 * blocked corridors or navigation uncertainty; retain those guards.
 */
bool Navigation_BuildReturn(NavigationReturn *out, const NavigationRoute *route,
                            const PathPlan_StartProfile_t *start,
                            uint8_t completed_stage, const NavigationPose *stopped,
                            const NavigationReturnBudget *budget);

#endif
