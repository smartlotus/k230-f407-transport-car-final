#ifndef TRANSPORT_SITE_H
#define TRANSPORT_SITE_H

#include <stdbool.h>
#include <stdint.h>

/* Site parameters (config/site.json, M3-2): survey values the venue fills in,
 * plus the QR-search and raw-dock behaviour built on them. */
typedef struct {
    float turntable_center_mm[2];
    float qr_board_y_mm;
    float search_half_range_mm;
    uint32_t qr_dwell_ms;
    float qr_step_mm;
    float qr_search_speed_mm_s;
    uint32_t qr_timeout_ms;
    float raw_dock_dx_mm;
} SiteConfig;

/* Runtime site state: the configured values plus the effective raw-dock
 * offset, which Site_SetRawDockDx may override (clamped to
 * +-search_half_range_mm). The route is built once; a later override does
 * not rebuild it (online recalibration lands in M4-6). */
typedef struct {
    SiteConfig cfg;
    float raw_dock_dx_mm;
} Site;

void Site_Init(Site *s, const SiteConfig *cfg);
/* Returns the effective offset actually stored (clamped). */
float Site_SetRawDockDx(Site *s, float dx_mm);

/* Known-radius circle fit (Gauss-Newton, contract-free math for the M4-6
 * turntable self-calibration): pts are field-frame samples, radius_mm the
 * known turntable radius, guess[2] the initial centre. Fixed 8 iterations,
 * single precision, no dynamic memory. Returns false when n < 3, the points'
 * angular spread around the fitted centre is under 20 deg, the iteration
 * diverges, or the final rms residual exceeds 15 mm; on success out_center
 * and rms_mm are written. */
bool Site_FitCircleCenter(const float (*pts)[2], unsigned n, float radius_mm,
                          const float guess[2], float out_center[2],
                          float *rms_mm);

#endif
