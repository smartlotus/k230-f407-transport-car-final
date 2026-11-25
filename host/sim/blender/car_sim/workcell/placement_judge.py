"""Independent plan-view scoring for the simulated ring fixtures."""

import math

from vision.placement_score import score_ring_placement


RING_DIAMETER_INCREMENTS_MM = (3., 5., 7., 10., 10., 10.)


def score_flat(target_slot, ring_xy_mm, released_xy_mm, diameter_mm, stable, tilted):
    if released_xy_mm is None or stable is None or tilted is None:
        return score_ring_placement(target_slot, None, placement_state="UNKNOWN", stable=False)
    if not math.isfinite(diameter_mm) or diameter_mm <= 0:
        raise ValueError("Expected the calibrated block diameter")
    if set(ring_xy_mm) != {1, 2, 3}:
        raise ValueError("Expected all three ring centers")
    observed = min(ring_xy_mm, key=lambda slot: math.dist(ring_xy_mm[slot], released_xy_mm))
    offset = math.dist(released_xy_mm, ring_xy_mm[observed])
    outer_margin = 0.
    visible = []
    for ring, increment in enumerate(RING_DIAMETER_INCREMENTS_MM, 1):
        outer_margin += increment / 2
        if offset < outer_margin:
            visible.append(ring)
    zone = min(visible, default=None)
    state = "FELL" if tilted else "IN_RING" if zone else "OUTSIDE"
    score = score_ring_placement(target_slot, observed, scoring_zone=zone, placement_state=state,
                                 stable=stable, tilted=tilted, calibrated=True)
    return {**score, "center_error_mm": offset, "fully_visible_ring_numbers": visible,
            "block_diameter_mm": diameter_mm}
