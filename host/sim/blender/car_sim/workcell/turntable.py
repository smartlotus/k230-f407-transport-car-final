"""Bounded simulated tray motion and the stop-window feedback contract."""

from dataclasses import dataclass
import math


STEP_RAD = math.tau / 3
CAMERA_FEEDBACK_MAX_AGE_MS = 175
CLOSE_MS = 110
CLOSE_MARGIN_MS = 70


@dataclass(frozen=True)
class Turntable:
    direction: int
    revolution_ms: int
    dwell_ms: int
    phase: int = 0
    stop_error_deg: tuple = (0., 0., 0.)

    def __post_init__(self):
        if (self.direction not in (-1, 1) or not 6000 <= self.revolution_ms <= 10000
                or self.dwell_ms < 0 or len(self.stop_error_deg) != 3
                or any(not math.isfinite(x) or abs(x) > 4 for x in self.stop_error_deg)):
            raise ValueError("Turntable outside the declared fixture range")

    def stop_start_ms(self, index):
        return round(index * (self.dwell_ms + self.revolution_ms / 3))

    def angle_at_stop(self, index):
        offset = math.radians(self.stop_error_deg[index % 3])
        return (self.phase + self.direction * index) * STEP_RAD + offset

    def state(self, stamp_ms):
        if stamp_ms < 0:
            raise ValueError("Use the tray session's monotonic clock")
        span = self.dwell_ms + self.revolution_ms / 3
        index = int(stamp_ms / span)
        if self.stop_start_ms(index + 1) <= stamp_ms:
            index += 1
        start, end = self.stop_start_ms(index), self.stop_start_ms(index + 1)
        deadline = start + self.dwell_ms
        position = self.angle_at_stop(index)
        if stamp_ms < deadline:
            return position, {"stop_id": index, "moving": False, "stop_until_ms": deadline}
        fraction = (stamp_ms - deadline) / (end - deadline)
        next_position = self.angle_at_stop(index + 1)
        return position + fraction * (next_position - position), {
            "stop_id": None, "moving": True, "stop_until_ms": None,
        }


def close_window(at_exposure, current, now_ms):
    """Determine whether the actuator has time to finish closing before rotation."""
    result = {"allow": False, "completion_ms": now_ms + CLOSE_MS, "remaining_dwell_ms": None}
    for sample in (at_exposure, current):
        if not 0 <= now_ms - sample["sampled_ms"] <= CAMERA_FEEDBACK_MAX_AGE_MS:
            return {**result, "reason": "TRAY_FEEDBACK_STALE"}
    if at_exposure["moving"] or current["moving"]:
        return {**result, "reason": "TRAY_MOVING"}
    if at_exposure["stop_id"] != current["stop_id"] or at_exposure["stop_id"] is None:
        return {**result, "reason": "TRAY_STOP_CHANGED"}
    deadline = min(at_exposure["stop_until_ms"], current["stop_until_ms"])
    remaining = deadline - now_ms
    allowed = remaining >= CLOSE_MS + CLOSE_MARGIN_MS
    return {**result, "allow": allowed, "remaining_dwell_ms": remaining,
            "reason": "TRAY_WINDOW_CONFIRMED" if allowed else "DWELL_TOO_SHORT"}


@dataclass(frozen=True)
class TrayCase:
    motion: Turntable
    expected_count: int = 0
    release_fault: str | None = None
    feedback_delay_ms: int = 0


TIMED_CASES = {
    "tray-cw-6s": TrayCase(Turntable(1, 6000, 3100, 1, (.6, -.45, .35)), 3),
    "tray-ccw-10s": TrayCase(Turntable(-1, 10000, 3100, 2, (-.55, .4, -.35)), 3),
    "tray-short-dwell": TrayCase(Turntable(1, 8000, 925)),
    "tray-continuous": TrayCase(Turntable(-1, 8000, 0)),
    "tray-stale-feedback": TrayCase(Turntable(1, 8000, 3100), feedback_delay_ms=240),
    "tray-bay-miss": TrayCase(Turntable(1, 6000, 3100), release_fault="bay-miss"),
    "tray-link-unresolved": TrayCase(Turntable(1, 6000, 3100), release_fault="drop-done-and-query"),
}
