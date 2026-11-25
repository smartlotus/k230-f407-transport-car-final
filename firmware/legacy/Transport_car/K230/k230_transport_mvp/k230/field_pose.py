"""Independent body pose from surveyed floor landmarks and a fixed camera profile."""

import math


def estimate_pose(observations, landmarks, h):
    """Fit a planar rigid transform to metric body points and known map points."""
    points = []
    occupied = set()
    for tag, u, v in observations:
        if tag not in landmarks:
            continue
        if tag in occupied or not math.isfinite(u) or not math.isfinite(v):
            return None
        occupied.add(tag)
        scale = h[6] * u + h[7] * v + h[8]
        if abs(scale) < 1e-8:
            return None
        bx = (h[0] * u + h[1] * v + h[2]) / scale
        by = (h[3] * u + h[4] * v + h[5]) / scale
        mx, my = landmarks[tag]
        if max(abs(bx), abs(by)) > 1800:
            return None
        points.append((bx, by, mx, my))
    if len(points) < 2:
        return None

    n = len(points)
    cx, cy, wx, wy = (sum(row[i] for row in points) / n for i in range(4))
    dot = cross = spread = 0.
    for bx, by, mx, my in points:
        dx, dy = bx - cx, by - cy
        ex, ey = mx - wx, my - wy
        dot += dx * ex + dy * ey
        cross += dx * ey - dy * ex
        spread += dx * dx + dy * dy
    if spread < n * 45**2 or math.hypot(dot, cross) < 0.80 * spread:
        return None

    yaw = math.atan2(cross, dot)
    c, s = math.cos(yaw), math.sin(yaw)
    x, y = wx - c * cx + s * cy, wy - s * cx - c * cy
    residual = max(math.hypot(c * bx - s * by + x - mx, s * bx + c * by + y - my)
                   for bx, by, mx, my in points)
    if residual > 15. or max(abs(x), abs(y)) > 4000.:
        return None
    return (round(x), round(y), round(math.degrees(yaw) * 1000),
            round(12. + residual), round(1400 + residual * 100))


class FieldLocalizer:
    def __init__(self, config):
        self.camera_id = config["camera_id"]
        self.profile_id = config["profile_id"]
        self.profile = config["image_profile"]
        self.landmarks = config["landmarks_mm"]
        self.h = tuple(config["image_to_body_mm"])
        self.min_margin = config.get("min_margin", 25.)
        if (type(self.profile_id) is not int or not 1 <= self.profile_id <= 65535 or
                self.camera_id not in (0, 1, 2) or not self.profile.get("pose_id") or
                len(self.h) != 9 or not all(math.isfinite(x) for x in self.h) or
                len(self.landmarks) < 2 or len(self.landmarks) > 64 or
                not all(type(i) is int and 0 <= i <= 586 and len(xy) == 2 and
                        all(math.isfinite(x) and abs(x) <= 4000 for x in xy)
                        for i, xy in self.landmarks.items())):
            raise ValueError("Field localization requires a surveyed fixed camera profile")

    def observe(self, frame):
        if (not frame or frame.get("is_simulated") or frame.get("camera_id") != self.camera_id or
                frame.get("image_profile") != self.profile):
            return None
        import image
        detections = frame["image"].find_apriltags(families=image.TAG36H11)
        points = [(tag.id(), tag.cx(), tag.cy()) for tag in detections
                  if tag.hamming() == 0 and tag.decision_margin() >= self.min_margin]
        return estimate_pose(points, self.landmarks, self.h)
