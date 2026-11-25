"""Body-envelope judge for the kin rig (rule S-07).

The judged body is the chassis rectangle only (no arm): half width along body
X, half length along body Y, centred on the pose. Allowed pixel classes are
gray lane and the start/stop zone; everything else is out of bounds. Per cycle
the judge counts forbidden pixels whose centres fall inside the footprint and
measures the exact distance to the nearest forbidden rectangle (negative SAT
penetration depth when overlapping).
"""
import math

from .mask import (ALLOWED, FIELD_MM, GRAY, MARGIN_PX, OUTSIDE, PX_MM,
                   RING, STATION, START, YELLOW)

_ZONE_RECTS = {1: (0.0, 0.0, 300.0, 300.0), 2: (0.0, 2100.0, 300.0, 2400.0)}
_SPLIT_ROW = MARGIN_PX + int(1200.0 / PX_MM)   # row 400: y < 1200 vs y > 1200


class Judge:
    def __init__(self, mask, half_width_mm, half_length_mm, zone):
        self.mask = mask
        self.hw = float(half_width_mm)
        self.hl = float(half_length_mm)
        self.zone = int(zone)
        self.rects = mask.forbidden_rects()
        # pixels[row] is the raw row bytes for scanline segmentation.
        self._rows = [mask.pixels[r * mask.width:(r + 1) * mask.width]
                      for r in range(mask.height)]
        self._reset()

    def _reset(self):
        self._last_key = None
        self._last_scan = None
        self.last_pose = None
        self.out_ticks = 0
        self.out_px_max = 0
        self.first_out = None
        self.zone_edge_ticks = 0
        self.zone_edge_min_mm = None
        self.first_zone_edge = None
        self._lane_min = None
        self._lane_at = None
        self._zone_min = None
        self._zone_at = None
        self._stage_min = [None] * 8
        self.other_zone_px_max = 0
        self._park_pose = None

    # -- geometry ---------------------------------------------------------
    def footprint(self, x, y, yaw_deg):
        yaw = math.radians(yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = float(x), float(y)
        pts = []
        for bx, by in ((-self.hw, -self.hl), (self.hw, -self.hl),
                       (self.hw, self.hl), (-self.hw, self.hl)):
            pts.append((cx + c * bx - s * by, cy + s * bx + c * by))
        return pts

    def _scan(self, x, y, yaw_deg):
        """Pixel-class counts inside the footprint plus other-zone START pixels."""
        key = (x, y, yaw_deg)
        if key == self._last_key:
            return self._last_scan
        counts = {}
        other_start = 0
        yaw = math.radians(yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = float(x), float(y)
        # Row range from the footprint's world y extent.
        ys = [cy + s * bx + c * by
              for bx in (-self.hw, self.hw) for by in (-self.hl, self.hl)]
        v0 = max(0, int(math.floor(min(ys) / PX_MM)) + MARGIN_PX - 1)
        v1 = min(self.mask.height - 1,
                 int(math.ceil(max(ys) / PX_MM)) + MARGIN_PX + 1)
        for v in range(v0, v1 + 1):
            yc = (v - MARGIN_PX + 0.5) * PX_MM
            u = None
            lo, hi = -1e30, 1e30
            v0c = yc - cy
            # f1 = u*c + v0c*s in [-hw, hw]; f2 = -u*s + v0c*c in [-hl, hl]
            if abs(c) > 1e-12:
                b1 = (self.hw - v0c * s) / c
                b2 = (-self.hw - v0c * s) / c
                lo, hi = max(lo, min(b1, b2)), min(hi, max(b1, b2))
            elif abs(v0c * s) > self.hw:
                continue
            if abs(s) > 1e-12:
                b3 = (v0c * c - self.hl) / s
                b4 = (v0c * c + self.hl) / s
                lo, hi = max(lo, min(b3, b4)), min(hi, max(b3, b4))
            elif abs(v0c * c) > self.hl:
                continue
            if lo > hi:
                continue
            x_lo, x_hi = cx + lo, cx + hi
            # pixel centre x_c(col) = FIELD_MM - (col-79.5)*PX_MM, decreasing in col
            c_lo = math.ceil(MARGIN_PX - 0.5 + (FIELD_MM - x_hi) / PX_MM - 1e-9)
            c_hi = math.floor(MARGIN_PX - 0.5 + (FIELD_MM - x_lo) / PX_MM + 1e-9)
            c_lo = max(0, c_lo)
            c_hi = min(self.mask.width - 1, c_hi)
            if c_lo > c_hi:
                continue
            seg = self._rows[v][c_lo:c_hi + 1]
            if not seg:
                continue
            for klass in (0, 1, 2, 3, 6, 255):
                n = seg.count(klass)
                if n:
                    counts[klass] = counts.get(klass, 0) + n
            if v >= _SPLIT_ROW if self.zone == 1 else v < _SPLIT_ROW:
                other_start += seg.count(START)
        self._last_key = key
        self._last_scan = (counts, other_start)
        return self._last_scan

    def pixels(self, x, y, yaw_deg):
        return dict(self._scan(x, y, yaw_deg)[0])

    # -- clearance ---------------------------------------------------------
    @staticmethod
    def _pt_seg(px, py, ax, ay, bx, by):
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        if l2 <= 0.0:
            return math.hypot(px - ax, py - ay)
        t = ((px - ax) * dx + (py - ay) * dy) / l2
        t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
        return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

    def _rect_distance(self, pts):
        """Min distance to the nearest forbidden rect (negative = penetration).

        SAT on the two edge directions of each shape; when the shapes overlap
        the result is minus the smallest axis overlap (penetration depth).
        """
        best = None
        groups = {}
        for x0, y0, x1, y1, _group in self.rects:
            rx = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
            # SAT axes: normals of the footprint edge dirs plus the rect axes.
            e1 = (pts[1][0] - pts[0][0], pts[1][1] - pts[0][1])
            e2 = (pts[3][0] - pts[0][0], pts[3][1] - pts[0][1])
            axes = []
            for ex, ey in (e1, e2):
                n = math.hypot(ex, ey)
                if n > 0:
                    axes.append((-ey / n, ex / n))
            axes += [(1.0, 0.0), (0.0, 1.0)]
            overlap_min = None
            separated = False
            for nx, ny in axes:
                fp = [p[0] * nx + p[1] * ny for p in pts]
                rr = [p[0] * nx + p[1] * ny for p in rx]
                lo = max(min(fp), min(rr))
                hi = min(max(fp), max(rr))
                ov = hi - lo
                if ov <= 0.0:
                    separated = True
                    break
                overlap_min = ov if overlap_min is None else min(overlap_min, ov)
            if separated:
                # Exact min distance: every vertex of one shape to every edge of
                # the other (covers vertex-edge and vertex-vertex cases).
                d = None
                rect_edges = [(rx[i], rx[(i + 1) % 4]) for i in range(4)]
                fp_edges = [(pts[i], pts[(i + 1) % 4]) for i in range(4)]
                for px, py in pts:
                    for (ax, ay), (bx, by) in rect_edges:
                        dd = self._pt_seg(px, py, ax, ay, bx, by)
                        d = dd if d is None else min(d, dd)
                for px, py in rx:
                    for (ax, ay), (bx, by) in fp_edges:
                        dd = self._pt_seg(px, py, ax, ay, bx, by)
                        d = dd if d is None else min(d, dd)
                # Point inside rect but SAT said separated cannot happen; guard anyway.
                cand = d if d is not None else 0.0
            else:
                cand = -overlap_min
            if best is None or cand < best[0]:
                best = (cand, _group)
            if _group not in groups or cand < groups[_group]:
                groups[_group] = cand
        if best is None:
            best = (0.0, "outside")
        return best, groups

    def clearance(self, x, y, yaw_deg):
        pts = self.footprint(x, y, yaw_deg)
        best, _groups = self._rect_distance(pts)
        return best

    # -- per-cycle observation ---------------------------------------------
    def observe(self, ms, stage, x, y, yaw_deg):
        counts, other_start = self._scan(x, y, yaw_deg)
        (clr, grp), groups = self._rect_distance(self.footprint(x, y, yaw_deg))
        forbidden = sum(n for k, n in counts.items() if k not in ALLOWED)
        in_zone = counts.get(START, 0) > 0
        own_zone = counts.get(START, 0) - other_start
        y_px = counts.get(YELLOW, 0)
        s_px = counts.get(STATION, 0) + counts.get(RING, 0)
        o_px = counts.get(OUTSIDE, 0)
        g_yellow = groups.get("yellow")
        g_station = groups.get("station")
        g_outside = groups.get("outside")
        y_trig = y_px > 0 or (g_yellow is not None and g_yellow < 0.0)
        s_trig = s_px > 0 or (g_station is not None and g_station < 0.0)
        o_trig = o_px > 0 or (g_outside is not None and g_outside < 0.0)
        lane_bad = y_trig or s_trig or (o_trig and own_zone <= 0)
        edge = o_trig and own_zone > 0
        pose = [round(float(x), 4), round(float(y), 4), round(float(yaw_deg), 4)]
        self._park_pose = (float(x), float(y), float(yaw_deg))
        self.last_pose = pose
        self.other_zone_px_max = max(self.other_zone_px_max, other_start)
        if lane_bad:
            self.out_ticks += 1
            self.out_px_max = max(self.out_px_max, forbidden)
            if self.first_out is None:
                cands = []
                if y_trig:
                    cands.append((g_yellow if g_yellow is not None else 0.0,
                                  "yellow"))
                if s_trig:
                    cands.append((g_station if g_station is not None else 0.0,
                                  "station"))
                if o_trig and own_zone <= 0:
                    cands.append((g_outside if g_outside is not None else 0.0,
                                  "outside"))
                depth, fgroup = min(cands)
                self.first_out = {"ms": int(ms), "stage": int(stage),
                                  "pose": pose, "group": fgroup,
                                  "px": int(forbidden),
                                  "clearance_mm": round(float(depth), 3)}
        if edge:
            self.zone_edge_ticks += 1
            oc = g_outside if g_outside is not None else 0.0
            if self.zone_edge_min_mm is None or oc < self.zone_edge_min_mm:
                self.zone_edge_min_mm = oc
            if self.first_zone_edge is None:
                self.first_zone_edge = {"ms": int(ms), "stage": int(stage),
                                        "pose": pose,
                                        "clearance_mm": round(float(oc), 3)}
        rec = {"ms": int(ms), "stage": int(stage), "pose": pose, "group": grp,
               "clearance_mm": round(float(clr), 3)}
        if in_zone:
            if self._zone_min is None or clr < self._zone_min:
                self._zone_min = clr
                self._zone_at = rec
        else:
            if self._lane_min is None or clr < self._lane_min:
                self._lane_min = clr
                self._lane_at = rec
            si = int(stage)
            if 0 <= si < 8 and (self._stage_min[si] is None or clr < self._stage_min[si]):
                self._stage_min[si] = clr
        return forbidden, clr

    def _park_margin(self):
        if self._park_pose is None:
            return None
        x, y, yaw_deg = self._park_pose
        x0, y0, x1, y1 = _ZONE_RECTS[self.zone]
        worst = None
        for px, py in self.footprint(x, y, yaw_deg):
            dx = max(x0 - px, 0.0, px - x1)
            dy = max(y0 - py, 0.0, py - y1)
            if dx == 0.0 and dy == 0.0:
                d = min(px - x0, x1 - px, py - y0, y1 - py)
            else:
                d = -math.hypot(dx, dy)
            worst = d if worst is None else min(worst, d)
        return worst

    def summary(self):
        return {
            "violation": self.out_ticks > 0,
            "out_ticks": self.out_ticks,
            "out_px_max": self.out_px_max,
            "first_out": self.first_out,
            "zone_edge_ticks": self.zone_edge_ticks,
            "zone_edge_min_mm": None if self.zone_edge_min_mm is None
            else round(self.zone_edge_min_mm, 3),
            "first_zone_edge": self.first_zone_edge,
            "lane_min_clearance_mm": None if self._lane_min is None else round(self._lane_min, 3),
            "lane_min_at": self._lane_at,
            "zone_min_clearance_mm": None if self._zone_min is None else round(self._zone_min, 3),
            "zone_min_at": self._zone_at,
            "stage_min_clearance_mm": [None if v is None else round(v, 3)
                                       for v in self._stage_min],
            "other_zone_px_max": self.other_zone_px_max,
            "park_margin_mm": None if self._park_margin() is None else round(self._park_margin(), 3),
        }
