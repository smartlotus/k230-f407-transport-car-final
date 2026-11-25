#!/usr/bin/env python3
"""Audit map_edges_mm endpoint order against field_mask.png (M2-6a).

Contract localizer-update.md section 7.1: for each map edge E1->E2 with
unit direction d_N, the gray lane lies on the n_N = (d_N.y, -d_N.x)
side. Sample every STEP_MM along the edge; 15 mm on the n_N side must be
GRAY and 15 mm on the other side must be that edge kind's colour.

Usage: python -B -m host.tools.edge_audit [--check]
--check exits nonzero when an ENABLED edge kind's compliance < 95 %.
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from host.sim.kin.mask import FieldMask, GRAY, YELLOW, OUTSIDE, START  # noqa: E402

STEP_MM = 10.0
OFFSET_MM = 15.0
LIMIT = 0.95

# Edge kind -> mask class expected on the side opposite n_N.
FAR_CLASS = {0: YELLOW, 1: OUTSIDE, 2: START}
KIND_NAME = {0: "gray-yellow", 1: "gray-outside", 2: "gray-blue"}


def mission_leaf(*keys):
    node = json.loads((ROOT / "config" / "mission.json").read_text())
    for k in keys:
        node = node[k]["value"] if isinstance(node.get(k), dict) else node[k]
    return node


def enabled_edge_kinds():
    """vision_update.enabled_edge_kinds; contract initial [0] until the
    M2-6a config keys land."""
    try:
        return set(mission_leaf("vision_update", "enabled_edge_kinds"))
    except (KeyError, TypeError):
        return {0}


def audit(mask=None):
    mask = mask or FieldMask.load()
    field = json.loads((ROOT / "config" / "field.json").read_text())
    edges = field["map_edges_mm"]["value"]
    enabled = enabled_edge_kinds()
    rows = []
    for kind, x1, y1, x2, y2 in edges:
        dx, dy = x2 - x1, y2 - y1
        L = math.hypot(dx, dy)
        if L <= 0.0:
            continue
        ux, uy = dx / L, dy / L
        nx, ny = uy, -ux                     # n_N points toward gray
        n_ok = f_ok = total = 0
        n = int(L / STEP_MM)
        for i in range(n + 1):
            t = min(i * STEP_MM, L)
            px, py = x1 + ux * t, y1 + uy * t
            px = min(max(px, 1.0), 2399.0)
            py = min(max(py, 1.0), 2399.0)
            total += 1
            if mask.klass(px + nx * OFFSET_MM, py + ny * OFFSET_MM) == GRAY:
                n_ok += 1
            if mask.klass(px - nx * OFFSET_MM, py - ny * OFFSET_MM) \
                    == FAR_CLASS.get(kind):
                f_ok += 1
        rows.append({
            "kind": kind, "edge": [x1, y1, x2, y2], "len_mm": round(L, 1),
            "samples": total,
            "gray_side": round(n_ok / total, 4),
            "color_side": round(f_ok / total, 4),
            "enabled": kind in enabled,
        })
    return rows


def main():
    check = "--check" in sys.argv
    rows = audit()
    worst = {}
    for r in rows:
        k = r["kind"]
        w = worst.setdefault(k, {"gray": 1.0, "color": 1.0, "n": 0})
        w["gray"] = min(w["gray"], r["gray_side"])
        w["color"] = min(w["color"], r["color_side"])
        w["n"] += 1
    for kind in sorted(worst):
        w = worst[kind]
        tag = "ENABLED" if kind in enabled_edge_kinds() else "ref"
        print("kind %d %-12s (%s) edges=%d  min gray-side %.3f  min "
              "color-side %.3f" % (kind, KIND_NAME.get(kind, "?"), tag,
                                   w["n"], w["gray"], w["color"]))
    if check:
        bad = [k for k in enabled_edge_kinds()
               if worst.get(k, {}).get("gray", 0.0) < LIMIT
               or worst.get(k, {}).get("color", 0.0) < LIMIT]
        if bad:
            print("edge_audit --check: enabled edge kinds below %.0f%%: %s"
                  % (LIMIT * 100, bad))
            return 1
        print("edge_audit --check: all enabled edge kinds >= %.0f%%"
              % (LIMIT * 100))
    return 0


if __name__ == "__main__":
    sys.exit(main())
