"""M2-6a edge_audit: map_edges_mm endpoint order vs field_mask.png."""
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from host.tools import edge_audit

ROOT = Path(__file__).resolve().parents[2]


class EdgeAuditTests(unittest.TestCase):
    def test_check_passes_on_committed_map(self):
        rows = edge_audit.audit()
        self.assertTrue(rows)
        enabled = edge_audit.enabled_edge_kinds()
        for r in rows:
            if r["kind"] in enabled:
                self.assertGreaterEqual(r["gray_side"], 0.95, r)
                self.assertGreaterEqual(r["color_side"], 0.95, r)

    def test_swapped_kind0_edge_fails(self):
        """Reversing one enabled-kind edge must drop its gray-side
        compliance below the 95 % gate."""
        field = json.loads((ROOT / "config/field.json").read_text())
        edges = field["map_edges_mm"]["value"]
        victim = next(e for e in edges if e[0] == 0)
        victim[1], victim[3] = victim[3], victim[1]
        victim[2], victim[4] = victim[4], victim[2]
        # Audit the mutated edge list directly.
        mask = edge_audit.FieldMask.load()
        _, x1, y1, x2, y2 = victim
        import math
        dx, dy = x2 - x1, y2 - y1
        L = math.hypot(dx, dy)
        ux, uy = dx / L, dy / L
        nx, ny = uy, -ux
        ok = tot = 0
        for i in range(int(L / edge_audit.STEP_MM) + 1):
            t = min(i * edge_audit.STEP_MM, L)
            px = min(max(x1 + ux * t, 1.0), 2399.0)
            py = min(max(y1 + uy * t, 1.0), 2399.0)
            tot += 1
            if mask.klass(px + nx * edge_audit.OFFSET_MM,
                          py + ny * edge_audit.OFFSET_MM) \
                    == edge_audit.GRAY:
                ok += 1
        self.assertLess(ok / tot, 0.95,
                        "swapped edge still passes: %.3f" % (ok / tot))


if __name__ == "__main__":
    unittest.main()
