"""M2-6a Car_Step edge-update integration: K-frame edges through the real
link/core path. EdgeFeatures synthesizes contract-7.1 edges from the plant
truth with points disabled, proving the edge channel alone moves fix_edge;
a RELOC window proves edges are never processed while loc_mode == 2."""
import json
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))
_FW_TESTS = str(Path(__file__).resolve().parents[2] / "firmware" / "tests")
sys.path.insert(0, _FW_TESTS)

import test_loc_update_edges as tle           # noqa: E402

# firmware/tests must not stay on sys.path: its test_telemetry.py would
# shadow host/tests/test_telemetry.py during suite discovery.
sys.path.remove(_FW_TESTS)
import test_loc_update_integration as tli     # noqa: E402
from app.link.protocol import encode_features  # noqa: E402
from host.sim.kin.rig import Rig              # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


def _mission():
    return json.loads((ROOT / "config" / "mission.json").read_text())


def _map_edges():
    field = json.loads((ROOT / "config" / "field.json").read_text())
    kinds = set(_mission()["vision_update"]["enabled_edge_kinds"]["value"])
    return [tuple(r) for r in field["map_edges_mm"]["value"]
            if int(r[0]) in kinds]


def _synth_cfg():
    """synth_edge cfg: fixture defaults overridden by mission vision_update."""
    vu = _mission()["vision_update"]
    cfg = dict(tle.CFG)
    for key in ("occlude_half_x_mm", "occlude_half_y_mm",
                "trusted_radius_mm", "edge_min_len_mm"):
        cfg[key] = vu[key]["value"]
    return cfg


class EdgeFeatures:
    """K-frame features port emitting edges only (points disabled): the
    longest visible run of each enabled-kind map edge at the plant's true
    pose, endpoint order per contract 7.1. observe() returns the
    encode_features edge layout (kind, u1, v1, u2, v2, score)."""
    camera_id = "ARM"

    def __init__(self, rig):
        self.rig = rig
        prof = json.loads(
            (ROOT / "host/sim/kin/profiles/camera_r37.json").read_text())
        self.model = {k: prof[k]
                      for k in ("fx", "fy", "cx", "cy", "k1", "k2", "mount")}
        self.arm, self.view = tli._arm_view()
        self.map_edges = _map_edges()
        self.cfg = _synth_cfg()
        self.emitted = 0                     # edges handed to the link

    def observe(self, frame):
        p = self.rig.plant
        pose = (p.x_mm, p.y_mm, p.yaw_rad)
        edges = []
        for me in self.map_edges:
            e = tle.synth_edge(me, pose, model=self.model, arm=self.arm,
                               view=self.view, cfg=self.cfg)
            if e is not None:
                # synth_edge: (kind, score, u1, v1, u2, v2) -> wire order
                edges.append((e[0], e[2], e[3], e[4], e[5], e[1]))
            if len(edges) >= 2:
                break
        self.emitted += len(edges)
        return ([], edges)

    def close(self):
        pass


def _press_start(rig):
    tli._press_start(rig)


class EdgeUpdateIntegrationTests(unittest.TestCase):
    def test_edges_only_frames_increment_fix_edge(self):
        """Points disabled, edges synthesized every frame: fix_edge grows
        while fix_pose/fix_point stay zero — the edge channel alone feeds
        the localizer."""
        rig = Rig(configure=tli._cam_configure())
        rig.features = EdgeFeatures(rig)
        _press_start(rig)
        st = rig.run()
        self.assertGreater(rig.features.emitted, 0,
                           "no edge was ever synthesized")
        self.assertGreater(st["fix_edge"], 0,
                           "edges-only run produced no accepted edge: %s"
                           % {k: st.get(k) for k in
                              ("state", "mission_fault", "loc_mode")})
        self.assertEqual(st["fix_pose"], 0)
        self.assertEqual(st["fix_point"], 0)

    def test_edges_not_processed_during_reloc(self):
        """loc_mode == 2 (incl. the two-frame confirm path): edge frames go
        to reloc_frame only — fix_edge must not move even though edges are
        synthesized and would be acceptable in TRACK."""
        cfg = tli._cam_configure()
        # RELOC trips on driven distance only (no point frames -> no evidence
        # rejects): 500 mm puts the stop inside an edge-rich stretch of the
        # z1 route (~y=340 lane), where synthesized edges would be accepted
        # if they were processed.
        cfg.update({"locu.reloc_reject_count": 0,
                    "locu.reloc_reject_mm": 500.0,
                    "locu.reloc_timeout_ms": 60000})
        rig = Rig(configure=cfg)
        rig.features = EdgeFeatures(rig)

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
        rig.on_tick = press
        # Single run (a second rig.run() would restart the K230 session and
        # drop DRIVE mode): stop 15 s after RELOC entry, recording the
        # counters at entry via the tick hook.
        seen = {"entry": None, "fix_edge": None, "emitted": None}

        def on_tick(r, st):
            press(r, st)
            if int(st.get("loc_mode") or 0) == 2 and seen["entry"] is None:
                seen["entry"] = int(st.get("now_ms") or 0)
                seen["fix_edge"] = int(st.get("fix_edge") or 0)
                seen["emitted"] = r.features.emitted
        rig.on_tick = on_tick

        def stop_when(st):
            if st["state"] in ("DONE", "FAULT"):
                return True
            return seen["entry"] is not None and \
                int(st.get("now_ms") or 0) - seen["entry"] > 15000
        rig.stop_when = stop_when
        st = rig.run(max_iterations=60000)
        self.assertIsNotNone(seen["entry"], "never entered RELOC")
        self.assertEqual(int(st.get("loc_mode") or 0), 2,
                         "left RELOC during the window")
        self.assertGreater(rig.features.emitted - seen["emitted"], 0,
                           "no edges synthesized during the RELOC window")
        self.assertEqual(int(st.get("fix_edge") or 0), seen["fix_edge"],
                         "edges processed during RELOC: fix_edge %s -> %s"
                         % (seen["fix_edge"], st.get("fix_edge")))


class EdgeTelemetryTests(unittest.TestCase):
    def test_status_line_and_s_frame_carry_fix_edge(self):
        """C status line exposes fix_edge; the Python reference encoder
        emits it as the last S field (contract telemetry.md sync). The
        byte-exact C-vs-Python S frame diff is covered by the replay
        regression on recorded runs."""
        from host.tools import telemetry as tlm
        rig = Rig(configure=tli._cam_configure())
        rig.features = EdgeFeatures(rig)
        _press_start(rig)
        st = rig.run(max_iterations=4000)
        self.assertIn("fix_edge", st)
        self.assertGreaterEqual(int(st["fix_edge"]), 0)
        # Encoder field order mirrors S_NAMES; fix_edge sits before the
        # M3-3 picks/places/selfcheck, M3-4 launch, M3-2 qr_search and
        # M3-1 radar_scans/route_scan tail.
        self.assertEqual(tlm.S_NAMES[-8], "fix_edge")
        self.assertEqual(tlm.S_NAMES[-1], "route_scan")
        fields = tlm.ReferenceEncoder._s_fields({"fix_edge": 7})
        self.assertEqual(len(fields), len(tlm.S_NAMES))
        self.assertEqual(int(fields[-8]), 7)


if __name__ == "__main__":
    unittest.main()
