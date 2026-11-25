"""Full-round mission driven through Car_Step: the frozen acceptance numbers.

Equivalent of the legacy verify_model_mission.py scenarios, now exercised through
the portable core (Car_Step at 10 ms) with the kin rig: ideal plant, synthetic
radar peer and the real K230 runtime on one virtual clock.
"""
import unittest

from host.sim.kin.rig import Rig, TASK, buffer_expected, fault_tuple
from app.link.protocol import StreamParser

EXPECTED_FAULTS = {
    "wrong-vision": (2, 0, 0, 0, 0),
    "simulated-vision": (2, 0, 0, 0, 0),
    "stalled": (2, 0, 0, 0, 0),
    "stale-projection": (2, 0, 0, 0, 0),
    "misaligned": (3, 1, 0, 0, 0),
    "stale-feedback": (3, 2, 0, 0, 0),
    "limit": (3, 2, 0, 0, 0),
    "no-contact": (3, 4, 0, 0, 0),
    "slip": (3, 5, 1, 0, 0),
    "no-placement": (3, 1, 1, 1, 1),
    "link-loss": (0, 2, 1, 1, 0),
}

EXPECTED_MODES = {("QR", None), ("COLOR", "RAW"), ("COLOR", "PROCESS"),
                  ("RING", "PROCESS"), ("RING", "BUFFER"), ("TOP", "BUFFER")}


def run_mission(fault="", zone=1, grids=None, configure=None, **kwargs):
    rig = Rig(fault=fault, zone=zone, grids=grids, configure=configure, **kwargs)

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
    rig.on_tick = press
    status = rig.run()
    return rig, status


class CarMission(unittest.TestCase):
    def test_two_batches_three_slots_and_return(self):
        rig, st = run_mission()
        picks, places = rig.counts()
        self.assertEqual(st["state"], "DONE")
        self.assertEqual(st["mission"], "DONE")
        self.assertEqual((st["stage"], st["transfer"][0], int(st["may_hold"]),
                          picks, places), (7, 48, 0, 24, 24))
        self.assertEqual(rig.waypoints, 36)   # M1-9 constant-heading route
        self.assertEqual(st["cargo"], [0, 0, 0])
        self.assertEqual(st["buffer"], buffer_expected(TASK))
        self.assertEqual(st["buffer_layers"], [2, 2, 2])
        self.assertEqual(rig.detector.requested, EXPECTED_MODES)
        frames = StreamParser().feed(bytes(rig.k230_to_f407), rig.clock[0])
        self.assertTrue(any(f["type"] == "A" and f["status"] == "PONG" for f in frames))
        self.assertTrue(any(f["type"] == "V" and f["kind"] == "TOP" for f in frames))
        self.assertTrue(any(f["type"] == "K" for f in frames))
        self.assertEqual(st["vision_rejected"], 0)
        self.assertEqual(st["task"], TASK)
        print("CAR_STEP mission: %d waypoints, %d picks, %d places, "
              "%d virtual ms" % (rig.waypoints, picks, places, st["elapsed_ms"]))

    def test_faults_stop_without_advancing_inventory(self):
        for fault, expected in EXPECTED_FAULTS.items():
            with self.subTest(fault=fault):
                rig, st = run_mission(fault)
                self.assertEqual(st["state"], "FAULT")
                self.assertEqual(fault_tuple(st, rig.counts()), expected)
                for key in ("cargo", "process", "buffer", "buffer_layers"):
                    self.assertEqual(st[key], [0, 0, 0], key)


if __name__ == "__main__":
    unittest.main(verbosity=2)
