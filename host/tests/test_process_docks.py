"""Processing dock moves preserve the route, tool and localizer gates."""

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from host.sim.kin.rig import Rig
from host.sim.kin.features import LandmarkFeatures
from host.sim.blender.process_closed_loop import DOCK_OFFSETS, NOMINAL_DOCK, configure
from host.tools.lane_audit import _judge, load_config
from host.tools.replay import replay


class ProcessDockTests(unittest.TestCase):
    def run_trial(self, zone, task, *, fault=None, timed=False):
        config, _ = configure(redock=True)
        config.update({"process_place.enabled": 0, "process_place.ring_aim": 0})
        if fault == "uncertain":
            config["process_dock.slot3_sweep_mm"] = 1.0
        if timed:
            config.update({"time_limit_ms": 65000, "time_budget.transfer_ms": 6000,
                           "time_budget.reserve_ms": 2500, "time_budget.speed_mm_s": 300})
        rig = Rig(zone=zone, task=task, configure=config)
        rig.features = LandmarkFeatures(rig, {"edges": True})
        moves = []
        process_transfers = set()
        extra_motion = []
        last_key = None
        judge = _judge(load_config())
        last_pose = None
        min_clearance = math.inf
        trace = bytearray()

        def tick(r, status):
            nonlocal last_key, last_pose, min_clearance
            if status["state"] == "READY":
                r.press_start()
            if status["mission"] == "DOCK":
                self.assertEqual(status["grip_stage"], "DONE")
                self.assertFalse(status["may_hold"])
                self.assertFalse(status["holding"])
                current_pose = r.truth()
                key = (status["stage"], status["operation"], tuple(status["base_target"]))
                if last_key != key:
                    moves.append(key)
                last_key = key
                if last_pose != current_pose:
                    min_clearance = min(min_clearance, judge.clearance(*current_pose)[0])
                last_pose = current_pose
                extra_motion.append(max(abs(v) for v in r.rpm))
                if fault == "encoders" and any(r.rpm):
                    r.wheels_on = False
                return
            last_key = None
            if status["mission"] == "TARGET" and status["stage"] in (2, 5):
                process_transfers.add((status["stage"], status["operation"], tuple(status["base_target"])))
            if status["state"] == "FAULT":
                self.assertTrue(all(abs(v) <= 1e-9 for v in r.rpm))

        rig.on_tick = tick
        rig.telemetry_sink = trace.extend
        status = rig.run(max_iterations=10000)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "process.tlm"
            path.write_bytes(trace)
            path.with_suffix(".tlm.json").write_text(json.dumps({"configure": config}), encoding="utf-8")
            check = replay(path)
            self.assertTrue(check["consistent"], check)
        return rig, status, moves, process_transfers, extra_motion, min_clearance, check

    def test_both_zones_visit_every_ring_and_restore_nominal_dock(self):
        for zone, task in ((1, "521+231+125+312"), (2, "152+312+215+123")):
            with self.subTest(zone=zone):
                rig, status, moves, transfers, _, clearance, check = self.run_trial(zone, task)
                self.assertEqual(status["state"], "DONE", status)
                self.assertEqual((status["picks"], status["places"]), (12, 12))
                self.assertEqual(len(moves), 16, moves)
                self.assertEqual(len(transfers), 24, transfers)
                for stage in (2, 5):
                    plan = [target for st, _, target in moves if st == stage]
                    self.assertEqual(plan[-1], NOMINAL_DOCK)
                    for offset in DOCK_OFFSETS.values():
                        pose = tuple(a + b for a, b in zip(NOMINAL_DOCK, offset))
                        self.assertEqual(plan.count(pose), 2)
                        self.assertEqual(sum(dock == pose for st, _, dock in transfers if st == stage), 4)
                self.assertGreater(clearance, 15.0)
                print(f"zone {zone}: {status['elapsed_ms']} ms, "
                      f"dock clearance {clearance:.2f} mm, replay {check['steps']} steps, parked at {rig.truth()}")

    def test_uncertainty_denies_motion_and_stale_encoders_stop_it(self):
        for fault in ("uncertain", "encoders"):
            with self.subTest(fault=fault):
                _, status, moves, _, rpm, _, check = self.run_trial(2, "152+312+215+123", fault=fault)
                self.assertEqual(status["state"], "FAULT", status)
                self.assertIn(status["mission_fault"], ("POSE", "TIMEOUT"))
                self.assertEqual(status["places"], 0)
                self.assertEqual(len(moves), 1)
                self.assertEqual(any(rpm), fault == "encoders")
                print(f"{fault}: {status['mission_fault']}, replay {check['steps']} steps")

    def test_time_budget_aborts_outbound_dock_and_returns_home(self):
        rig, status, _, transfers, rpm, _, check = self.run_trial(2, "152+312+215+123", timed=True)
        self.assertEqual(status["state"], "DONE", status)
        self.assertEqual((status["picks"], status["places"]), (3, 0))
        self.assertFalse(transfers)
        self.assertFalse(any(rpm))
        self.assertLess(status["elapsed_ms"], 65000)
        self.assertLess(math.dist(rig.truth()[:2], (150., 2250.)), 3.)
        print(f"budget parked at {status['elapsed_ms']} ms, replay {check['steps']} steps")
