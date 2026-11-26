"""Driver-in-the-loop wheel bus in the kin rig (hw-ports Part C).

The default path must stay bit-identical; the bus path is a measurement.
test_kin_runs already runs and times all six nominal combos; this file keeps
one default timing anchor plus the bus-specific behaviour."""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from host.sim.kin.binding import CarHost
from host.sim.kin.rig import Rig
from host.sim.kin.scenario import run_scenario
from host.tools.replay import replay

READY, RUN, DONE, FAULT = "READY", "RUN", "DONE", "FAULT"


class TestConfigure(unittest.TestCase):
    def test_bus_requires_65536_counts(self):
        car = CarHost()
        car.reset()
        self.assertFalse(car.configure("wheel_bus", 1))      # default 3200: rejected
        self.assertTrue(car.configure("wheels.pulses_per_rev", 65536.0))
        self.assertTrue(car.configure("wheel_bus", 1))
        self.assertFalse(car.configure("wheels.pulses_per_rev", 3200.0))
        self.assertTrue(car.configure("wheels.pulses_per_rev", 65536.0))

    def test_rig_rejects_unknown_bus_option(self):
        with self.assertRaises(ValueError):
            Rig(wheel_bus={"bogus": 1})


class TestBusRuns(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.direct = run_scenario({"zone": 2, "grids": []})
        cls._tmp = TemporaryDirectory()
        cls.record = str(Path(cls._tmp.name) / "bus.tlm")
        cls.bused = run_scenario({"zone": 2, "grids": [], "wheel_bus": {}},
                                 record=cls.record)

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def test_default_run_unchanged(self):
        # the six audit timings (test_kin_runs) are the guard; keep one anchor here
        self.assertEqual(self.direct["outcome"], "DONE")
        self.assertEqual(self.direct["elapsed_ms"], 70310)

    def test_bus_run_reaches_done(self):
        bused = self.bused
        self.assertEqual(bused["outcome"], "DONE", bused["mission_fault"])
        stats = bused["bus"]
        self.assertGreater(stats["cycles"], 1000)
        self.assertEqual(stats["overruns"], 0)
        print("wheel-bus zone2 grids=[]: elapsed_ms=%d (direct %d) stats=%s"
              % (bused["elapsed_ms"], self.direct["elapsed_ms"], stats))

    def test_recorded_bus_run_replays_exactly(self):
        # I/O frames sit at the port boundary, so the wire protocol is invisible
        # to replay: the recorded run must stay bit-consistent.
        check = replay(self.record)
        self.assertTrue(check["consistent"], check.get("first_divergence"))


class TestWireDirection(unittest.TestCase):
    """The wire carries the motor frame: each frame's direction bit is the sign
    of what the core wrote via wheels_set_rpm / wheels_move_rel (no sign table
    in the bus driver). Vehicle signs are (1,-1,1,-1); on a straight-ahead
    command the wire directions are (1,0,1,0)."""

    def test_speed_and_position_direction_bits(self):
        rig = Rig(wheel_bus={})
        started = [False]
        speed_seen = [0]
        pos_seen = [0]
        negative_rpm = [0]
        # The bus advances before Car_Step each tick: a frame on the wire
        # encodes the rpm/move the core wrote in the PREVIOUS tick.
        last = {"rpm": None, "move": None}

        def hook(r, st):
            if st["state"] == READY and not started[0]:
                r.buttons["start"] = 1
                started[0] = True
            rpm, fresh = r.car.wheel_rpm()
            move = r.car.wheel_move()
            for f in r.car.bus_wire():
                wheel = f[0] - 1
                if len(f) == 8 and f[1] == 0xF6 and last["rpm"] is not None:
                    want = 1 if last["rpm"][wheel] >= 0 else 0
                    self.assertEqual(f[2], want,
                                     (f.hex(), last["rpm"], "sign table in the driver?"))
                    speed_seen[0] += 1
                    if last["rpm"][wheel] < 0:
                        negative_rpm[0] += 1
                elif len(f) == 13 and f[1] == 0xFD and last["move"] is not None:
                    want = 1 if last["move"][0][wheel] >= 0 else 0
                    self.assertEqual(f[2], want, (f.hex(), last["move"]))
                    pos_seen[0] += 1
            if fresh:
                last["rpm"] = rpm
            if move is not None:
                last["move"] = move

        rig.on_tick = hook
        rig.stop_when = lambda st: speed_seen[0] >= 40 and pos_seen[0] >= 4 \
            and negative_rpm[0] > 0
        st = rig.run(max_iterations=90000)
        self.assertGreaterEqual(speed_seen[0], 40)
        self.assertGreater(negative_rpm[0], 0,
                           "no negative motor rpm observed: the check was vacuous")
        self.assertGreaterEqual(pos_seen[0], 4,
                                "no wheels_move_rel observed: the check was vacuous")


class TestBusDropout(unittest.TestCase):
    def test_silent_address_keeps_boot_wheel(self):
        rig = Rig(wheel_bus={"silent_address": 1})
        seen = set()
        def hook(r, st):
            seen.add((st["state"], st["selfcheck"]))
        rig.on_tick = hook
        rig.advance(8000)
        st = rig.status()
        self.assertEqual(st["state"], "BOOT")
        self.assertIn(("BOOT", "WHEEL"), seen)
        self.assertFalse(rig.car.motors_enabled())

    def test_motor_gone_silent_stops_the_car(self):
        rig = Rig(wheel_bus={})
        dropped = [False]

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
            if not dropped[0] and st["mission"] == "DRIVE" and st["waypoint"] >= 1:
                r.car.configure("zdt.silent_address", 1)
                dropped[0] = True
        rig.on_tick = hook
        st = rig.run(max_iterations=90000)
        self.assertTrue(dropped[0])
        self.assertEqual(st["state"], FAULT)
        self.assertEqual(st["mission_fault"], "POSE")
        self.assertEqual(st["loc"], "LOST")
        self.assertGreater(rig.car.bus_stats()["timeouts"], 0)


if __name__ == "__main__":
    unittest.main()
