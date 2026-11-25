"""M3-3: display counters and self-check reasons through Car_Step.

The counters follow 02 section 5.9 via mission/status.c; the self-check order
CONFIG, ESTOP, WHEEL, IMU, ROUTE, BIAS, VISION, ARM, TOOL is reported on the M
frame fault field while BOOT (telemetry/selfcheck field always carries it).
"""
import ctypes
import unittest

from host.sim.kin import binding
from host.sim.kin.rig import Rig
from app.link.protocol import StreamParser
from test_car_mission import EXPECTED_FAULTS, run_mission

STAGE_OPS = {0: 6, 1: 12, 2: 6}      # station -> transfers per stage
SELFCHECK_NAMES = ["", "CONFIG", "ESTOP", "WHEEL", "IMU", "BIAS",
                   "ROUTE", "VISION", "ARM", "TOOL"]


def m_frames(rig):
    return [f for f in StreamParser().feed(bytes(rig.f407_to_k230), rig.clock[0])
            if f["type"] == "M"]


def expected_counts(completed):
    """(picks, places) after `completed` finished transfers: replicates the
    select_transfer ordering and the M3-3 counting rule independently."""
    picks = places = done = 0
    for stage in range(1, 7):
        station = (stage - 1) % 3
        for op in range(STAGE_OPS[station]):
            if done >= completed:
                return picks, places
            pick = op % 2 == 0
            loading = station == 0 or (station == 1 and op >= 6)
            carrier = pick != loading
            done += 1
            if pick:
                continue
            if carrier:
                picks = min(picks + 1, 12)
            elif places < 12 and places < picks:
                places += 1
    return picks, places


def completed_transfers(st):
    """Finished transfers implied by the final mission stage/operation."""
    done = 0
    for s in range(1, min(st["stage"], 7)):
        done += STAGE_OPS[(s - 1) % 3]
    if st["stage"] <= 6:
        done += st["operation"]
    return done


class MissionCounters(unittest.TestCase):
    def test_full_round_counts_sequence_and_m_frames(self):
        samples = []

        def watch(rig, st):
            if st["state"] == "READY":
                rig.buttons["start"] = 1
            elif st["state"] == "RUN":
                samples.append((st["picks"], st["places"]))
        rig = Rig()
        rig.on_tick = watch
        st = rig.run()
        self.assertEqual(st["state"], "DONE")
        self.assertEqual((st["picks"], st["places"]), (12, 12))
        prev = (0, 0)
        for picks, places in samples:
            self.assertIn(picks - prev[0], (0, 1))
            self.assertIn(places - prev[1], (0, 1))
            self.assertLessEqual(places, picks)
            self.assertLessEqual(picks, 12)
            prev = (picks, places)
        ms = [f for f in m_frames(rig) if f["round_id"] == st["round_id"]]
        self.assertTrue(ms)
        seq = [(f["picks"], f["places"]) for f in ms]
        self.assertEqual(seq[-1], (12, 12))
        last_p = last_l = -1
        for picks, places in seq:
            self.assertGreaterEqual(picks, last_p)
            self.assertGreaterEqual(places, last_l)
            self.assertLessEqual(places, picks)
            last_p, last_l = picks, places
        # Every count value reaches the wire: a change is sent at once.
        self.assertEqual(sorted({p for p, _ in seq}), list(range(13)))
        self.assertEqual(sorted({l for _, l in seq}), list(range(13)))
        self.assertEqual(st["task"], "521+231+125+312")
        self.assertTrue(any(f["task"] == "521+231+125+312" for f in ms))

    def test_fault_scenarios_counts_match_completed_transfers(self):
        for fault in EXPECTED_FAULTS:
            with self.subTest(fault=fault):
                rig, st = run_mission(fault)
                self.assertEqual(st["state"], "FAULT")
                done = completed_transfers(st)
                self.assertEqual((st["picks"], st["places"]),
                                 expected_counts(done),
                                 (fault, st["stage"], st["operation"], done))

    def test_mid_mission_stop_counts_match_completed(self):
        # The injected faults all strike early enough that wrong rules can
        # coincide; an estop part-way through separates them (caps hide the
        # difference only at the saturated 12/12 end state).
        for stop in (4, 12, 20):
            with self.subTest(stop=stop):
                rig = Rig()
                rig.estop_at_transfer = stop

                def press(r, st):
                    if st["state"] == "READY":
                        r.buttons["start"] = 1
                rig.on_tick = press
                st = rig.run(max_iterations=20000)
                self.assertEqual(st["state"], "FAULT")
                done = completed_transfers(st)
                self.assertEqual((st["picks"], st["places"]),
                                 expected_counts(done), (stop, done))


class StatusCounterUnitTests(unittest.TestCase):
    """Direct StatusCounters_TransferDone checks: the exact rule, the caps and
    places <= picks hold for every crafted sequence, and Reset clears both."""

    def setUp(self):
        self.lib = binding.library()
        self.lib.StatusCounters_Reset()

    def _feed(self, pick, carrier):
        t = binding._MissionTransfer(1, 1, 1, 1, 1, 1, pick, carrier)
        self.lib.StatusCounters_TransferDone(ctypes.byref(t))
        return self.lib.StatusCounters_Picks(), self.lib.StatusCounters_Places()

    def test_rule_sequence(self):
        # (pick, carrier) -> (picks, places); picks never count station picks.
        seq = [((1, 0), (0, 0)), ((1, 1), (0, 0)), ((0, 1), (1, 0)),
               ((0, 0), (1, 1)), ((0, 0), (1, 1)), ((0, 1), (2, 1)),
               ((1, 0), (2, 1)), ((0, 0), (2, 2))]
        for (pick, carrier), want in seq:
            self.assertEqual(self._feed(pick, carrier), want,
                             "after (%d,%d)" % (pick, carrier))

    def test_place_needs_a_prior_pick(self):
        self.assertEqual(self._feed(0, 0), (0, 0))
        self.assertEqual(self._feed(0, 0), (0, 0))

    def test_caps_and_invariant(self):
        for _ in range(15):
            self._feed(0, 1)
        self.assertEqual((self.lib.StatusCounters_Picks(),
                          self.lib.StatusCounters_Places()), (12, 0))
        for _ in range(15):
            self._feed(0, 0)
        picks, places = (self.lib.StatusCounters_Picks(),
                         self.lib.StatusCounters_Places())
        self.assertEqual((picks, places), (12, 12))
        self.assertLessEqual(places, picks)

    def test_reset(self):
        self._feed(0, 1)
        self._feed(0, 0)
        self.lib.StatusCounters_Reset()
        self.assertEqual((self.lib.StatusCounters_Picks(),
                          self.lib.StatusCounters_Places()), (0, 0))


class SelfCheckReasons(unittest.TestCase):
    """Each failed check reports its name; the M frame carries it while BOOT."""

    def _boot_m_frames(self, rig, iterations=2500):
        rig.run(max_iterations=iterations)
        return [f for f in m_frames(rig) if f["state"] == "BOOT"]

    def _assert_fault(self, rig, name):
        frames = self._boot_m_frames(rig)
        self.assertTrue(frames, "no BOOT M frames")
        # Any check ordered before the target may report while it still fails
        # (ROUTE before the first route, BIAS while the gyro bias learns);
        # the steady-state reason is the last BOOT frame's fault.
        order = ["CONFIG", "ESTOP", "WHEEL", "IMU", "ROUTE", "BIAS",
                 "VISION", "ARM", "TOOL"]
        allowed = {None, name} | set(order[:order.index(name)])
        self.assertTrue({f["fault"] for f in frames} <= allowed,
                        {f["fault"] for f in frames} - allowed)
        self.assertEqual(frames[-1]["fault"], name)

    def test_config(self):
        self._assert_fault(Rig(configure={"drill": 8}), "CONFIG")

    def test_estop(self):
        rig = Rig()
        rig.buttons["estop"] = 1
        self._assert_fault(rig, "ESTOP")

    def test_wheel(self):
        rig = Rig()
        rig.wheels_on = False
        self._assert_fault(rig, "WHEEL")

    def test_imu(self):
        rig = Rig()
        rig.imu_on = False
        self._assert_fault(rig, "IMU")

    def test_bias_then_ready(self):
        rig = Rig()
        rig.run(max_iterations=2500)
        frames = m_frames(rig)
        self.assertTrue(frames)
        bias = [i for i, f in enumerate(frames) if f["fault"] == "BIAS"]
        ready = [i for i, f in enumerate(frames) if f["state"] == "READY"]
        self.assertTrue(bias and ready and max(bias) < min(ready),
                        "BIAS must clear before READY")
        self.assertTrue(all(f["fault"] is None for f in frames if f["state"] == "READY"))

    def test_route(self):
        # ROUTE sits ahead of BIAS in the check order, so a car that never had
        # radar reports ROUTE, not BIAS. Reach READY first, then lose the radar
        # peer inside the same run: the car drops back to BOOT and the M frames
        # report ROUTE.
        rig = Rig()

        def kill_radar(r, st):
            if st["state"] == "READY":
                r.peer.silent = True
                r.on_tick = None
        rig.on_tick = kill_radar
        rig.run(max_iterations=2500)
        frames = m_frames(rig)
        self.assertTrue(any(f["state"] == "READY" for f in frames),
                        "rig never reached READY")
        last_ready = max(i for i, f in enumerate(frames) if f["state"] == "READY")
        boot = [f for f in frames[last_ready + 1:] if f["state"] == "BOOT"]
        self.assertTrue(boot, "no BOOT M frames after radar loss")
        self.assertTrue(all(f["fault"] == "ROUTE" for f in boot),
                        [f["fault"] for f in boot])

    def test_arm(self):
        self._assert_fault(Rig(configure={"arm.absent": 1}), "ARM")

    def test_tool(self):
        rig = Rig()
        rig.car.workcell_pose(-90.0, 300.0, 35.0, 60.0)   # lift off travel_mm
        self._assert_fault(rig, "TOOL")

    def test_vision_unreachable_on_wire_but_reported(self):
        """M frames need the peer that VISION checks, so the reason only shows
        in CarStatus/S telemetry: drive the car without the K230 runtime."""
        rig = Rig()
        seen = []
        for _ in range(24):
            rig.advance(500)
            seen.append(rig.status()["selfcheck"])
        self.assertEqual(seen[-1], "VISION")
        self.assertIn("BIAS", seen[:-1])
        self.assertEqual(m_frames(rig), [])   # no peer: the M frame never flows


class CounterUnitEdges(unittest.TestCase):
    """places<=picks and the 12 cap hold even for adversarial orderings."""

    def test_expected_counts_invariants(self):
        for done in range(49):
            picks, places = expected_counts(done)
            self.assertLessEqual(places, picks)
            self.assertLessEqual(picks, 12)
            self.assertLessEqual(places, 12)
        self.assertEqual(expected_counts(48), (12, 12))


if __name__ == "__main__":
    unittest.main(verbosity=2)
