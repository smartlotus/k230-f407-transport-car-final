"""Car_Step safety behaviors: start latching, estop, link loss, localization gates.

Each test drives the kin rig (CarHost + Plant + RadarPeer + real K230 runtime)
on one virtual clock and asserts the supervisor/mission reaction.
"""
import subprocess
import unittest
from pathlib import Path

from corepaths import INCLUDES, ROOT
from tools import hostcc

from host.sim.kin.rig import Rig, ZONE_INITIAL
from host.sim.kin import binding
from app.link.protocol import StreamParser

BOOT, READY, RUN, RET, DONE, FAULT = "BOOT", "READY", "RUN", "RETURN", "DONE", "FAULT"


def drive_until(rig, predicate, max_ms=60000):
    """Run until predicate(status) or the car faults; returns final status."""
    rig.stop_when = predicate
    return rig.run()


class CarCore(unittest.TestCase):
    def test_no_start_stays_ready_with_zero_motion(self):
        rig = Rig()
        rig.stop_when = lambda st: st["state"] == READY and st["now_ms"] > 4000
        st = rig.run()
        self.assertEqual(st["state"], READY)
        self.assertFalse(rig.car.motors_enabled())
        self.assertEqual(rig.car.wheel_rpm()[0], [0.0, 0.0, 0.0, 0.0])
        self.assertEqual(st["mission"], "IDLE")
        self.assertEqual(rig.waypoints, 0)

    def test_start_requires_release_and_edge(self):
        rig = Rig()
        # Hold start from BOOT: the press during BOOT must not latch a start.
        rig.buttons["start"] = 1
        seen = {"ready_at": None, "released": False, "repressed": False,
                "started_held": False}

        def hook(r, st):
            if st["state"] == READY and seen["ready_at"] is None:
                seen["ready_at"] = st["now_ms"]
            if seen["ready_at"] is not None and not seen["released"] \
                    and st["now_ms"] > seen["ready_at"] + 500:
                r.buttons["start"] = 0
                seen["released"] = True
            if seen["released"] and not seen["repressed"] \
                    and st["now_ms"] > seen["ready_at"] + 700:
                r.buttons["start"] = 1
                seen["repressed"] = True
            # BOOT->READY->RUN takes at least two Car_Steps (the READY branch is an
            # else-if), but a broken edge check can still start the round while the
            # button stayed held; catch that here.
            if st["round_id"] >= 1 and not seen["released"]:
                seen["started_held"] = True
            if st["state"] in (DONE, FAULT):
                r.buttons["start"] = 0
        rig.on_tick = hook
        st = rig.run(max_iterations=120000)
        self.assertFalse(seen["started_held"],
                         "round started while the start button was still held")
        self.assertEqual(st["state"], DONE, st["state"])
        self.assertEqual(st["round_id"], 1)
        # A further press after DONE must not start a new round.
        rig._done = False
        rig._term_at = None
        rig.buttons["start"] = 1
        rig.advance(1000)
        st2 = rig.car.status()
        self.assertEqual(st2["state"], DONE)
        self.assertEqual(st2["round_id"], 1)

    def test_estop_zeroes_motion_and_faults(self):
        rig = Rig()
        fired = [False]
        estop_ms = [None]
        after = [None]

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
            if not fired[0] and st["mission"] == "DRIVE" and st["waypoint"] >= 2:
                r.buttons["estop"] = 1
                estop_ms[0] = st["now_ms"]
                fired[0] = True
            # The first Car_Step after the estop edge must already output zero rpm
            # and report motors disabled.
            if estop_ms[0] is not None and after[0] is None \
                    and st["now_ms"] > estop_ms[0]:
                rpm, fresh = r.car.wheel_rpm()
                after[0] = (list(rpm), fresh, r.car.motors_enabled())
        rig.on_tick = hook
        st = rig.run(max_iterations=90000)
        self.assertTrue(fired[0])
        self.assertIsNotNone(after[0])
        rpm, fresh, motors = after[0]
        self.assertTrue(fresh)
        self.assertEqual(rpm, [0.0, 0.0, 0.0, 0.0])
        self.assertFalse(motors)
        self.assertEqual(st["state"], FAULT)
        self.assertEqual(rig.car.wheel_rpm()[0], [0.0, 0.0, 0.0, 0.0])
        self.assertFalse(rig.car.motors_enabled())
        self.assertIn(b"ESTOP", bytes(rig.f407_to_k230))

    def test_silent_radar_never_leaves_boot(self):
        rig = Rig(radar_silent=True)

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
        rig.on_tick = hook
        rig.stop_when = lambda st: st["now_ms"] > 25000
        st = rig.run()
        self.assertEqual(st["state"], BOOT)
        self.assertEqual(st["radar"], "FAULT")
        self.assertFalse(rig.car.motors_enabled())
        self.assertEqual(rig.waypoints, 0)

    def test_radar_loss_after_ready_faults_link(self):
        rig = Rig()
        muted = [False]

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
            if not muted[0] and st["mission"] == "DRIVE":
                r.peer.silent = True
                muted[0] = True
        rig.on_tick = hook
        st = rig.run(max_iterations=90000)
        self.assertTrue(muted[0])
        self.assertEqual(st["state"], FAULT)
        self.assertEqual(st["mission_fault"], "LINK")
        self.assertEqual(rig.car.wheel_rpm()[0], [0.0, 0.0, 0.0, 0.0])

    def test_wheel_and_imu_dropout_fault_pose(self):
        for drop in ("wheels", "imu"):
            with self.subTest(drop=drop):
                rig = Rig()
                dropped = [False]

                def hook(r, st):
                    if st["state"] == READY:
                        r.buttons["start"] = 1
                    if not dropped[0] and st["mission"] == "DRIVE" and st["waypoint"] >= 1:
                        if drop == "wheels":
                            r.wheels_on = False
                        else:
                            r.imu_on = False
                        dropped[0] = True
                rig.on_tick = hook
                st = rig.run(max_iterations=90000)
                self.assertTrue(dropped[0])
                self.assertEqual(st["state"], FAULT)
                self.assertEqual(st["mission_fault"], "POSE")
                self.assertEqual(st["loc"], "LOST")
                self.assertEqual(rig.car.wheel_rpm()[0], [0.0, 0.0, 0.0, 0.0])

    def test_lane_clearance_blocks_motion_with_large_sigma(self):
        """Lane gate blocks motion when covariance exceeds the table clearance.

        M1-9 lowered the start covariance to 6 mm / 0.6 deg, which fits inside the
        narrowest configured clearance; force the old 30 mm sigma to exercise the
        blocking path."""
        rig = Rig(configure={"ignore_lane_clearance": 0, "start_sigma_mm": 30})

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
        rig.on_tick = hook
        st = rig.run(max_iterations=90000)
        self.assertEqual(st["state"], FAULT)
        self.assertEqual(st["mission_fault"], "POSE")
        self.assertEqual(rig.waypoints, 0)
        self.assertEqual(rig.truth()[0], ZONE_INITIAL[1][0])

    def test_ready_waits_for_gyro_bias_learning(self):
        """M1-9: READY requires bias_ready_ms of accumulated stationary bias
        learning; the flag must not flap once learned."""
        for drill in (0, 1):
            with self.subTest(drill=drill):
                rig = Rig(configure={"drill": drill} if drill else {})
                seen = {"bias_at": None, "ready_at": None, "flapped": False,
                        "bias_was": False}

                def hook(r, st, seen=seen):
                    b = bool(st.get("bias_ready"))
                    if seen["bias_was"] and not b:
                        seen["flapped"] = True
                    seen["bias_was"] = seen["bias_was"] or b
                    if b and seen["bias_at"] is None:
                        seen["bias_at"] = st["now_ms"]
                    if st["state"] == READY and seen["ready_at"] is None:
                        seen["ready_at"] = st["now_ms"]
                rig.on_tick = hook
                rig.stop_when = lambda st: st["now_ms"] > 9000
                st = rig.run()
                self.assertEqual(st["state"], READY)
                self.assertIsNotNone(seen["bias_at"], "bias_ready never asserted")
                self.assertIsNotNone(seen["ready_at"])
                self.assertGreaterEqual(seen["bias_at"], 3000,
                                        "bias ready too early: %s ms"
                                        % seen["bias_at"])
                self.assertGreaterEqual(seen["ready_at"], seen["bias_at"],
                                        "READY before bias_ready")
                self.assertFalse(seen["flapped"], "bias_ready flapped")

    def test_sigma_degradation_limits_speed_then_loses_pose(self):
        rig = Rig(configure={"ignore_lane_clearance": 0, "start_sigma_mm": 2})

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
        rig.on_tick = hook
        st = rig.run(max_iterations=120000)
        locs = [row[0] for row in rig.trace]
        self.assertIn("DEGRADED", locs)
        self.assertIn("LOST", locs)
        degraded = [row for row in rig.trace if row[0] == "DEGRADED"]
        self.assertTrue(all(row[1] == 100.0 for row in degraded))
        lost_rows = [row for row in rig.trace if row[0] == "LOST"]
        self.assertTrue(lost_rows)
        self.assertTrue(all(row[2] == 0.0 for row in lost_rows))
        self.assertEqual(st["state"], FAULT)
        self.assertEqual(st["mission_fault"], "POSE")

    def test_zone2_mission_returns_to_zone2_initial(self):
        rig = Rig(zone=2)

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
        rig.on_tick = hook
        st = rig.run(max_iterations=120000)
        self.assertEqual(st["state"], DONE, st["state"])
        tx, ty, _ = rig.truth()
        self.assertLessEqual(((tx - 150.0) ** 2 + (ty - 2250.0) ** 2) ** 0.5, 15.0)

    def test_config_id_mismatch_keeps_boot(self):
        rig = Rig(config_id="deadbeef")

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
        rig.on_tick = hook
        rig.stop_when = lambda st: st["now_ms"] > 8000
        st = rig.run()
        self.assertEqual(st["state"], BOOT)
        self.assertEqual(st["vision_alive"], 0)
        self.assertFalse(rig.car.motors_enabled())

    def test_drive_scan_then_qr_and_status_sequence(self):
        rig = Rig()
        scans = []

        def hook(r, st):
            if st["state"] == READY:
                r.buttons["start"] = 1
            scans.append((st["mission"], tuple(st["scan"])))
        rig.on_tick = hook
        st = rig.run(max_iterations=90000)
        self.assertEqual(st["state"], DONE)
        drive_scans = [s for m, s in scans if m == "DRIVE"]
        self.assertTrue(drive_scans)
        self.assertTrue(all(s[0] == 3 for s in drive_scans))  # VISION_DRIVE
        self.assertTrue(any(m == "QR" and s[0] == 0 for m, s in scans))
        frames = StreamParser().feed(bytes(rig.f407_to_k230), rig.clock[0])
        m_states = [f["state"] for f in frames if f["type"] == "M"]
        order = [s for s in (RUN, RET, DONE) if s in m_states]
        self.assertEqual(order, [RUN, RET, DONE])
        self.assertTrue(any(f["type"] == "M" and f.get("task") == "521+231+125+312"
                            for f in frames))

    def test_car_sil_boot_only(self):
        sil = ROOT / "firmware" / "host" / "car_sil.c"
        board = ROOT / "firmware" / "board"
        exe = hostcc.build([*binding._sources(), sil], "car_sil",
                           includes=INCLUDES + [board])
        proc = subprocess.run([str(exe), "--steps", "300"], capture_output=True,
                              text=True, timeout=60)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        lines = [ln for ln in proc.stdout.splitlines() if ln.strip()]
        self.assertTrue(lines)
        self.assertTrue(all("state=BOOT" in ln for ln in lines), lines[:2])


if __name__ == "__main__":
    unittest.main(verbosity=2)
