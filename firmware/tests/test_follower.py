"""Path follower, speed profile and chassis drills through Car_Step.

Runs the real core (host build) against the kin rig: C fixtures for the pure
profile/follower math, then drill paths 1-7, fine-stop variants, abort cases and
the route acceptance table (per-node truth distance / heading error, per-stage
dock error) for both start zones and several obstacle sets.
"""
import json
import math
import subprocess
import unittest
from pathlib import Path

from corepaths import INCLUDES, TESTS_C, sources
from tools import hostcc
from host.sim.kin.rig import Rig, WHEEL_RADIUS_MM, WHEEL_HALF_SPAN_MM, \
    WHEEL_PULSES_PER_REV, WHEEL_SIGNS, ZONE_INITIAL

ROOT = Path(__file__).resolve().parents[2]
CRUISE = 400.0   # mission.json cruise_mm_s (M1-9 baseline)
ACCEL = 800.0    # mission.json accel_mm_s2
# follower_host.c drives its own FollowConfig, independent of mission.json.
FIXTURE_CRUISE = 250.0
FIXTURE_ACCEL = 500.0
DT = 0.01
DOCK_MM = 8.0
DOCK_DEG = 1.5
VIA_MM = 20.0
VIA_DEG = 3.0

DRILLS = {
    1: [(0.0, 1000.0, 0.0)],
    2: [(1000.0, 0.0, 0.0)],
    3: [(-1000.0, 0.0, 0.0)],
    4: [(0.0, 0.0, 120.0), (0.0, 0.0, -120.0), (0.0, 0.0, 0.0)],
    5: [(0.0, 0.0, -120.0), (0.0, 0.0, 120.0), (0.0, 0.0, 0.0)],
    6: [(0.0, 1000.0, 0.0), (-1000.0, 1000.0, 90.0), (-1000.0, 0.0, 180.0),
        (0.0, 0.0, -90.0), (0.0, 0.0, 0.0)],
    7: [(0.0, 1000.0, 0.0), (1000.0, 1000.0, 0.0), (1000.0, 0.0, 0.0),
        (0.0, 0.0, 0.0)],
}
STRAIGHT = {1: "y", 2: "x", 3: "x"}


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def run_fixture(name, extra_sources):
    exe = hostcc.build([TESTS_C / (name + "_host.c"), *extra_sources],
                       name + "_host", includes=INCLUDES)
    return subprocess.run([str(exe)], capture_output=True, text=True)


def run_drill(n, configure=None, record=False):
    cfg = {"drill": n}
    if configure:
        cfg.update(configure)
    rig = Rig(configure=cfg)
    rig.plant.reset_pose(0.0, 0.0, 0.0)
    samples = []

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
        if record:
            tx, ty, tyaw = r.truth()
            tw = st.get("twist") or [0.0, 0.0, 0.0]
            samples.append((tx, ty, tyaw, math.hypot(tw[0], tw[1]),
                            st["speed_limit_mm_s"]))
    rig.on_tick = press
    st = rig.run()
    return rig, st, samples


def check_drill_dynamics(n, samples):
    """Speed cap and accel bound on the commanded twist.

    Every consecutive pair obeys |dv| <= accel*dt*1.05 plus a 2 mm/s margin for
    the cross-track/heading correction terms riding on the profile speed. The
    only exemption is a step whose cap is zero (authorization revoked): the
    follower outputs zero that step and re-accelerates from rest when it returns.
    Node arrivals are no longer exempt — m1-5b item 6 makes the brake profile
    reach one accel step before a stop node is declared reached.
    Returns (max_speed, max_delta).
    """
    max_speed = 0.0
    max_delta = 0.0
    step_bound = ACCEL * DT * 1.05 + 2.0
    bound = math.hypot(CRUISE, 80.0) + 0.5   # cruise + cross-track correction
    prev = None
    for i, (_, _, _, speed, cap) in enumerate(samples):
        max_speed = max(max_speed, speed)
        if prev is not None and cap > 0.0 and prev[1] > 0.0:
            d = abs(speed - prev[0])
            max_delta = max(max_delta, d)
            self_assert(d <= step_bound,
                        "drill %d step %d speed jump %.3f > %.3f"
                        % (n, i, d, step_bound))
        prev = (speed, cap)
    self_assert(max_speed <= bound,
                "drill %d commanded speed %.2f > %.2f" % (n, max_speed, bound))
    return max_speed, max_delta


def self_assert(cond, msg):
    if not cond:
        raise AssertionError(msg)


class ProfileFixture(unittest.TestCase):
    def test_profile_speed_cases(self):
        result = run_fixture("profile", sources("motion/profile.c"))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("PASS profile", result.stdout)


class FollowerFixture(unittest.TestCase):
    def test_scripted_cap_run(self):
        result = run_fixture("follower",
                             sources("motion/follower.c", "motion/profile.c"))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        lines = result.stdout.strip().splitlines()
        end = [l for l in lines if l.startswith("END ")]
        self.assertTrue(end, result.stdout)
        _, state, x, y, yaw = end[0].split()
        self.assertEqual(state, "5")   # FOLLOW_DONE
        self.assertLessEqual(abs(float(x)), 2.0)
        self.assertLessEqual(abs(float(y) - 1000.0), 2.0)
        self.assertLessEqual(abs(wrap_deg(float(yaw) * 180.0 / math.pi)), 0.5)
        speeds = [float(l.split(",")[1]) for l in lines
                  if l[:1].isdigit() and "," in l]
        self.assertTrue(speeds)
        self.assertLessEqual(max(speeds), FIXTURE_CRUISE + 0.5)
        # Accel bound on every consecutive pair except the cap-zero window
        # (authorization revoked: the follower outputs zero and restarts from 0).
        caps = [250.0 if i < 800 else (100.0 if i < 1300 else (0.0 if i < 1600 else 250.0))
                for i in range(len(speeds))]
        for i in range(1, len(speeds)):
            if caps[i] <= 0.0 or caps[i - 1] <= 0.0:
                continue
            d = abs(speeds[i] - speeds[i - 1])
            self.assertLessEqual(d, FIXTURE_ACCEL * DT * 1.05 + 2.0,
                                 "speed jump at step %d: %.3f" % (i, d))
        # The scripted cap must be respected while it is nonzero.
        for i, (v, c) in enumerate(zip(speeds, caps)):
            if c > 0.0:
                self.assertLessEqual(v, c + 0.5,
                                     "step %d speed %.2f exceeds cap %.1f" % (i, v, c))
        turnrot = [l for l in lines if l.startswith("TURNROT ")]
        self.assertTrue(turnrot, "missing TURNROT line")
        deg, state = turnrot[0].split()[1:3]
        self.assertEqual(state, "5")
        # 270 deg target == -90 deg: short-way turn integrates ~90 deg, never ~270.
        self.assertLessEqual(float(deg), 120.0,
                             "heading wrap missing: turned %.1f deg" % float(deg))
        # TURN with cap revoked: yaw rate decays at turn_accel, state holds TURN,
        # and the turn resumes to DONE when authority returns.
        turnrev = [l for l in lines if l.startswith("TURNREV ")]
        self.assertTrue(turnrev, "missing TURNREV line")
        w_step, w_rev_end, revoked, resumed, tstate = turnrev[0].split()[1:6]
        self.assertGreaterEqual(int(revoked), 50, "cap-0 window not exercised")
        self.assertGreater(int(resumed), 0, "turn did not resume after cap return")
        self.assertEqual(tstate, "5", "TURNREV did not finish: state %s" % tstate)
        bound = math.radians(180.0) * DT * 1.05 + math.radians(0.2)
        self.assertGreaterEqual(float(w_step), 0.0)
        self.assertLessEqual(float(w_step), bound,
                             "yaw-rate step %.5f exceeds %.5f"
                             % (float(w_step), bound))
        # Revoked authority must burn the yaw rate to ~0, not keep turning.
        self.assertLessEqual(float(w_rev_end), math.radians(1.0),
                             "yaw rate %.4f still live at end of cap-0 window"
                             % float(w_rev_end))
        # Pass-through node: commanded speed stays >= 90% cruise within +/-5 steps.
        pass_lines = [l for l in lines if l.startswith("PASS,")]
        via = [l for l in lines if l.startswith("PASSVIA ")]
        self.assertTrue(via, "missing PASSVIA line")
        via_i = int(via[0].split()[1])
        self.assertGreaterEqual(via_i, 5)
        window = [float(l.split(",")[2]) for l in pass_lines
                  if via_i - 5 <= int(l.split(",")[1]) <= via_i + 5]
        self.assertEqual(len(window), 11)
        for v in window:
            self.assertGreaterEqual(v, 0.9 * FIXTURE_CRUISE,
                                    "pass-through speed dropped to %.1f" % v)
        # Re-approach holds at the dock point: never strays >25 mm from it.
        reap = [l for l in lines if l.startswith("REAP ")]
        self.assertTrue(reap, "missing REAP line")
        dev, rstate = reap[0].split()[1:3]
        self.assertEqual(rstate, "5")
        self.assertLessEqual(float(dev), 25.0,
                             "re-approach hold drifted %.1f mm from dock" % float(dev))


class DrillTests(unittest.TestCase):
    def test_drills_1_to_7_nominal(self):
        closure = {}
        for n in range(1, 8):
            with self.subTest(drill=n):
                rig, st, samples = run_drill(n, record=True)
                self.assertEqual(st["state"], "DONE", "drill %d state %s" % (n, st["state"]))
                target = DRILLS[n][-1]
                tx, ty, tyaw = rig.truth()
                self.assertLessEqual(math.hypot(tx - target[0], ty - target[1]), 2.0,
                                     "drill %d position error" % n)
                self.assertLessEqual(abs(wrap_deg(tyaw - target[2])), 0.5,
                                     "drill %d heading error" % n)
                max_speed, max_delta = check_drill_dynamics(n, samples)
                print("drill %d: max_speed=%.1f max_step_delta=%.2f"
                      % (n, max_speed, max_delta))
                if n in STRAIGHT:
                    axis = STRAIGHT[n]
                    # samples are (x, y, yaw_deg, speed, cap); index 0=x, 1=y
                    vals = [s[0] if axis == "x" else s[1] for s in samples]
                    tgt = target[0] if axis == "x" else target[1]
                    worst = max(vals) - tgt if tgt >= 0 else tgt - min(vals)
                    self.assertLessEqual(worst, 3.0,
                                         "drill %d overshoot %.2f mm" % (n, worst))
                if n in (6, 7):
                    closure[n] = (tx, ty, tyaw)
                    print("drill %d closure error: dx=%.3f dy=%.3f dyaw=%.3f deg"
                          % (n, tx, ty, wrap_deg(tyaw)))
        print("drill closure:", closure)

    def test_fine_stop_tight_residual(self):
        """fine_min 0.05 mm / 0.02 deg: every path issues 1-2 relative moves and
        still ends within 1 mm / 0.2 deg of the planned node."""
        for n in (1, 6):
            with self.subTest(drill=n):
                rig = Rig(configure={"drill": n, "follower.fine_min_mm": 0.05,
                                     "follower.fine_min_deg": 0.02})
                rig.plant.reset_pose(0.0, 0.0, 0.0)
                moves = []
                orig = rig.plant.start_move

                def spy(pulses, move_id):
                    moves.append((list(pulses), move_id, rig.car.status()["pose"]))
                    return orig(pulses, move_id)
                rig.plant.start_move = spy

                def press(r, st):
                    if st["state"] == "READY":
                        r.buttons["start"] = 1
                rig.on_tick = press
                st = rig.run()
                self.assertEqual(st["state"], "DONE")
                self.assertGreaterEqual(len(moves), 1, "drill %d issued no fine move" % n)
                self.assertLessEqual(len(moves), 2, "drill %d moves %s" % (n, moves))
                for m in moves:
                    self._check_move_matches_residual(rig, m, DRILLS[n][-1])
                tx, ty, tyaw = rig.truth()
                tgt = DRILLS[n][-1]
                self.assertLessEqual(math.hypot(tx - tgt[0], ty - tgt[1]), 1.0)
                self.assertLessEqual(abs(wrap_deg(tyaw - tgt[2])), 0.2)

    def _check_move_matches_residual(self, rig, move, target):
        """The commanded pulses must equal Mecanum_DeltaToPulses of the pose residual."""
        pulses, _, pose = move
        est_x, est_y = pose[0], pose[1]
        est_yaw = pose[2]                     # status pose yaw is radians
        fx, fy = target[0] - est_x, target[1] - est_y
        dyaw = math.radians(target[2]) - est_yaw
        c, s = math.cos(est_yaw), math.sin(est_yaw)
        dx, dy = c * fx + s * fy, -s * fx + c * fy   # body_delta convention
        h = WHEEL_HALF_SPAN_MM
        wheel = [dy - (-dx) - h * dyaw, dy + (-dx) + h * dyaw,
                 dy + (-dx) - h * dyaw, dy - (-dx) + h * dyaw]
        ppm = WHEEL_PULSES_PER_REV / (2.0 * math.pi * WHEEL_RADIUS_MM)
        expected = [int(round(WHEEL_SIGNS[i] * wheel[i] * ppm)) for i in range(4)]
        for i in range(4):
            self.assertLessEqual(abs(pulses[i] - expected[i]), 4,
                                 "wheel %d pulses %s vs residual %s" % (i, pulses[i], expected[i]))

    def test_fine_stop_disabled_position_mode(self):
        """position_mode off: relative moves refused, DONE inside dock tolerance."""
        rig = Rig(configure={"drill": 1, "follower.fine_min_mm": 0.05,
                             "follower.fine_min_deg": 0.02, "position_mode": 0})
        rig.plant.reset_pose(0.0, 0.0, 0.0)

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
        rig.on_tick = press
        st = rig.run()
        self.assertEqual(st["state"], "DONE")
        tx, ty, tyaw = rig.truth()
        self.assertLessEqual(math.hypot(tx - 0.0, ty - 1000.0), DOCK_MM)
        self.assertLessEqual(abs(wrap_deg(tyaw - 0.0)), DOCK_DEG)

    def test_estop_zeroes_rpm_next_cycle(self):
        rig = Rig(configure={"drill": 1})
        rig.plant.reset_pose(0.0, 0.0, 0.0)
        seen_moving = []
        after = []

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
            if st["state"] == "RUN" and not rig.buttons["estop"]:
                rpm, fresh = r.car.wheel_rpm()
                if fresh and max(abs(v) for v in rpm) > 50.0:
                    seen_moving.append(st["now_ms"])
                    if len(seen_moving) == 30:
                        r.buttons["estop"] = 1
            rpm, fresh = r.car.wheel_rpm()
            if rig.buttons["estop"]:
                after.append((st["now_ms"], list(rpm), fresh))
        rig.on_tick = press
        st = rig.run()
        self.assertTrue(seen_moving, "car never moved")
        self.assertEqual(st["state"], "FAULT")
        # after[0] is the tick the button was pressed: its rpm predates the estop.
        # Every fresh rpm written from the next tick on must be zero.
        fresh = [rpm for _, rpm, f in after[1:] if f]
        self.assertTrue(fresh, "no rpm sample after estop")
        for rpm in fresh:
            self.assertTrue(all(abs(v) < 1e-6 for v in rpm),
                            "rpm not zero after estop: %s" % rpm)

    def test_loc_lost_zeroes_rpm(self):
        rig = Rig(configure={"drill": 1})
        rig.plant.reset_pose(0.0, 0.0, 0.0)
        dropped = {"done": False}
        after = []

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
            rpm, fresh = r.car.wheel_rpm()
            if st["state"] == "RUN" and not dropped["done"]:
                if fresh and max(abs(v) for v in rpm) > 50.0:
                    r.wheels_on = False     # encoder drop-out -> loc timeout -> LOST
                    dropped["done"] = True
            if dropped["done"]:
                after.append((st["now_ms"], list(rpm), fresh, st["loc"]))
                if st["state"] == "FAULT":
                    r.wheels_on = True
        rig.on_tick = press
        st = rig.run()
        self.assertEqual(st["state"], "FAULT")
        lost_seen = [a for a in after if a[3] == "LOST"]
        self.assertTrue(lost_seen, "localizer never reported LOST")
        # Once LOST, commanded rpm must be zero on the next written sample.
        idx = after.index(lost_seen[0])
        for _, rpm, fresh, _ in after[idx:idx + 4]:
            if fresh:
                self.assertTrue(all(abs(v) < 1e-6 for v in rpm),
                                "rpm not zero after LOST: %s" % rpm)
                break
        else:
            self.fail("no rpm sample after LOST")


class DrillModeTests(unittest.TestCase):
    """m1-5b review fixes: drill-mode arm exemption, IDLE scan, config check,
    uninitialised wheel sample and the relative-move abort contract."""

    def test_arm_absent_drill_completes_but_mission_stays_boot(self):
        # Drill without the arm fitted must still drive the chassis path.
        rig = Rig(configure={"drill": 1, "arm.absent": 1})
        rig.plant.reset_pose(0.0, 0.0, 0.0)

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
        rig.on_tick = press
        st = rig.run()
        self.assertEqual(st["state"], "DONE", "drill with arm.absent: %s" % st["state"])
        # Mission mode without arm feedback never leaves BOOT.
        rig2 = Rig(configure={"arm.absent": 1})
        rig2.advance(30000)
        st2 = rig2.car.status()
        self.assertEqual(st2["state"], "BOOT")
        self.assertFalse(rig2.car.motors_enabled())

    def test_drill_never_requests_qr_scan(self):
        rig = Rig(configure={"drill": 6})
        rig.plant.reset_pose(0.0, 0.0, 0.0)

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
        rig.on_tick = press
        st = rig.run()
        self.assertEqual(st["state"], "DONE")
        wire = bytes(rig.f407_to_k230)
        self.assertNotIn(b"MODE,QR", wire)
        self.assertTrue(b"MODE," not in wire or b"MODE,IDLE" in wire,
                        "drill scan request was not IDLE")

    def test_drill_index_out_of_range_is_config_fault(self):
        rig = Rig(configure={"drill": 8})
        rig.advance(30000)
        st = rig.car.status()
        self.assertEqual(st["state"], "BOOT")
        self.assertEqual(st["stop"], "CONFIG")
        self.assertFalse(rig.car.motors_enabled())
        self.assertEqual(rig.car.wheel_rpm()[0], [0.0, 0.0, 0.0, 0.0])

    def test_fine_move_without_wheel_sample_never_reports_done(self):
        """wheels_read false while a relative move is pending: fine_done must stay
        false, so FINE can only leave via fine_off/timeout, never a stale move_id."""
        rig = Rig(configure={"drill": 1, "follower.fine_min_mm": 0.05,
                             "follower.fine_min_deg": 0.02})
        rig.plant.reset_pose(0.0, 0.0, 0.0)
        seen = {"fine_ms": None, "left_ms": None}

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
            if st.get("follow_state") == "FINE" and seen["fine_ms"] is None:
                seen["fine_ms"] = st["now_ms"]
                # Encoder drop-out with the sample marked invalid: port_wheels_read
                # returns false, so the core's WheelSample stays zeroed.
                r.wheels_on = False
                r.car.set_wheels(st["now_ms"], [0, 0, 0, 0], 0, 0, 0)
            if seen["fine_ms"] is not None and seen["left_ms"] is None \
                    and st.get("follow_state") != "FINE":
                seen["left_ms"] = st["now_ms"]
                r.wheels_on = True
        rig.on_tick = press
        st = rig.run()
        self.assertIsNotNone(seen["fine_ms"], "FINE state never reached")
        self.assertIsNotNone(seen["left_ms"], "follower stuck in FINE")
        # With wheel_ok false, fine_done can never fire: FINE leaves only through
        # fine_off (LOC timeout ~100 ms) or the 1500 ms fine timeout. A phantom
        # fine_done from stale/uninitialized wheel data would leave within ~30 ms.
        self.assertGreaterEqual(seen["left_ms"] - seen["fine_ms"], 80,
                                "FINE left after %d ms on a phantom fine_done"
                                % (seen["left_ms"] - seen["fine_ms"]))

    def test_estop_aborts_relative_move_and_freezes_truth(self):
        rig = Rig(configure={"drill": 1, "follower.fine_min_mm": 0.05,
                             "follower.fine_min_deg": 0.02})
        rig.plant.reset_pose(0.0, 0.0, 0.0)
        # Slow the relative move so it is still running when the estop lands:
        # at the default 30 rpm a ~40-pulse fine move finishes in ~2 ticks and
        # "abort" is indistinguishable from "completed".
        rig.plant.move_rpm = 3.0
        fired = {"estop": False, "ms": None}
        truth_log = []

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
            if not fired["estop"] and st.get("follow_state") == "FINE":
                r.buttons["estop"] = 1
                fired["estop"] = True
                fired["ms"] = st["now_ms"]
            truth_log.append((st["now_ms"], *r.truth()))
        rig.on_tick = press
        st = rig.run()
        self.assertTrue(fired["estop"], "FINE state never reached")
        self.assertEqual(st["state"], "FAULT")
        # truth_log rows are (now_ms, x, y, yaw_deg); recompute per-tick speed.
        speeds = []
        for i in range(1, len(truth_log)):
            dt = (truth_log[i][0] - truth_log[i - 1][0]) / 1000.0
            if dt > 0:
                speeds.append((truth_log[i][0],
                               math.hypot(truth_log[i][1] - truth_log[i - 1][1],
                                          truth_log[i][2] - truth_log[i - 1][2]) / dt))
        # The abort must stop truth within a few ticks of the estop: allow 30 ms
        # for the zero-rpm write to reach the plant, then every later tick is still.
        grace_end = fired["ms"] + 30
        post = [(ms, v) for ms, v in speeds if ms > grace_end]
        self.assertTrue(post, "no truth samples after the estop")
        for ms, v in post:
            self.assertLess(v, 0.5, "truth still moving %.3f mm/s at %d" % (v, ms))
        anchor = next(row for row in truth_log if row[0] > grace_end)
        for row in truth_log:
            if row[0] > anchor[0]:
                self.assertLess(math.hypot(row[1] - anchor[1], row[2] - anchor[2]), 0.05,
                                "truth drifted after the abort")


class MissionDriveContinuity(unittest.TestCase):
    """m1-5b item 5: a pass-through node must not bleed speed in the real mission."""

    def test_stage7_collinear_node_keeps_speed(self):
        """Stage 7 runs node7 -> node4 -> zone-0 exit along y=340: node4 is a
        collinear pass-through under the M1-9 constant-heading route."""
        rig = Rig()
        samples = []

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
            if st["state"] == "RUN" and st["stage"] == 7 and st["mission"] == "DRIVE":
                tw = st.get("twist") or [0.0, 0.0, 0.0]
                samples.append((st["now_ms"], st["waypoint"],
                                math.hypot(tw[0], tw[1])))
        rig.on_tick = press
        st = rig.run()
        self.assertEqual(st["state"], "DONE")
        # Stage 7 nodes: [node7 stop, node4 pass-through, node0 transit, dock,
        # park]. waypoint==2 marks node4 reached — the car must still be at
        # cruise on the next leg (900 mm to the following stop).
        hit = next((i for i, (_, wp, _) in enumerate(samples) if wp >= 2), None)
        self.assertIsNotNone(hit, "stage 7 collinear node never reached")
        window = samples[max(0, hit - 5):hit + 6]
        self.assertEqual(len(window), 11)
        for _, wp, speed in window:
            self.assertGreaterEqual(speed, 0.9 * CRUISE,
                                    "stage 7 via node speed dropped to %.1f" % speed)


class PathPlanFixture(unittest.TestCase):
    """M1-9: planner node coordinates come from PathPlan_Config."""

    def test_configured_nodes_drive_the_route(self):
        result = run_fixture("path_plan", sources("nav/path_plan.c"))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("ALL PASS", result.stdout)


class ConstantHeadingStrategy(unittest.TestCase):
    """M1-9: each stage turns at most once at a clearance-allowed node."""

    COMBOS = [(1, []), (1, [3]), (1, [3, 7]), (2, []), (2, [3]), (2, [3, 7])]
    DOCK_YAW = [0.0, -90.0, 90.0, 0.0, -90.0, 90.0, 0.0, 0.0]

    @staticmethod
    def route(zone, grids):
        rig = Rig(zone=zone, grids=grids)
        rig.advance(4000)
        stages = {}
        for rec in rig.car.route_dump().split(";"):
            rec = rec.strip()
            if not rec:
                continue
            s, i, x, y, yaw = rec.split(",")
            stages.setdefault(int(s), []).append(
                (float(x), float(y), float(yaw)))
        return stages

    @staticmethod
    def turn_positions(points, incoming_yaw):
        """Distinct positions where the commanded yaw changes inside a stage.

        incoming_yaw is the previous stage's final heading (initial yaw for
        stage 0). A 180 deg split inserts two heading-only points at one
        position, which counts as a single turn event here.
        """
        pos = []
        prev_yaw = incoming_yaw
        for x, y, yaw in points:
            if abs(wrap_deg(yaw - prev_yaw)) > 0.01:
                key = (round(x, 1), round(y, 1))
                if not pos or pos[-1] != key:
                    pos.append(key)
            prev_yaw = yaw
        return pos

    @staticmethod
    def heading_only(points):
        """Points that share a position with a neighbour but change yaw."""
        out = []
        for i, (x, y, yaw) in enumerate(points):
            for j in (i - 1, i + 1):
                if 0 <= j < len(points):
                    nx, ny, nyaw = points[j]
                    if math.hypot(nx - x, ny - y) <= 0.5 and \
                            abs(wrap_deg(nyaw - yaw)) > 0.01:
                        out.append((x, y))
                        break
        return out

    def permitted_nodes(self):
        field = json.loads((ROOT / "config/field.json").read_text())
        nodes = [tuple(p) for p in field["nodes_mm"]["value"]]
        clear = [float(c) for c in field["turn_clearance_mm"]["value"]]
        minimum = float(field["turn_min_clearance_mm"]["value"])
        # Audit positions: node 0 measured at zone1_exit, node 2 at zone2_exit
        # (host/tools/lane_audit.py uses the same convention).
        zones = field["start_zones"]
        pos = list(nodes)
        pos[0] = tuple(zones["zone1_exit"]["value"][:2])
        pos[2] = tuple(zones["zone2_exit"]["value"][:2])
        return pos, clear, minimum

    def test_six_combos_constant_heading(self):
        pos, clear, minimum = self.permitted_nodes()
        node_at = {}
        for nid, (x, y) in enumerate(pos):
            node_at[(round(float(x), 1), round(float(y), 1))] = nid
        zone_centers = {(150.0, 150.0), (150.0, 2250.0)}
        for zone, grids in self.COMBOS:
            with self.subTest(zone=zone, grids=grids):
                stages = self.route(zone, grids)
                self.assertEqual(sorted(stages), list(range(8)))
                net = 0.0
                for s in range(8):
                    pts = stages[s]
                    # Both zone profiles start at yaw 0; later stages inherit
                    # the previous stage's final (docking) heading.
                    incoming = 0.0 if s == 0 else stages[s - 1][-1][2]
                    turns = self.turn_positions(pts, incoming)
                    self.assertLessEqual(
                        len(turns), 1,
                        "stage %d has %d turn positions %s"
                        % (s, len(turns), turns))
                    # A 180 deg change must be expressed as two ~90 deg steps;
                    # a single waypoint transition above 95 deg means the
                    # intermediate heading-only point was dropped.
                    yaws = [incoming] + [p[2] for p in pts]
                    steps = [abs(wrap_deg(yaws[i + 1] - yaws[i]))
                             for i in range(len(yaws) - 1)]
                    self.assertLessEqual(
                        max(steps, default=0.0), 95.0,
                        "stage %d yaw step %.1f deg" % (s, max(steps)))
                    # Every position where the commanded yaw changes - a
                    # mid-route heading-only point or a turn at the stage
                    # start - must sit on a permitted node, never inside a
                    # start-zone centre and never on a node whose measured
                    # turn clearance is below the minimum (nodes 3 and 6).
                    for hx, hy in turns + self.heading_only(pts):
                        key = (round(hx, 1), round(hy, 1))
                        self.assertNotIn(key, zone_centers,
                                         "stage %d turns inside a start zone" % s)
                        nid = node_at.get(key)
                        self.assertIsNotNone(
                            nid, "stage %d turn at unknown %s" % (s, key))
                        self.assertGreaterEqual(
                            clear[nid], minimum,
                            "stage %d turn at node %d (%.1f mm)"
                            % (s, nid, clear[nid]))
                    # Final heading equals the stage docking yaw.
                    self.assertAlmostEqual(
                        wrap_deg(pts[-1][2] - self.DOCK_YAW[s]), 0.0, places=3,
                        msg="stage %d final yaw %.2f" % (s, pts[-1][2]))
                    # Cumulative signed net turn.
                    net += sum(wrap_deg(pts[i][2] - (pts[i - 1][2] if i else incoming))
                               for i in range(len(pts)))
                    self.assertLessEqual(abs(net), 95.0,
                                         "stage %d net turn %.1f" % (s, net))
                    if zone == 1 and grids == [3]:
                        expected = [0.0, -90.0, 90.0, 0.0, -90.0, 90.0, 0.0, 0.0]
                        self.assertAlmostEqual(net, expected[s], places=1,
                                               msg="stage %d net %.2f" % (s, net))

    def test_outer_ring_turn_at_corner_node(self):
        """grids [11,17] block edges 7 and 9: stages {3,6} must route via node 8
        and place the in-place turn on a corner node (7 or 8), never on the
        forbidden node 3 or 6."""
        stages = self.route(1, [11, 17])
        corner_turns = []
        for s, pts in stages.items():
            for hx, hy in self.heading_only(pts):
                if (round(hx), round(hy)) in ((2050, 340), (2050, 2050)):
                    corner_turns.append((s, hx, hy))
        self.assertTrue(corner_turns,
                        "outer-ring route placed no turn at node 7 or 8")
        for s, hx, hy in corner_turns:
            self.assertNotIn((round(hx), round(hy)), ((1200, 2050), (2050, 1200)))


class RouteAcceptance(unittest.TestCase):
    """Per-node and per-stage truth errors on planned routes (zones 1 and 2)."""

    @staticmethod
    def parse_route(dump):
        route = {}
        for rec in dump.split(";"):
            rec = rec.strip()
            if not rec:
                continue
            s, i, x, y, yaw = rec.split(",")
            route.setdefault(int(s), []).append((float(x), float(y), float(yaw)))
        return route   # dump emits nodes already ordered by index

    @staticmethod
    def collect(zone, grids):
        rig = Rig(zone=zone, grids=grids)
        route = {}
        samples = []

        def tick(r, st):
            if not route and st["route_ready"]:
                route.update(RouteAcceptance.parse_route(r.car.route_dump()))
            if st["state"] == "READY":
                r.buttons["start"] = 1
            tx, ty, tyaw = r.truth()
            if st["state"] == "RUN":
                samples.append((st["stage"], st["mission"], tx, ty, tyaw,
                                st["waypoint"]))
        rig.on_tick = tick
        st = rig.run()
        return rig, st, route, samples

    def check_route(self, zone, grids):
        rig, st, route, samples = self.collect(zone, grids)
        self.assertEqual(st["state"], "DONE",
                         "zone %d grids %s state %s" % (zone, grids, st["state"]))
        self.assertTrue(route, "route dump empty")
        table = []
        for s in sorted(route):
            nodes = route[s]
            # Via nodes are judged on the drive leg only; station scans rotate in
            # place and would corrupt the closest-approach heading. Node arrival is
            # marked by the mission waypoint counter (Follow_Reached), not by the
            # closest approach — after a stop node the car rotates in place for the
            # next heading, which would fake a huge heading error at zero distance.
            drive_samples = [p for p in samples if p[0] == s and p[1] == "DRIVE"]
            self.assertTrue(drive_samples, "stage %d has no drive samples" % s)
            arrivals = {}
            prev_wp = 0
            for p in drive_samples:
                wp = p[5]
                while prev_wp < wp:
                    prev_wp += 1
                    idx = prev_wp - 1
                    if idx < len(nodes):
                        nx, ny, nyaw = nodes[idx]
                        arrivals[idx] = (math.hypot(p[2] - nx, p[3] - ny),
                                         abs(wrap_deg(p[4] - nyaw)))
            worst_via_mm = worst_via_deg = 0.0
            for idx, (nx, ny, nyaw) in enumerate(nodes[:-1]):
                d, h = arrivals.get(idx, (float("inf"), float("inf")))
                worst_via_mm = max(worst_via_mm, d)
                worst_via_deg = max(worst_via_deg, h)
            dock = nodes[-1]
            last = drive_samples[-1]
            dock_mm = math.hypot(last[2] - dock[0], last[3] - dock[1])
            dock_deg = abs(wrap_deg(last[4] - dock[2]))
            table.append((s, len(nodes), round(worst_via_mm, 2),
                          round(worst_via_deg, 3), round(dock_mm, 2),
                          round(dock_deg, 3)))
            self.assertLessEqual(worst_via_mm, VIA_MM,
                                 "zone %d grids %s stage %d via dist %.1f"
                                 % (zone, grids, s, worst_via_mm))
            self.assertLessEqual(worst_via_deg, VIA_DEG,
                                 "zone %d grids %s stage %d via heading %.2f"
                                 % (zone, grids, s, worst_via_deg))
            self.assertLessEqual(dock_mm, DOCK_MM,
                                 "zone %d grids %s stage %d dock dist %.1f"
                                 % (zone, grids, s, dock_mm))
            self.assertLessEqual(dock_deg, DOCK_DEG,
                                 "zone %d grids %s stage %d dock heading %.2f"
                                 % (zone, grids, s, dock_deg))
        return table

    def test_route_acceptance_zones_and_obstacles(self):
        results = {}
        for zone in (1, 2):
            for grids in ([], [3], [3, 7]):
                with self.subTest(zone=zone, grids=grids):
                    results[(zone, tuple(grids))] = self.check_route(zone, grids)
        for key, table in results.items():
            print("route zone=%d grids=%s" % (key[0], list(key[1])))
            for row in table:
                print("  stage %d nodes %d via %.2fmm/%.3fdeg dock %.2fmm/%.3fdeg" % row)


class LaneTableTests(unittest.TestCase):
    def test_lane_table_covers_route_edges(self):
        field = json.loads((ROOT / "config/field.json").read_text())
        edges = field["path_edges"]["value"]
        nodes = field["nodes_mm"]["value"]
        clearances = field["lane_clearance_mm"]["value"]
        rig = Rig(zone=1, grids=[3])
        rig.advance(2500)
        dump = rig.car.lane_dump()
        lanes = []
        for rec in dump.split(";"):
            rec = rec.strip()
            if rec:
                ax, ay, bx, by, cl = rec.split(",")
                lanes.append(tuple(float(v) for v in (ax, ay, bx, by, cl)))
        self.assertTrue(lanes, "lane dump empty")
        # Every path edge must appear as a lane segment carrying its measured
        # one-sided clearance (M1-9 lane_clearance_mm, no width formula).
        def seg_key(ax, ay, bx, by):
            return tuple(sorted(((round(ax, 1), round(ay, 1)),
                                 (round(bx, 1), round(by, 1)))))
        lane_keys = {seg_key(*l[:4]) for l in lanes}
        for ei, (a, b) in enumerate(edges):
            ax, ay = nodes[a]
            bx, by = nodes[b]
            key = seg_key(ax, ay, bx, by)
            self.assertIn(key, lane_keys, "edge %d missing from lane table" % ei)
            match = [l for l in lanes if seg_key(*l[:4]) == key]
            self.assertTrue(match)
            self.assertAlmostEqual(match[0][4], float(clearances[ei]), places=3,
                                   msg="edge %d clearance" % ei)
        # Narrowest clearance is the fallback for off-table segments.
        narrowest = min(float(c) for c in clearances)
        self.assertAlmostEqual(min(l[4] for l in lanes), narrowest, places=3)

    def test_route_edge_segments_resolve_in_lane_table(self):
        """Every planned segment that follows a field edge must match a lane entry.

        Replicates the car.c lookup: both endpoints within 1 mm, either order, and
        the clearance must equal the configured lane_clearance_mm for that edge.
        """
        field = json.loads((ROOT / "config/field.json").read_text())
        nodes = field["nodes_mm"]["value"]
        edges = field["path_edges"]["value"]
        clearances = field["lane_clearance_mm"]["value"]
        edge_of_seg = {}
        for ei, (a, b) in enumerate(edges):
            pa, pb = nodes[a], nodes[b]
            edge_of_seg[frozenset(((round(pa[0], 1), round(pa[1], 1)),
                                   (round(pb[0], 1), round(pb[1], 1))))] = ei
        rig = Rig(zone=1, grids=[3])
        rig.advance(2500)
        route = {}
        for rec in rig.car.route_dump().split(";"):
            rec = rec.strip()
            if rec:
                s, i, x, y, yaw = rec.split(",")
                route.setdefault(int(s), []).append((float(x), float(y)))
        lanes = []
        for rec in rig.car.lane_dump().split(";"):
            rec = rec.strip()
            if rec:
                ax, ay, bx, by, cl = rec.split(",")
                lanes.append(tuple(float(v) for v in (ax, ay, bx, by, cl)))
        checked = 0
        for s in sorted(route):
            ns = route[s]
            # Segment chain: stage start pose is the previous stage's last node;
            # for stage 0 it is the zone initial pose.
            chain = ([[ZONE_INITIAL[1][0], ZONE_INITIAL[1][1]]] + ns if s == 0
                     else [route[s - 1][-1]] + ns)
            for i in range(len(chain) - 1):
                a, b = chain[i], chain[i + 1]
                if math.hypot(b[0] - a[0], b[1] - a[1]) <= 1.0:
                    continue    # heading-only node
                key = frozenset(((round(a[0], 1), round(a[1], 1)),
                                 (round(b[0], 1), round(b[1], 1))))
                if key not in edge_of_seg:
                    continue    # station approach / zone transfer: fallback applies
                ei = edge_of_seg[key]
                match = [l for l in lanes
                         if frozenset(((round(l[0], 1), round(l[1], 1)),
                                       (round(l[2], 1), round(l[3], 1)))) == key]
                self.assertTrue(match, "stage %d seg %d->%d: no lane entry" % (s, i, i + 1))
                self.assertAlmostEqual(match[0][4], float(clearances[ei]), places=3,
                                       msg="stage %d seg %d->%d clearance" % (s, i, i + 1))
                checked += 1
        self.assertGreater(checked, 0, "no edge segments found in route")
        print("edge segments resolved against lane table:", checked)

    def test_off_table_segments_use_narrowest_clearance(self):
        """With the lane gate live, off-table driving reports the narrowest clearance.

        Dead reckoning grows sigma past the gate within seconds (that is the point
        of the gate before M1-6 field updates), so this observes the fallback while
        the car is still on zone-transfer/station legs — all values must be the
        narrowest table clearance or a real lane clearance, never anything else.
        """
        rig = Rig(configure={"ignore_lane_clearance": 0, "start_sigma_mm": 5.0})
        seen = set()

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
            if st["state"] == "RUN":
                seen.add(round(st["lane_clearance_mm"], 3))
        rig.on_tick = press
        st = rig.run()
        self.assertTrue(seen, "no lane clearance observed")
        field = json.loads((ROOT / "config/field.json").read_text())
        allowed = {round(float(c), 3) for c in field["lane_clearance_mm"]["value"]}
        narrowest = min(allowed)
        for v in seen:
            self.assertIn(v, allowed, "unexpected clearance %.3f" % v)
        self.assertIn(narrowest, seen, "narrowest fallback never used")


if __name__ == "__main__":
    unittest.main(verbosity=2)
