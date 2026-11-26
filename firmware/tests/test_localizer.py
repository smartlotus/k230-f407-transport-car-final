"""Wheel odometry and the prediction half of the localizer (host build of the core)."""
import math
import subprocess
import unittest

from corepaths import INCLUDES, TESTS_C, sources
from tools import hostcc

RADIUS, HALF_SPAN, PPR, SIGN = 34.0, 221.0, 3200.0, (1, -1, 1, -1)
INIT, OK, DEGRADED, LOST = range(4)


def pulses_for(dx, dy, dyaw):
    """Motor pulses for a body displacement (+X right, +Y front, yaw counter-clockwise)."""
    f, l, kw = dy, -dx, HALF_SPAN * dyaw
    rolling = (f - l - kw, f + l + kw, f + l - kw, f - l + kw)
    return [s * w * PPR / (2 * math.pi * RADIUS) for s, w in zip(SIGN, rolling)]


class Rig:
    def __init__(self):
        exe = hostcc.build([TESTS_C / "localizer_host.c",
                            *sources("est/localizer.c", "est/odometry.c", "motion/mecanum.c")],
                           "localizer_host", includes=INCLUDES)
        self.process = subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.ms = 0
        self.total = [0.0] * 4

    def ask(self, text):
        self.process.stdin.write(text + "\n")
        self.process.stdin.flush()
        return self.process.stdout.readline().strip()

    def reset(self, x=0.0, y=0.0, yaw=0.0, sigma_mm=0.0, sigma_rad=0.0):
        self.ask("R %r %r %r %r %r %d" % (x, y, yaw, sigma_mm, sigma_rad, self.ms))

    def step(self, dx=0.0, dy=0.0, dyaw=0.0, gyro=None, dt=10, gyro_bias=0.0, wheel=True):
        """Advance dt ms with a body displacement; gyro=None reports the true rate."""
        self.ms += dt
        rate = dyaw / (dt / 1000) if gyro is None else gyro
        if gyro is not False:
            self.ask("G %d %r" % (self.ms, rate + gyro_bias))
        if not wheel:
            return None
        self.total = [t + p for t, p in zip(self.total, pulses_for(dx, dy, dyaw))]
        return self.ask("W %d %d %d %d %d" % (self.ms, *[round(t) for t in self.total]))

    def pose(self):
        row = [float(v) for v in self.ask("P").split()]
        return dict(x=row[0], y=row[1], yaw=row[2], pxx=row[3], pyy=row[4], ptt=row[5], bias=row[6],
                    stationary=row[7] == 1, slip=row[8] == 1, wheels_still=row[9] == 1)

    def state(self, normal=0.0, clearance=60.0):
        return int(self.ask("S %d %r %r" % (self.ms, normal, clearance)))

    def at(self, ms):
        row = self.ask("A %d" % ms)
        return None if row == "-" else [float(v) for v in row.split()]

    def close(self):
        self.process.stdin.close()
        self.process.wait(timeout=5)
        self.process.stdout.close()


class LocalizerTests(unittest.TestCase):
    def setUp(self):
        self.rig = Rig()
        self.addCleanup(self.rig.close)

    def start(self, **pose):
        self.rig.reset(**pose)
        self.rig.step()  # First wheel and gyro samples only set the references.

    def test_gyro_scale_integrates_bias_corrected_rate(self):
        """RB-3 gyro_scale: integrated yaw = scale * (rate - bias); the scale
        multiplies the de-biased rate, not the raw sample."""
        for scale in (0.95, 1.05):
            with self.subTest(scale=scale):
                self.rig.ask("Y %r" % scale)
                self.rig.reset()
                self.rig.total = [0.0] * 4
                bias = 0.3
                # Stationary: wheels still + gyro steady past still_ms (200)
                # so the bias learner converges on the raw rate 0.3 rad/s.
                for _ in range(250):
                    self.rig.step(gyro=bias, dt=100)
                learned = self.rig.pose()
                est = learned["bias"]
                self.assertAlmostEqual(est, bias, delta=0.01)
                # Moving at raw rate R for 2 s; the believed yaw advances by
                # scale*(R - est)*t on top of the learning-phase transient.
                rate = 1.0
                for _ in range(200):
                    self.rig.step(gyro=rate, dy=0.5, dt=10)
                expected = scale * (rate - est) * 2.0
                gained = self.rig.pose()["yaw"] - learned["yaw"]
                self.assertAlmostEqual(gained, expected, delta=0.02,
                                       msg="scale %s: gained %r vs expected %r"
                                       % (scale, gained, expected))

    def test_not_initialised_until_reset(self):
        self.assertEqual(self.rig.state(), INIT)
        self.rig.step(dy=5)
        self.assertEqual(self.rig.pose()["y"], 0.0)

    def test_straight_strafe_and_turn_follow_the_frame_conventions(self):
        self.start(x=150, y=150)
        for unused in range(100):
            self.rig.step(dy=10)  # body forward at zero yaw is field +Y
        p = self.rig.pose()
        self.assertAlmostEqual(p["x"], 150, delta=.05)
        self.assertAlmostEqual(p["y"], 1150, delta=.05)
        for unused in range(50):
            self.rig.step(dx=4)   # body right at zero yaw is field +X
        self.assertAlmostEqual(self.rig.pose()["x"], 350, delta=.05)
        for unused in range(90):
            self.rig.step(dyaw=math.radians(1))
        p = self.rig.pose()
        self.assertAlmostEqual(p["yaw"], math.pi / 2, delta=1e-4)
        self.assertAlmostEqual(p["x"], 350, delta=.2)
        for unused in range(40):
            self.rig.step(dy=5)   # forward after a +90 degree turn is field -X
        p = self.rig.pose()
        self.assertAlmostEqual(p["x"], 150, delta=.3)
        self.assertAlmostEqual(p["y"], 1150, delta=.3)

    def test_arc_uses_midpoint_heading(self):
        self.start()
        radius, steps = 500.0, 157
        dyaw = (math.pi / 2) / steps
        for unused in range(steps):
            self.rig.step(dy=radius * dyaw, dyaw=dyaw)
        p = self.rig.pose()  # Quarter circle to the left of the start heading (+Y).
        self.assertAlmostEqual(p["x"], -radius, delta=1.0)
        self.assertAlmostEqual(p["y"], radius, delta=1.0)

    def test_uncertainty_grows_with_distance_not_with_sample_rate(self):
        results = []
        for dt, step in ((10, 2.5), (20, 5.0)):
            rig = Rig()
            self.addCleanup(rig.close)
            rig.reset()
            rig.step(dt=dt)
            for unused in range(int(1000 / step)):
                rig.step(dy=step, dt=dt)
            results.append(rig.pose())
        fine, coarse = results
        along, cross = math.sqrt(fine["pyy"]), math.sqrt(fine["pxx"])
        self.assertAlmostEqual(along, 20.0, delta=1.0)   # 2 % of 1000 mm
        self.assertAlmostEqual(cross, 30.0, delta=1.5)   # 3 % across the motion, plus heading coupling
        self.assertAlmostEqual(math.sqrt(coarse["pyy"]), along, delta=.6)
        self.assertAlmostEqual(math.sqrt(coarse["pxx"]), cross, delta=.6)

    def test_strafe_growth_scales_with_k_strafe(self):
        """M2-4b: lateral travel grows along-motion sigma by k_strafe*distance,
        not k_along*distance; k_strafe=0 leaves pure strafe with no along growth."""
        results = []
        for k in (0.0, 0.10):
            rig = Rig()
            self.addCleanup(rig.close)
            rig.reset()
            rig.ask("K %r" % k)
            rig.step()
            for unused in range(100):
                rig.step(dx=10)         # 1000 mm body-right = field +X at yaw 0
            results.append(rig.pose())
        off, on = results
        self.assertAlmostEqual(math.sqrt(off["pxx"]), 0.0, delta=2.0)
        self.assertAlmostEqual(math.sqrt(on["pxx"]), 100.0, delta=10.0)
        # Across-track growth is k_cross*distance on both runs, unchanged.
        self.assertAlmostEqual(math.sqrt(on["pyy"]), math.sqrt(off["pyy"]), delta=1e-3)
        self.assertAlmostEqual(math.sqrt(on["pyy"]), 30.0, delta=3.0)

    def test_diagonal_motion_sums_both_components(self):
        """700+700 mm of diagonal travel: along-track sigma grows by
        k_along*|dy_B| + k_strafe*|dx_B| = 14 + 70 = 84 mm along the motion
        direction, k_cross*distance = 29.7 mm across it. Small steps keep
        each wheel delta under the odometry counter-jump filter."""
        rig = Rig()
        self.addCleanup(rig.close)
        rig.reset()
        rig.ask("K 0.10")
        rig.step()
        for unused in range(100):
            rig.step(dx=7, dy=7)
        p = rig.pose()
        # grow() accumulates sigma linearly along a constant direction, so
        # the closed form is exact: Pxx = Pyy = 84^2/2 + 29.7^2/2
        # = 3969 -> sigma 63.0 mm.
        self.assertAlmostEqual(math.sqrt(p["pxx"]), 63.0, delta=3.0)
        self.assertAlmostEqual(math.sqrt(p["pyy"]), 63.0, delta=3.0)

    def test_pure_forward_bitwise_identical_with_and_without_k_strafe(self):
        poses = []
        for k in (0.0, 0.10):
            rig = Rig()
            self.addCleanup(rig.close)
            rig.reset()
            rig.ask("K %r" % k)
            rig.step()
            for unused in range(100):
                rig.step(dy=10)
            poses.append(rig.pose())
        self.assertEqual(poses[0], poses[1])

    def test_covariance_never_shrinks_while_moving(self):
        self.start(sigma_mm=5, sigma_rad=.02)
        last = self.rig.pose()
        for i in range(200):
            self.rig.step(dx=math.sin(i / 9) * 3, dy=3, dyaw=math.cos(i / 13) * .01)
            now = self.rig.pose()
            for key in ("pxx", "pyy", "ptt"):
                self.assertGreaterEqual(now[key], last[key] - 1e-6, key)
            last = now

    def test_stationary_freezes_pose_and_covariance_and_learns_the_bias(self):
        self.start(sigma_mm=10, sigma_rad=.05)
        for unused in range(50):
            self.rig.step(dy=4, gyro_bias=.004)
        self.assertFalse(self.rig.pose()["stationary"])
        for unused in range(25):
            self.rig.step(gyro=0.0, gyro_bias=.004)   # 250 ms at rest
        frozen = self.rig.pose()
        self.assertTrue(frozen["stationary"])
        for unused in range(600):
            self.rig.step(gyro=0.0, gyro_bias=.004)
        later = self.rig.pose()
        for key in ("x", "y", "yaw", "pxx", "pyy", "ptt"):
            self.assertEqual(later[key], frozen[key], key)
        self.assertAlmostEqual(later["bias"], .004, delta=.0002)
        self.assertEqual(self.rig.state(clearance=1000), OK)   # Valid at rest without any vision.
        yaw = later["yaw"]
        for unused in range(100):
            self.rig.step(dy=3, gyro=0.0, gyro_bias=.004)  # Driving straight with the learned bias removed.
        self.assertAlmostEqual(self.rig.pose()["yaw"], yaw, delta=.0005)

    def test_gyro_sample_that_breaks_stillness_is_integrated_not_learned(self):
        """A 1 rad/s IMU sample right after rest must integrate, never enter the bias."""
        self.start(sigma_mm=10, sigma_rad=.05)
        for unused in range(50):
            self.rig.step(dy=4, gyro_bias=.004)
        for unused in range(30):
            self.rig.step(gyro=0.0, gyro_bias=.004)   # stationary, bias still learning
        before = self.rig.pose()
        self.assertTrue(before["stationary"])
        self.rig.step(wheel=False, gyro=1.004)       # IMU only: breaks the steady window
        self.assertFalse(self.rig.pose()["stationary"])
        self.rig.step()                              # wheel sample consumes pending_yaw
        after = self.rig.pose()
        self.assertAlmostEqual(after["bias"], before["bias"], delta=1e-6)
        self.assertAlmostEqual(after["yaw"] - before["yaw"], 0.01, delta=0.002)

    def test_large_constant_bias_is_learned_then_turn_is_accurate(self):
        bias = math.radians(2)                        # above still_rate_rad_s: old code never rested
        self.start(sigma_mm=10, sigma_rad=.05)
        began = self.rig.ms
        for unused in range(300):                     # up to 3 s
            self.rig.step(gyro=0.0, gyro_bias=bias)
            if self.rig.pose()["stationary"]:
                break
        self.assertTrue(self.rig.pose()["stationary"])
        self.assertLessEqual(self.rig.ms - began, 3000)
        for unused in range(300):
            self.rig.step(gyro=0.0, gyro_bias=bias)
        learned = self.rig.pose()["bias"]
        self.assertAlmostEqual(learned, bias, delta=0.05 * bias)
        yaw_before = self.rig.pose()["yaw"]
        for unused in range(90):                      # 90 degrees at 1.75 rad/s, bias still on
            self.rig.step(dyaw=math.radians(1), gyro_bias=bias)
        turned = self.rig.pose()["yaw"] - yaw_before
        self.assertAlmostEqual(turned, math.pi / 2, delta=math.radians(0.2))

    def test_gyro_jitter_keeps_wheels_still_without_stationary_or_bias_drift(self):
        self.start()
        sign = 1.0
        for unused in range(100):                     # 1 s of +/-2 deg/s jitter at rest
            self.rig.step(gyro=sign * math.radians(2))
            sign = -sign
        pose = self.rig.pose()
        self.assertTrue(pose["wheels_still"])
        self.assertFalse(pose["stationary"])
        self.assertAlmostEqual(pose["bias"], 0.0, delta=math.radians(0.02))

    def test_wheels_still_survives_a_dead_gyro(self):
        self.start()
        for unused in range(20):
            self.rig.step(dy=3)
        for unused in range(40):                      # 400 ms wheel-only, past the 100 ms timeout
            self.rig.step(gyro=False)
        pose = self.rig.pose()
        self.assertTrue(pose["wheels_still"])
        self.assertTrue(pose["stationary"])
        self.assertEqual(self.rig.state(clearance=1000), LOST)

    def test_uncorrected_gyro_bias_turns_the_heading(self):
        self.start()
        for unused in range(100):
            self.rig.step(dy=3, gyro=0.0, gyro_bias=.02)   # 1 s moving with an unknown 0.02 rad/s bias
        self.assertAlmostEqual(self.rig.pose()["yaw"], .02, delta=.002)

    def test_wheel_slip_is_flagged_and_inflates_uncertainty(self):
        calm, slipping = Rig(), Rig()
        for rig in (calm, slipping):
            self.addCleanup(rig.close)
            rig.reset()
            rig.step()
        for unused in range(50):
            calm.step(dy=4)
            slipping.step(dy=4, dyaw=.03, gyro=0.0)   # Wheels claim a turn the gyro does not see.
        a, b = calm.pose(), slipping.pose()
        self.assertFalse(a["slip"])
        self.assertTrue(b["slip"])
        self.assertAlmostEqual(b["yaw"], 0.0, delta=1e-6)       # Heading follows the gyro.
        self.assertGreater(math.sqrt(b["pyy"]), 3.5 * math.sqrt(a["pyy"]))

    def test_reset_keeps_fresh_samples_and_reports_init_until_first_sample(self):
        """m1-5c: a reset must not turn fresh sensor channels into LOST ticks,
        and a reset without fresh samples reports INIT until they arrive."""
        self.start(sigma_mm=1, sigma_rad=0.01)
        for unused in range(5):
            self.rig.step(dy=2)
        self.assertEqual(self.rig.state(clearance=1000), OK)
        # Samples are fresh at reset time: state stays OK, never LOST.
        self.rig.reset(x=0.0, y=0.0, yaw=0.0, sigma_mm=1.0, sigma_rad=0.01)
        self.assertEqual(self.rig.state(clearance=1000), OK)
        # Age the samples past the 100 ms timeout, then reset: INIT until the
        # first post-reset sample of each channel.
        self.rig.ms += 500
        self.rig.reset(x=0.0, y=0.0, yaw=0.0, sigma_mm=1.0, sigma_rad=0.01)
        self.assertEqual(self.rig.state(clearance=1000), INIT)
        self.rig.ask("G %d 0" % self.rig.ms)          # gyro only: wheels still missing
        self.assertEqual(self.rig.state(clearance=1000), INIT)
        self.rig.step(dy=0)                            # wheel sample completes the pair
        self.assertEqual(self.rig.state(clearance=1000), OK)

    def test_imu_or_wheel_silence_is_lost(self):
        self.start()
        for unused in range(20):
            self.rig.step(dy=3)
        self.assertEqual(self.rig.state(clearance=1000), OK)
        for unused in range(10):
            self.rig.step(dy=3, gyro=False)          # 100 ms without IMU samples: still inside the limit
        self.assertEqual(self.rig.state(clearance=1000), OK)
        self.rig.step(dy=3, gyro=False)
        self.assertEqual(self.rig.state(clearance=1000), LOST)
        self.rig.step(dy=3)
        self.assertEqual(self.rig.state(clearance=1000), OK)
        for unused in range(11):
            self.rig.step(wheel=False)
        self.assertEqual(self.rig.state(clearance=1000), LOST)

    def test_state_compares_three_sigma_across_the_lane_with_the_clearance(self):
        self.start()
        for unused in range(100):
            self.rig.step(dy=10)                     # 1 m along +Y: about 30 mm across, 20 mm along
        across = math.sqrt(self.rig.pose()["pxx"])
        self.assertEqual(self.rig.state(normal=0.0, clearance=3 * across / .5 + 1), OK)
        self.assertEqual(self.rig.state(normal=0.0, clearance=3 * across / .5 - 1), DEGRADED)
        self.assertEqual(self.rig.state(normal=0.0, clearance=3 * across / .85 - 1), LOST)
        self.assertEqual(self.rig.state(normal=math.pi / 2, clearance=3 * across / .5 - 1), OK)  # along the lane

    def test_history_interpolates_and_refuses_times_outside_it(self):
        self.start()
        start_ms = self.rig.ms
        for unused in range(40):
            self.rig.step(dy=2)
        self.assertEqual(self.rig.at(self.rig.ms)[1], self.rig.pose()["y"])
        middle = self.rig.at(start_ms + 105)
        self.assertAlmostEqual(middle[1], 21.0, delta=.05)
        self.assertIsNone(self.rig.at(self.rig.ms + 1))
        for unused in range(40):
            self.rig.step(dy=2)
        self.assertIsNone(self.rig.at(start_ms))            # Older than the 64-entry history.
        self.assertIsNotNone(self.rig.at(self.rig.ms - 620))

    def test_odometry_discards_a_counter_jump_and_survives_wraparound(self):
        self.start()
        self.rig.step(dy=5)
        before = self.rig.pose()["y"]
        self.rig.total[0] += 50000                           # One driver reports a wild position.
        self.assertEqual(self.rig.step(dy=5), "0 1")
        self.assertAlmostEqual(self.rig.pose()["y"], before, delta=1e-6)
        self.assertEqual(self.rig.step(dy=5).split()[0], "1")
        self.assertAlmostEqual(self.rig.pose()["y"], before + 5, delta=.05)
        rig = Rig()
        self.addCleanup(rig.close)
        rig.reset()
        rig.ask("G 10 0")
        rig.ask("W 10 2147483600 -2147483600 2147483600 -2147483600")
        rig.ask("G 20 0")
        self.assertEqual(rig.ask("W 20 -2147483596 2147483596 -2147483596 2147483596").split()[0], "1")
        self.assertAlmostEqual(rig.pose()["y"], 100 * 2 * math.pi * RADIUS / PPR, delta=.01)


if __name__ == "__main__":
    unittest.main()
