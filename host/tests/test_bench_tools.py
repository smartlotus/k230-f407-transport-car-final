"""host/tools/zdt_probe.py + imu_probe.py over fake ports (motor model and a
synthetic IMU stream); no hardware."""
import unittest

from host.sim.kin import imu_client
from host.sim.kin.zdt_client import ZdtMotors
from host.tools import imu_probe, zdt_probe


class Clock:
    def __init__(self):
        self.now = 0.0

    def ms(self):
        return self.now


class MotorPort:
    """port-like object: writes go to the motor model's wire, reads return
    reply bytes whose wire time completed by the virtual clock."""

    def __init__(self, clock, **model_kw):
        self.clock = clock
        self.motors = ZdtMotors(now_us=0.0, **model_kw)
        self._rx = bytearray()
        self.sent = []

    def _tick(self):
        self.motors.advance(self.clock.now * 1000.0)
        self._rx += self.motors.poll(self.clock.now * 1000.0)

    @property
    def in_waiting(self):
        self._tick()
        return len(self._rx)

    def read(self, n):
        self._tick()
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out

    def write(self, data):
        self.sent.append(bytes(data))
        self.motors.feed(bytes(data), self.clock.now * 1000.0)

    def sleep(self, ms):
        self.clock.now += ms
        self._tick()

    def close(self):
        pass


class BytesPort:
    """A canned byte stream; every read returns the next chunk."""

    def __init__(self, data, chunk=33):
        self.data = data
        self.chunk = chunk
        self.pos = 0

    @property
    def in_waiting(self):
        return min(self.chunk, len(self.data) - self.pos)

    def read(self, n):
        out = self.data[self.pos:self.pos + n]
        self.pos += len(out)
        return out

    def close(self):
        pass


def imu_stream(gyro=(0.0, 0.0, 0.5), accel=(0.0, 0.0, 9.80665),
               roll=0.0, pitch=0.0, yaw=45.0, groups=4):
    out = bytearray()
    for _ in range(groups):
        out += imu_client.accel_frame(*accel)
        out += imu_client.gyro_frame(*gyro)
        out += imu_client.angle_frame(roll, pitch, yaw)
    return bytes(out)


class TestZdtScan(unittest.TestCase):
    def test_scan_answers_all_reads(self):
        clock = Clock()
        port = MotorPort(clock)
        lines = []
        answered = zdt_probe.scan(port, [1, 2], clock.ms, port.sleep,
                                  echo=lines.append)
        self.assertEqual(answered, [1, 2])
        text = "\n".join(lines)
        self.assertIn("firmware=5.7", text)
        self.assertIn("position counts=0", text)
        self.assertIn("flags", text)

    def test_scan_silent_address(self):
        clock = Clock()
        port = MotorPort(clock, silent_addr=2)
        lines = []
        answered = zdt_probe.scan(port, [1, 2], clock.ms, port.sleep,
                                  echo=lines.append)
        self.assertEqual(answered, [1])
        self.assertIn("(no answer)", "\n".join(lines))

    def test_unknown_reply_printed_raw(self):
        self.assertIn("hex=", zdt_probe.describe(1, b"\x01\x99\xaa\xbb"))
        self.assertIn("error", zdt_probe.describe(1, b"\x01\x00\xee\x6b"))


class TestZdtWatchJogDrive(unittest.TestCase):
    def test_watch_reports_difference(self):
        clock = Clock()
        port = MotorPort(clock)
        port.motors.set(0, 1, 0, 30.0)     # wheel 1 spins by hand
        lines = []
        delta = zdt_probe.watch(port, [1, 2], 0.5, clock.ms, port.sleep,
                                poll_ms=50, echo=lines.append)
        self.assertIn(1, delta)
        self.assertGreater(delta[1], 0)
        self.assertIn("address 1:", "\n".join(lines))

    def test_jog_moves_and_stops(self):
        clock = Clock()
        port = MotorPort(clock)
        lines = []
        delta = zdt_probe.jog(port, 1, 60.0, 0.5, clock.ms, port.sleep,
                              echo=lines.append)
        self.assertIsNotNone(delta)
        self.assertGreater(delta, 0)
        self.assertIn("forward", "\n".join(lines))
        self.assertEqual(port.motors.rpm(0), 0.0)     # stopped afterwards

    def test_jog_refusals(self):
        class A:
            i_am_present = False
            rpm = 30
            seconds = 1
        self.assertIn("refused", zdt_probe._need_present(A()))
        A.i_am_present = True; A.rpm = 200
        self.assertIn("120", zdt_probe._need_present(A()))
        A.rpm = 30; A.seconds = 30
        self.assertIn("seconds", zdt_probe._need_present(A()))
        A.seconds = 1
        self.assertIsNone(zdt_probe._need_present(A()))

    def test_drive_reports_stats(self):
        clock = Clock()
        port = MotorPort(clock)
        lines = []
        result = zdt_probe.drive(port, 30.0, 0.3, clock.ms, port.sleep,
                                 echo=lines.append)
        stats = result["stats"]
        self.assertGreater(stats["cycles"], 10)
        self.assertEqual(stats["overruns"], 0)
        self.assertGreater(stats["replies"], 0)
        self.assertIn("cycles=", "\n".join(lines))

    def test_jog_exception_still_stops(self):
        clock = Clock()
        port = MotorPort(clock)
        def flaky_sleep(ms):
            if ms >= 10:          # the motion loop sleeps 10 ms; exchange sleeps 1
                raise RuntimeError("boom")
            port.sleep(ms)
        with self.assertRaises(RuntimeError):
            zdt_probe.jog(port, 1, 60.0, 0.5, clock.ms, flaky_sleep)
        self.assertIn(zdt_probe.speed_frame(1, 0), port.sent)
        self.assertIn(zdt_probe.stop_frame(1), port.sent)

    def test_drive_exception_sends_stop_to_every_address(self):
        clock = Clock()
        port = MotorPort(clock)
        orig_read = port.read
        calls = [0]

        def flaky_read(n):
            calls[0] += 1
            if calls[0] == 30:
                raise RuntimeError("boom")
            return orig_read(n)
        port.read = flaky_read
        with self.assertRaises(RuntimeError):
            zdt_probe.drive(port, 30.0, 0.3, clock.ms, port.sleep)
        for a in (1, 2, 3, 4):
            self.assertIn(zdt_probe.speed_frame(a, 0), port.sent)
            self.assertIn(zdt_probe.stop_frame(a), port.sent)
        self.assertFalse(any(len(f) >= 3 and f[1] == 0xF3 for f in port.sent),
                         "probe must not send enable/disable frames")


class TestImuProbe(unittest.TestCase):
    def test_clean_stream(self):
        clock = Clock()
        port = BytesPort(imu_stream(groups=6))
        imu = imu_client.ImuClient()
        result = imu_probe.probe(port, imu, 0.05, clock.ms,
                                 lambda ms: setattr(clock, "now", clock.now + ms))
        s = result["stats"]
        self.assertEqual(s["groups"], 6)
        self.assertEqual(s["bad_checksum"], 0)
        summ = result["summary"]
        self.assertIsNotNone(summ)
        self.assertAlmostEqual(summ["accel_norm"][0], 9.80665, places=1)

    def test_noisy_stream_counts_checksums(self):
        clock = Clock()
        stream = imu_stream(groups=3)
        noisy = stream[:20] + b"\xde\xad" + stream[22:]
        port = BytesPort(noisy)
        imu = imu_client.ImuClient()
        stats = imu_probe.feed_stream(imu, port, clock.ms,
                                      lambda ms: setattr(clock, "now",
                                                         clock.now + ms), 0.05)
        self.assertGreaterEqual(stats["bad_checksum"], 1)

    def test_scan_baud_finds_valid(self):
        def open_port(baud):
            if baud == 115200:
                return BytesPort(imu_stream(groups=4))
            return BytesPort(bytes(range(40)))        # wrong baud = garbage
        clock = Clock()
        lines = []
        found = imu_probe.scan_baud(open_port, (9600, 115200), 0.05,
                                    imu_client.ImuClient, clock.ms,
                                    lambda ms: setattr(clock, "now",
                                                       clock.now + ms),
                                    echo=lines.append)
        self.assertEqual(found, [115200])
        self.assertIn("groups=4", "\n".join(lines))

    def test_turn_reports_yaw_axis(self):
        clock = Clock()

        class TimedPort(BytesPort):
            def read(self2, n):
                out = super().read(n)
                clock.now += len(out) * 0.5     # byte time on the wire
                return out
        # gyro z at +pi/2 rad/s streamed over ~1 s integrates ~90 deg
        port = TimedPort(imu_stream(gyro=(0.0, 0.0, 1.5708), groups=60), chunk=33)
        port.clock = clock
        imu = imu_client.ImuClient()
        lines = []
        deg = imu_probe.turn(port, imu, 1.5, clock.ms,
                             lambda ms: setattr(clock, "now", clock.now + ms),
                             echo=lines.append)
        self.assertEqual(max(range(3), key=lambda i: abs(deg[i])), 2)
        self.assertGreater(abs(deg[2]), 45.0)
        self.assertIn("yaw axis: 2", "\n".join(lines))


if __name__ == "__main__":
    unittest.main()
