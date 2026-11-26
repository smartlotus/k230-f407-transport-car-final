"""firmware/core/drivers/zdt_bus.c driven against the C motor model
(firmware/host/zdt_sim.c) through host/sim/kin/zdt_client.py."""
import ctypes
import unittest

from host.sim.kin.zdt_client import BYTE_US, BusRig, library


def encode_speed(address, rpm, accel=0, sync=False):
    lib = library()
    if not getattr(lib, "_enc_ready", False):
        lib.Zdt_EncodeSpeed.argtypes = [ctypes.c_uint8, ctypes.c_float,
                                        ctypes.c_uint8, ctypes.c_int,
                                        ctypes.POINTER(ctypes.c_uint8),
                                        ctypes.c_size_t]
        lib.Zdt_EncodeSpeed.restype = ctypes.c_size_t
        lib._enc_ready = True
    out = ctypes.create_string_buffer(16)
    n = lib.Zdt_EncodeSpeed(address, rpm, accel, 1 if sync else 0,
                            ctypes.cast(out, ctypes.POINTER(ctypes.c_uint8)), 16)
    return out.raw[:n]


def speed_frame(addr, dir_, rpm, acc=0, sync=1):
    return bytes([addr, 0xF6, dir_, rpm >> 8, rpm & 0xFF, acc, sync, 0x6B])


def pos_request(addr):
    return bytes([addr, 0x36, 0x6B])


TRIGGER = bytes([0x00, 0xFF, 0x66, 0x6B])


class TestGoldenBytes(unittest.TestCase):
    """Speed frames must equal Zdt_EncodeSpeed output and the legacy layout."""

    def test_speed_frames_match_codec(self):
        rig = BusRig(driver_kw={"sync": 0})
        rig.driver.set_rpm([10.4, -10.6, -3000.9, 0.0])
        frames = [f for _ms, f in rig.run(8) if f[1] == 0xF6]
        self.assertEqual(len(frames), 4)
        target = [10.4, -10.6, -3000.9, 0.0]
        for i, (frame, rpm) in enumerate(zip(frames, target)):
            self.assertEqual(frame, encode_speed(i + 1, rpm, 0, False), frame.hex())
        # the legacy layout, byte for byte: dir 1 for product >= 0, magnitude rounded
        self.assertEqual(frames[0], speed_frame(1, 1, 10, 0, 0))
        self.assertEqual(frames[1], speed_frame(2, 0, 11, 0, 0))
        self.assertEqual(frames[2], speed_frame(3, 0, 3000, 0, 0))
        self.assertEqual(frames[3], speed_frame(4, 1, 0, 0, 0))


class TestCycleOrder(unittest.TestCase):
    def test_frame_order_and_bus_time(self):
        rig = BusRig()
        rig.driver.set_rpm([60.0] * 4)
        frames = rig.run(20)
        wire = [f for _ms, f in frames]
        expect = [speed_frame(1, 1, 60), speed_frame(2, 1, 60),
                  speed_frame(3, 1, 60), speed_frame(4, 1, 60), TRIGGER,
                  pos_request(1), pos_request(2), pos_request(3), pos_request(4)]
        self.assertEqual(wire[:9], expect)
        sent_ms = [ms for ms, _f in frames]
        self.assertEqual(len(sent_ms), len(set(sent_ms)))   # <= 1 frame per call
        # bus occupancy: requests 8+8+8+8+4+3*4=48 B, replies 8*4=32 B -> <10 ms
        tx = sum(len(f) for f in wire[:9])
        self.assertLess((tx + 32) * BYTE_US, 10000.0)
        stats = rig.driver.stats()
        self.assertEqual(stats["overruns"], 0)
        self.assertEqual(stats["timeouts"], 0)
        self.assertGreaterEqual(stats["cycles"], 2)


class TestAck(unittest.TestCase):
    def test_ack_waits_for_replies(self):
        rig = BusRig(driver_kw={"ack": 1}, model_kw={"ack_writes": 1})
        rig.driver.set_rpm([60.0] * 4)
        frames = rig.run(30)
        stats = rig.driver.stats()
        self.assertEqual(stats["timeouts"], 0)
        self.assertGreaterEqual(stats["replies"], 8)   # 4 write acks + 4 reads per round
        sends = [ms for ms, f in frames if f[1] == 0xF6]
        self.assertTrue(all(b - a >= 2 for a, b in zip(sends, sends[1:])), sends)

    def test_ack_unanswered_times_out_but_reads_run(self):
        rig = BusRig(driver_kw={"ack": 1}, model_kw={"ack_writes": 0})
        rig.driver.set_rpm([60.0] * 4)
        rig.run(60)
        stats = rig.driver.stats()
        self.assertGreaterEqual(stats["timeouts"], 4)
        self.assertGreater(stats["replies"], 0)        # position reads still answered
        self.assertIsNotNone(rig.driver.read())


class TestFeedback(unittest.TestCase):
    def test_read_semantics(self):
        rig = BusRig()
        self.assertIsNone(rig.driver.read())           # before any complete set
        rig.driver.set_rpm([0.0] * 4)
        rig.run(12)
        first = rig.driver.read()
        self.assertIsNotNone(first)
        self.assertIsNone(rig.driver.read())           # each set delivered once
        rig.motors.set(0, 1, 12345, 0.0)
        rig.motors.set(1, 1, -777, 0.0)
        rig.run(10)
        second = rig.driver.read()
        self.assertIsNotNone(second)
        self.assertEqual(second["pulses"][0], 12345)
        self.assertEqual(second["pulses"][1], -777)        # motor frame, no sign table
        self.assertGreater(second["ms"], first["ms"])
        self.assertEqual(rig.driver.stats()["last_set_ms"], second["ms"])

    def test_stale_feedback_not_delivered(self):
        rig = BusRig()
        rig.driver.set_rpm([0.0] * 4)
        rig.run(12)
        for i in range(1, 150):            # bus silent: Step advances the clock, no rx
            rig.driver.step(rig.now + i, b"")
        self.assertIsNone(rig.driver.read())

    def test_silent_address_drops_feedback(self):
        rig = BusRig(model_kw={"silent_addr": 3})
        rig.driver.set_rpm([0.0] * 4)
        rig.run(40)
        stats = rig.driver.stats()
        self.assertGreater(stats["cycles"], 0)         # rounds still complete
        self.assertGreater(stats["timeouts"], 0)       # wheel 3 read times out
        self.assertIsNone(rig.driver.read())           # the set is never complete
        rig2 = BusRig()
        rig2.driver.set_rpm([0.0] * 4)
        rig2.run(12)
        self.assertIsNotNone(rig2.driver.read())


class TestGarbage(unittest.TestCase):
    def test_wrong_tail_reply_is_stray_not_accepted(self):
        rig = BusRig()
        rig.driver.set_rpm([0.0] * 4)
        before = rig.driver.stats()["stray"]
        for _ in range(40):
            frame = rig.step()
            if frame and len(frame) == 3 and frame[1] == 0x36:
                # a position report with a corrupt tail byte must be counted stray
                rig.rx_pending += bytes([frame[0], 0x36, 0, 0, 0, 0, 0, 0x00])
        stats = rig.driver.stats()
        self.assertGreaterEqual(stats["stray"] - before, 8)

    def test_wrong_tail_ack_is_stray_not_accepted(self):
        rig = BusRig(driver_kw={"ack": 1}, model_kw={"ack_writes": 0})
        rig.driver.set_rpm([60.0] * 4)
        for _ in range(20):
            frame = rig.step()
            if frame and frame[1] == 0xF6:
                before = rig.driver.stats()
                # a write ACK with a corrupt tail must not satisfy the wait:
                # nothing real answers, so replies must not grow and the write
                # must still time out
                rig.rx_pending += bytes([frame[0], 0xF6, 0x02, 0x00])
                for _ in range(2):
                    rig.step()
                after = rig.driver.stats()
                self.assertEqual(after["replies"] - before["replies"], 0)
                self.assertGreaterEqual(after["stray"] - before["stray"], 4)
                rig.step()
                self.assertGreater(rig.driver.stats()["timeouts"], before["timeouts"])
                return
        self.fail("no speed frame seen")

    def test_garbage_and_wrong_address_counted_never_hang(self):
        rig = BusRig()
        rig.driver.set_rpm([0.0] * 4)
        rig.step()
        rig.rx_pending += bytes([0x09, 0x36, 0x00, 0x00, 0x6B, 0x77])
        for _ in range(50):
            rig.step()
        stats = rig.driver.stats()
        self.assertGreater(stats["stray"], 0)
        self.assertGreater(stats["cycles"], 0)

    def test_random_bytes_1e5_steps(self):
        import random
        rng = random.Random(7)
        rig = BusRig()
        rig.driver.set_rpm([0.0] * 4)
        frames = 0
        for _ in range(100000):
            rig.rx_pending += bytes(rng.getrandbits(8)
                                    for _ in range(rng.randrange(3)))
            if rig.step():
                frames += 1
        self.assertGreater(rig.driver.stats()["cycles"], 9000)
        self.assertGreater(frames, 9000)


class TestMoveRel(unittest.TestCase):
    def _skip_leading_reads(self, frames):
        i = 0
        while i < len(frames) and frames[i][1][1] == 0x36:
            i += 1
        return frames[i:]

    def test_move_frames_and_done(self):
        rig = BusRig()
        rig.driver.set_rpm([0.0] * 4)
        rig.run(15)                                    # positions known
        self.assertTrue(rig.driver.move_rel([65536, -65536, 32768, 0], 7))
        frames = self._skip_leading_reads(rig.run(60))
        kinds = [f[1] for _ms, f in frames]
        self.assertNotIn(0xF6, kinds)                  # no speed frames during the move
        self.assertEqual(kinds[:5], [0xFD, 0xFD, 0xFD, 0xFD, 0xFF])
        deadline = rig.now + 5000
        sample = None
        while rig.now < deadline:
            rig.step()
            sample = rig.driver.read()
            if sample and sample["move_done"]:
                break
        self.assertTrue(sample and sample["move_done"])
        self.assertEqual(sample["move_id"], 7)

    def test_same_id_noop_new_id_replaces_setrpm_aborts(self):
        rig = BusRig()
        rig.driver.set_rpm([0.0] * 4)
        rig.run(15)
        self.assertTrue(rig.driver.move_rel([100] * 4, 7))
        self.assertTrue(rig.driver.move_rel([200] * 4, 7))   # same id: no-op
        self.assertTrue(rig.driver.move_rel([300] * 4, 9))   # new id replaces
        rig.driver.set_rpm([5.0] * 4)                        # aborts at once
        kinds = [f[1] for _ms, f in rig.run(30)]
        self.assertIn(0xF6, kinds)                           # speed frames resume


class TestEnable(unittest.TestCase):
    def test_disable_sends_zero_then_off(self):
        rig = BusRig()
        rig.driver.set_rpm([60.0] * 4)
        rig.run(15)
        rig.driver.enable(False)
        frames = rig.run(60)
        kinds = [f[1] for _ms, f in frames]
        speeds = [f for _ms, f in frames if f[1] == 0xF6]
        self.assertTrue(all(f[3] == 0 and f[4] == 0 for f in speeds), speeds)
        offs = [f for _ms, f in frames if f[1] == 0xF3]
        self.assertEqual(len(offs), 4)
        self.assertTrue(all(f[2] == 0xAB and f[3] == 0 for f in offs), offs)
        after_off = kinds[kinds.index(0xF3):]
        self.assertNotIn(0xF6, after_off)
        self.assertEqual(set(after_off) - {0x36, 0xF3, 0xFF}, set())
        for i in range(4):
            self.assertEqual(rig.motors.rpm(i), 0.0)

    def test_nothing_but_reads_before_first_setrpm(self):
        rig = BusRig()
        frames = rig.run(30)
        self.assertEqual({f[1] for _ms, f in frames}, {0x36})


class TestClosedLoop(unittest.TestCase):
    def test_60rpm_2s(self):
        rig = BusRig()
        rig.driver.set_rpm([60.0] * 4)
        rig.run(15)
        a = rig.driver.read()
        rig.run(2000)
        b = rig.driver.read()
        dt = b["ms"] - a["ms"]
        for i in range(4):
            delta = b["pulses"][i] - a["pulses"][i]
            expect = 60.0 * 65536 / 60000 * dt
            self.assertAlmostEqual(delta, expect, delta=abs(dt) + 2,
                                   msg="wheel %d: %d vs %d" % (i, delta, expect))
        self.assertEqual(rig.driver.stats()["overruns"], 0)


class TestClockWrap(unittest.TestCase):
    def test_wrap_safe(self):
        rig = BusRig(now_ms=0xFFFFF000)
        rig.driver.set_rpm([60.0] * 4)
        rig.run(60)
        self.assertIsNotNone(rig.driver.read())
        self.assertGreater(rig.driver.stats()["cycles"], 3)

    def test_sample_set_straddling_the_wrap(self):
        rig = BusRig(now_ms=0xFFFFFFF0)
        rig.driver.set_rpm([0.0] * 4)
        rig.run(30)
        rig.motors.set(0, 1, 111, 0.0)
        rig.motors.set(1, 1, 222, 0.0)
        rig.motors.set(2, 1, 333, 0.0)
        rig.motors.set(3, 1, 444, 0.0)
        rig.run(10)
        s = rig.driver.read()
        self.assertIsNotNone(s)
        # the newest position was received just after the wrap: ms must be the
        # small post-wrap value, not a pre-wrap 0xFFFF... remnant
        self.assertLess(s["ms"], 0x1000)
        self.assertEqual(s["pulses"], [111, 222, 333, 444])


if __name__ == "__main__":
    unittest.main()
