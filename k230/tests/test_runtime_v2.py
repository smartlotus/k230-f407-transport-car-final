"""Protocol v2 behaviour of the K230 runtime: HELLO, DRIVE features, status display, sequence wrap."""
import unittest

from app.link.protocol import StreamParser, encode_control, encode_fields, encode_status
from app.link.uart_adapter import UartAdapter
from app.link.uart_adapter_optimized import UartAdapter as RingUartAdapter
from app.runtime import run_loop

UART = dict(enabled=True, pins_verified=True, uart_id=2, tx_pin=11, rx_pin=12, max_write_bytes=256)


class Wire:
    def __init__(self, script=()):
        self.script = list(script)  # bytes delivered on successive polls
        self.incoming = b""
        self.output = bytearray()
        self.accept = True

    def any(self):
        if not self.incoming and self.script:
            self.incoming = self.script.pop(0)
        return len(self.incoming)

    def read(self, count):
        data, self.incoming = self.incoming[:count], self.incoming[count:]
        return data

    def write(self, data):
        if not self.accept:
            return 0
        self.output.extend(data)
        return len(data)

    def deinit(self):
        pass


class Camera:
    close_errors = []

    def __init__(self, clock, capture_ms=0):
        self.clock, self.capture_ms, self.frame = clock, capture_ms, 0

    def start(self):
        pass

    def camera_for_mode(self, mode):
        return 2

    def get_frame(self, camera_id):
        self.frame += 1
        return {"camera_id": camera_id, "frame_id": self.frame, "timestamp_ms": self.clock() - self.capture_ms}

    def close(self):
        pass


class Features:
    camera_id = "ARM"

    def __init__(self, rows):
        self.rows = list(rows)
        self.started = self.closed = False

    def start(self):
        self.started = True

    def observe(self, frame):
        return self.rows.pop(0) if self.rows else ((), ())

    def close(self):
        self.closed = True


class Vision:
    def detect(self, mode, frame, target_id=None, station=None):
        return {"status": "NOT_FOUND", "kind": mode, "camera_id": frame["camera_id"], "frame_id": frame["frame_id"],
                "timestamp_ms": frame["timestamp_ms"], "target_id": target_id, "coord_frame": "NONE",
                "stable": False, "is_simulated": False, "station": station}


def run(script, features=None, config=None, limit=12, step_ms=40, capture_ms=0, display=None, adapter=UartAdapter):
    now = [1000]

    def clock():
        return now[0]

    def sleep(ms):
        now[0] += step_ms
    wire = Wire(script)
    uart = adapter(dict(UART), transport=wire, clock_ms=clock)
    settings = {"DEFAULT_MODE": "IDLE"}
    settings.update(config or {})
    report = run_loop(Camera(clock, capture_ms), Vision(), uart, settings, clock_ms=clock, sleep_ms=sleep,
                      emit=lambda event: None, max_iterations=limit, features=features, display=display)
    return StreamParser().feed(bytes(wire.output), now[0]), report


class RuntimeV2Tests(unittest.TestCase):
    def acks(self, frames):
        return [(f["command_seq"], f["status"], f["reason"]) for f in frames if f["type"] == "A" and f["command_seq"]]

    def test_hello_checks_protocol_version_and_configuration(self):
        hello = encode_fields(("C", 1, "HELLO", 2, "a1b2c3d4", None))
        frames, _ = run([hello], config={"CONFIG_ID": "a1b2c3d4"})
        self.assertEqual(self.acks(frames), [(1, "ACK", "HELLO_OK")])
        frames, _ = run([hello], config={"CONFIG_ID": "ffffffff"})
        self.assertEqual(self.acks(frames), [(1, "ERROR", "CONFIG_MISMATCH")])
        frames, _ = run([encode_fields(("C", 1, "HELLO", 3, "a1b2c3d4", None))], config={"CONFIG_ID": "a1b2c3d4"})
        self.assertEqual(self.acks(frames), [(1, "ERROR", "PROTO_MISMATCH")])
        frames, _ = run([hello])  # No generated configuration installed: bench use.
        self.assertEqual(self.acks(frames), [(1, "ACK", "HELLO_OK")])

    def test_drive_sends_features_and_a_periodic_empty_frame(self):
        point = (0, 3184, 1502, 91)
        edge = (0, 200, 1710, 6100, 1695, 83)
        rows = [((point,), ()), ((), ()), ((point,), (edge,))] + [((), ())] * 20
        features = Features(rows)
        frames, report = run([encode_control(1, "MODE", "DRIVE")], features=features, limit=24, step_ms=40)
        self.assertEqual(self.acks(frames), [(1, "ACK", "MODE_SET")])
        sent = [f for f in frames if f["type"] == "K"]
        self.assertEqual([(f["points"], f["edges"]) for f in sent[:2]], [([point], []), ([point], [edge])])
        self.assertEqual([f["frame_id"] for f in sent[:2]], [1, 3])
        empties = sent[2:]
        self.assertGreaterEqual(len(empties), 1)
        self.assertTrue(all(not f["points"] and not f["edges"] for f in empties))
        ids = [f["frame_id"] for f in sent]
        gaps = [(b - a) * 40 for a, b in zip(ids[1:], ids[2:])]
        self.assertTrue(all(500 <= gap <= 540 for gap in gaps), gaps)
        self.assertEqual(report["feature_frames"], len(sent))
        self.assertTrue(features.started and features.closed)
        self.assertFalse([f for f in frames if f["type"] == "V"])

    def test_drive_is_refused_without_a_feature_service_and_stale_frames_are_dropped(self):
        frames, _ = run([encode_control(1, "MODE", "DRIVE")])
        self.assertEqual(self.acks(frames), [(1, "ERROR", "UNSUPPORTED_MODE")])
        point = (2, 10, 10, 50)
        frames, report = run([encode_control(1, "MODE", "DRIVE")], features=Features([((point,), ())] * 12),
                             capture_ms=251)
        self.assertEqual(report["feature_frames"], 0)
        frames, report = run([encode_control(1, "MODE", "DRIVE")], features=Features([((point,), ())] * 12),
                             capture_ms=250, limit=3)
        self.assertEqual([f["age_ms"] for f in frames if f["type"] == "K"], [250, 250, 250])

    def test_task_modes_name_the_camera_by_role(self):
        script = [encode_control(1, "MODE", "QR"), b"", encode_control(2, "MODE", "RING", 2, "PROCESS")]
        frames, _ = run(script, limit=5)
        seen = [(f["kind"], f["camera_id"]) for f in frames if f["type"] == "V"]
        self.assertEqual(seen[0], ("QR", "QR"))
        self.assertEqual(seen[-1], ("RING", "ARM"))

    def test_status_frames_reach_the_display_once_each(self):
        shown = []
        script = [encode_status(1, 3, "READY", 2, None, 0, 0, 0), b"",
                  encode_status(2, 3, "RUN", 2, "156+123+516+231", 4, 3, 412)]
        run(script, display=shown.append, limit=6)
        self.assertEqual([(s["state"], s["task"], s["picks"], s["places"]) for s in shown],
                         [("READY", None, 0, 0), ("RUN", "156+123+516+231", 4, 3)])

    def test_display_failure_does_not_stop_the_service(self):
        def broken(status):
            raise ValueError("no screen")
        frames, report = run([encode_status(1, 3, "READY", 1, None, 0, 0, 0), encode_control(2, "PING")],
                             display=broken, limit=4)
        self.assertEqual(self.acks(frames), [(2, "PONG", "OBSERVATION_ONLY")])

    def test_transmit_sequence_wraps_and_features_never_queue_behind_unsent_bytes(self):
        for adapter in (UartAdapter, RingUartAdapter):
            with self.subTest(adapter=adapter.__module__):
                wire = Wire()
                uart = adapter(dict(UART), transport=wire, clock_ms=lambda: 0)
                uart.tx_seq = 65535
                self.assertTrue(uart.send_ack(7, "ACK"))
                self.assertTrue(uart.send_features(1, 10, [(0, 1, 2, 3)]))
                self.assertEqual([f["seq"] for f in StreamParser().feed(bytes(wire.output))], [65535, 0])
                wire.accept = False
                self.assertTrue(uart.send_ack(8, "ACK"))
                self.assertFalse(uart.send_features(2, 10, [(0, 1, 2, 3)]))
                self.assertFalse(uart.send_features(3, 10, [(9, 1, 2, 3)]))


if __name__ == "__main__":
    unittest.main()
