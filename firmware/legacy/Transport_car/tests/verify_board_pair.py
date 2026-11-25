from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "K230" / "k230_transport_mvp"))
from k230.f407_bridge import BridgeConfig
from k230.main import run_loop
from k230.uart_adapter import UartAdapter
from ports.protocol import StreamParser, encode_ack, encode_control, encode_observation

TASK = "521+123+521+312"


def observation(frame_id, simulated=False, code=TASK):
    return dict(status="OK", kind="QR", camera_id="CSI2", frame_id=frame_id,
                timestamp_ms=100 + frame_id, target_id=None, coord_frame="NONE", stable=True,
                is_simulated=simulated, target_pose_valid=False, raw_payload=code)


class Controller:
    def __init__(self, executable):
        self.process = subprocess.Popen([str(executable)], stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def command(self, command):
        self.process.stdin.write(command.encode("ascii") + b"\n")
        self.process.stdin.flush()
        result = self.process.stdout.readline()
        assert result, command
        return result

    def tick(self, now):
        wire = self.command(f"T {now}")
        return b"" if wire == b"-\n" else wire

    def feed(self, wire, now):
        return self.command(f"R {now} {wire.hex()}")

    def close(self):
        self.process.stdin.close()
        assert self.process.wait(timeout=5) == 0
        self.process.stdout.close()


class SerialTransport:
    def __init__(self, controller, clock):
        self.controller = controller
        self.clock = clock
        self.incoming = controller.tick(clock[0])
        self.wires = bytearray()

    def read(self, size):
        data, self.incoming = self.incoming[:size], self.incoming[size:]
        return data

    def any(self):
        return len(self.incoming)

    def write(self, value):
        data = value[:17]
        self.wires.extend(data)
        self.controller.feed(data, self.clock[0])
        self.incoming += self.controller.tick(self.clock[0])
        return len(data)


class Camera:
    count = 0

    def start(self):
        pass

    def close(self):
        pass

    def camera_for_mode(self, mode):
        assert mode == "QR"
        return "CSI2"

    def get_frame(self, camera_id):
        self.count += 1
        return self.count


class Detector:
    def detect(self, mode, frame, **kwargs):
        assert mode == "QR"
        return observation(frame)


class BoardPairTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = TemporaryDirectory(prefix="transport-link-")
        cls.exe = Path(cls.temp.name) / "link_host"
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "Link"),
                        str(ROOT / "tests/link_host.c"), str(ROOT / "Link/vision_link.c"),
                        str(ROOT / "Link/protocol.c"), "-lm", "-o", str(cls.exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.link = Controller(self.exe)
        self.addCleanup(self.link.close)

    def test_bridge_runs_ping_mode_and_qr_without_a_motor_path(self):
        clock = [0]
        transport = SerialTransport(self.link, clock)
        config = BridgeConfig(2, 12, 13)  # Host-only test fixture.
        uart = UartAdapter(config.UART, transport, clock_ms=lambda: clock[0])

        def advance(ms):
            clock[0] += ms

        result = run_loop(Camera(), Detector(), uart, config, clock_ms=lambda: clock[0],
                          sleep_ms=advance, emit=lambda _: None, max_iterations=30)
        self.assertFalse(result['motors_enabled'])
        self.assertGreater(result['frames'], 0)
        state = self.link.command('D 0').decode().split()
        self.assertEqual(state[:3], ['1', '1', '1'])
        self.assertEqual(state[-1], TASK)
        acks = [f for f in StreamParser().feed(bytes(transport.wires), 100) if f['type'] == 'A']
        self.assertTrue(any(f['command_seq'] == 1 and f['status'] == 'PONG' for f in acks))
        self.assertTrue(any(f['command_seq'] == 2 and f['status'] == 'ACK' for f in acks))

    def test_reply_identity_duplicate_sim_and_link_loss(self):
        self.assertEqual(self.link.tick(0), encode_control(1, 'PING'))
        self.link.feed(encode_ack(1, 'PONG', command_seq=42), 5)
        self.assertEqual(self.link.tick(6), b'')
        self.link.feed(encode_ack(2, 'PONG', command_seq=1), 7)
        self.assertEqual(self.link.tick(8), encode_control(2, 'MODE', 'QR'))
        self.link.feed(encode_ack(3, 'ACK', command_seq=2), 9)
        self.link.feed(encode_observation(4, observation(10)), 10)
        self.link.feed(encode_observation(4, observation(11)), 15)
        self.link.feed(encode_observation(5, observation(10, code='123+123+123+123')), 25)
        self.assertTrue(self.link.command('D 0').decode().strip().endswith(TASK))
        self.assertEqual(self.link.tick(320), b'')
        self.assertEqual(self.link.command('D 0').decode().split()[2], '0')
        self.link.feed(encode_observation(6, observation(11, simulated=True)), 321)
        self.assertEqual(self.link.command('D 0').decode().split()[2], '0')
        self.link.command('L 322')
        self.assertEqual(self.link.command('D 0').decode().split()[:3], ['0', '0', '0'])
        self.assertEqual(self.link.tick(1008), encode_control(3, 'PING'))

    def test_bridge_rejects_missing_uart_routing(self):
        with self.assertRaises(ValueError):
            BridgeConfig(2, None, None)

    def test_vision_profile_keeps_the_verified_uart_configuration(self):
        config = BridgeConfig(2, 12, 13, {"TOP_CONFIG": {"BUFFER": {"reference": (320, 180)}}})
        self.assertEqual(config.DEFAULT_MODE, "IDLE")
        self.assertEqual(config.UART["tx_pin"], 12)
        self.assertEqual(config.TOP_CONFIG["BUFFER"]["reference"], (320, 180))
        with self.assertRaises(ValueError):
            BridgeConfig(2, 12, 13, {"UART": {"tx_pin": 99}})

    def test_new_mode_requires_its_ack_and_a_matching_target_and_station(self):
        self.assertEqual(self.link.tick(0), encode_control(1, 'PING'))
        self.link.feed(encode_ack(1, 'PONG', command_seq=1), 1)
        self.assertEqual(self.link.tick(2), encode_control(2, 'MODE', 'QR'))
        self.assertEqual(self.link.command('M 2 2 4'), b'invalid\n')
        self.assertEqual(self.link.command('M 2 2 3'), b'ok\n')  # Ring 3 at PROCESS.
        self.assertEqual(self.link.tick(3), encode_control(3, 'MODE', 'RING', 3, 'PROCESS'))
        self.link.feed(encode_ack(2, 'ACK', command_seq=2), 4)
        self.assertEqual(self.link.command('D 0').decode().split()[1], '0')
        self.link.feed(encode_ack(3, 'ACK', command_seq=3), 5)
        ring = observation(1)
        ring.update(kind='RING', target_id=3, station='BUFFER', coord_frame='IMAGE_PX', u_px=115, v_px=87,
                    raw_payload=None)
        self.link.feed(encode_observation(4, ring), 6)
        self.assertEqual(self.link.command('D 0').decode().split()[2], '0')
        ring.update(station='PROCESS', frame_id=2)
        self.link.feed(encode_observation(5, ring), 7)
        state = self.link.command('D 0').decode().split()
        self.assertEqual(state[:3], ['1', '1', '1'])
        self.assertEqual(state[-2:], ['1', '-'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
