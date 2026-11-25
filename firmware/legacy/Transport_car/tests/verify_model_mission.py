"""CPU replay of the CanMV service and the production F407 mission and radar code."""

import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest

from verify_board_pair import (ROOT, BridgeConfig, Controller, SerialTransport,
                               UartAdapter, observation, run_loop)
from core.task_parser import parse_task
from k230.field_pose import estimate_pose
from ports.protocol import StreamParser


TASK = "521+231+125+312"
DONE, FAULT = 5, 6


class ModelCamera:
    def __init__(self):
        self.frame = 0

    def start(self):
        pass

    def close(self):
        pass

    def camera_for_mode(self, mode):
        return "CSI2" if mode == "QR" else "CSI1"

    def get_frame(self, camera_id):
        self.frame += 1
        return self.frame, camera_id


class FloorObservations:
    camera_id = 0
    profile_id = 36
    anchors = {(dx, dy): (16 * dx + dy, 180 * dx, 180 * dy)
               for dx in range(16) for dy in range(16)}

    def __init__(self, fault):
        self.fault = fault

    def observe(self, frame):
        if self.fault == "fusion-drop" and frame["timestamp_ms"] >= 2000:
            return None
        x, y, yaw = frame["truth"]
        # Simulate pixel observations of four fixed, surveyed landmarks near the chassis.
        bx, by = max(0, round(x / 180)), max(0, round(y / 180))
        visible = [self.anchors[(min(bx, 14) + dx, min(by, 14) + dy)]
                   for dx, dy in ((0, 0), (0, 1), (1, 0), (1, 1))]
        landmarks = {i: (mx, my) for i, mx, my in visible}
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        pixels = [(i, 320 + (c * (mx - x) + s * (my - y)), 240 + (-s * (mx - x) + c * (my - y)))
                  for i, (mx, my) in landmarks.items()]
        return estimate_pose(pixels, landmarks, (1, 0, -320, 0, 1, -240, 0, 0, 1))


class FloorCamera(ModelCamera):
    def __init__(self, controller, clock):
        super().__init__()
        self.controller, self.clock = controller, clock

    def get_frame(self, camera_id):
        view = super().get_frame(camera_id)
        if camera_id != FloorObservations.camera_id:
            return view
        now = self.clock[0]
        x, y, yaw, _ = map(float, self.controller.command("P 0").split())
        return {"frame_id": self.frame, "timestamp_ms": now - 13, "truth": (x, y, yaw)}


class ModelDetector:
    def __init__(self, fault):
        self.fault = fault
        self.requested = set()

    def detect(self, mode, frame, target_id, station):
        frame_id, camera_id = frame
        self.requested.add((mode, station))
        packet = observation(frame_id, code=TASK)
        packet["camera_id"] = camera_id
        if mode != "QR":
            packet.update(kind=mode, station=station, target_id=target_id,
                          coord_frame="IMAGE_PX", u_px=320.0, v_px=180.0, raw_payload=None)
            # A synthetic fault packet must be rejected by the production F407 parser.
            if self.fault == "wrong-vision":
                packet["target_id"] = 1 if target_id != 1 else 2
            if self.fault == "simulated-vision":
                packet["is_simulated"] = True
        return packet


class ModelTransport(SerialTransport):
    def write(self, value):
        # Fragment each write while keeping up with the virtual 25 ms camera interval.
        data = value[:103]
        self.wires.extend(data)
        self.controller.feed(data, self.clock[0])
        self.incoming += self.controller.tick(self.clock[0])
        return len(data)


class Terminal(Exception):
    pass


class ModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = TemporaryDirectory(prefix="transport-mission-")
        cls.executable = Path(cls.temp.name) / "mission_host"
        application = ROOT / "Application"
        link = ROOT / "Link"
        files = [ROOT / "tests/mission_host.c"]
        files.extend(application / "src" / (name + ".c") for name in
                     ("path_plan", "Navigation", "Radar", "Gripper", "TransportMission", "PoseFusion"))
        files.extend(link / name for name in ("vision_link.c", "protocol.c"))
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(application / "inc"), "-I", str(link),
                        *map(str, files), "-lm", "-o", str(cls.executable)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def mission(self, fault=""):
        class MissionController(Controller):
            def __init__(self, executable):
                self.process = subprocess.Popen([str(executable), fault], stdin=subprocess.PIPE,
                                                stdout=subprocess.PIPE)

        ctl = MissionController(self.executable)
        self.addCleanup(ctl.close)
        clock = [0]
        transport = ModelTransport(ctl, clock)
        config = BridgeConfig(2, 12, 13, {"WIDTH": 640, "HEIGHT": 360})
        config.LOOP_YIELD_MS = 25
        uart = UartAdapter(config.UART, transport, clock_ms=lambda: clock[0])
        detector = ModelDetector(fault)
        result = ()
        fusion = fault.startswith("fusion")
        camera = FloorCamera(ctl, clock) if fusion else ModelCamera()
        localizer = FloorObservations(fault) if fusion else None

        def advance(_):
            nonlocal result
            clock[0] += 25
            result = tuple(map(int, ctl.command(f"S {clock[0]}").split()))
            if result[0] in (DONE, FAULT):
                raise Terminal
            transport.incoming += ctl.tick(clock[0])

        with self.assertRaises(Terminal):
            run_loop(camera, detector, uart, config, localizer=localizer, clock_ms=lambda: clock[0],
                     sleep_ms=advance, emit=lambda _: None, max_iterations=12000)

        return result, detector.requested, bytes(transport.wires), clock[0]

    def test_radar_startup_crc_zone_grid_detour_and_disconnect(self):
        subprocess.run([str(self.executable), "radar"], check=True)

    def test_two_batches_three_slots_and_return(self):
        result, modes, serial, ms = self.mission()
        expected = parse_task(TASK).color_to_buffer_slot
        colors = tuple(sorted(expected, key=expected.get))
        self.assertEqual(result[0], DONE)
        self.assertEqual(result[3:8], (7, 48, 0, 24, 24))
        self.assertGreater(result[8], 20)
        self.assertEqual(result[9:12], (0, 0, 0))
        self.assertEqual(result[12:15], colors)
        self.assertEqual(result[15:18], (2, 2, 2))
        self.assertEqual(modes, {("QR", None), ("COLOR", "RAW"), ("COLOR", "PROCESS"),
                                 ("RING", "PROCESS"), ("RING", "BUFFER"), ("TOP", "BUFFER")})
        frames = StreamParser().feed(serial, ms)
        self.assertTrue(any(f["type"] == "A" and f["status"] == "PONG" for f in frames))
        self.assertTrue(any(f["type"] == "V" and f["kind"] == "TOP" for f in frames))
        print(f"MODEL reached parking after {result[8]} waypoints, "
              f"{result[6]} picks and {result[7]} confirmed releases in {ms} virtual ms")

    def test_vision_imu_mission_returns_and_blackout_stops(self):
        result, _, serial, ms = self.mission("fusion")
        self.assertEqual(result[0], DONE, result)
        self.assertEqual(result[3:8], (7, 48, 0, 24, 24))
        self.assertEqual(result[9:12], (0, 0, 0))
        self.assertEqual(result[15:18], (2, 2, 2))
        packets = StreamParser().feed(serial, 0)
        self.assertGreater(sum(frame["type"] == "L" for frame in packets), 100)
        print(f"VISION/IMU reached parking after {result[8]} waypoints, "
              f"{result[6]} picks and {result[7]} releases in {ms} virtual ms")
        result, _, _, _ = self.mission("fusion-drop")
        self.assertEqual(result[:2], (FAULT, 1))
        self.assertEqual(result[6:8], (0, 0))

    def test_faults_stop_without_advancing_inventory(self):
        scenarios = {
            "wrong-vision": (2, 0, 0, 0, 0),
            "simulated-vision": (2, 0, 0, 0, 0),
            "stalled": (2, 0, 0, 0, 0),
            "stale-projection": (2, 0, 0, 0, 0),
            "misaligned": (3, 1, 0, 0, 0),
            "stale-feedback": (3, 2, 0, 0, 0),
            "limit": (3, 2, 0, 0, 0),
            "no-contact": (3, 4, 0, 0, 0),
            "slip": (3, 5, 1, 0, 0),
            "no-placement": (3, 1, 1, 1, 1),
            "link-loss": (0, 2, 1, 1, 0),
        }
        for fault, expected in scenarios.items():
            with self.subTest(fault=fault):
                result, _, _, _ = self.mission(fault)
                self.assertEqual(result[0], FAULT)
                self.assertEqual(result[1:3] + result[5:8], expected)
                self.assertEqual(result[9:18], (0,) * 9)


if __name__ == "__main__":
    unittest.main(verbosity=2)
