"""The K230 runtime and the F407 link core (C) talking protocol v2 over a byte pipe."""
import unittest

from app.link.protocol import StreamParser
from app.link.uart_adapter_optimized import UartAdapter
from app.runtime import run_loop
from tools.linkrig import LinkHost

POINTS = ((0, 3184, 1502, 91), (2, 4120, 640, 77))
TASK = "156+123+516+231"


class Pipe:
    """UART between the boards; every byte the K230 writes reaches the C link at the current time."""
    def __init__(self, link, clock):
        self.link, self.clock = link, clock
        self.incoming = b""
        self.to_f407, self.to_k230 = bytearray(), bytearray()

    def pump(self):
        frame = self.link.tick(self.clock[0])
        self.to_k230 += frame
        self.incoming += frame

    def any(self):
        return len(self.incoming)

    def read(self, count):
        data, self.incoming = self.incoming[:count], self.incoming[count:]
        return data

    def write(self, data):
        data = bytes(data[:23])  # Fragment to exercise reassembly.
        self.to_f407 += data
        self.link.feed(data, self.clock[0])
        return len(data)

    def deinit(self):
        pass


class Camera:
    close_errors = []

    def __init__(self, clock):
        self.clock, self.frames = clock, {}

    def start(self):
        pass

    def camera_for_mode(self, mode):
        return 1 if mode == "QR" else 2

    def get_frame(self, camera_id):
        self.frames[camera_id] = self.frames.get(camera_id, 0) + 1
        return {"camera_id": camera_id, "frame_id": self.frames[camera_id], "timestamp_ms": self.clock[0] - 30}

    def close(self):
        pass


class Features:
    camera_id = "ARM"

    def observe(self, frame):
        return POINTS, ()


class Vision:
    def detect(self, mode, frame, target_id=None, station=None):
        row = {"status": "OK", "kind": mode, "camera_id": frame["camera_id"], "frame_id": frame["frame_id"],
               "timestamp_ms": frame["timestamp_ms"], "target_id": target_id, "stable": True,
               "is_simulated": False, "station": station, "target_pose_valid": False}
        if mode == "QR":
            row.update(coord_frame="NONE", raw_payload=TASK)
        else:
            row.update(coord_frame="IMAGE_PX", u_px=318.5, v_px=176.0)
        return row


class BoardPairV2Tests(unittest.TestCase):
    def pair(self, k230_config_id, steps=160):
        clock = [0]
        link = LinkHost(config_id="a1b2c3d4")
        self.addCleanup(link.close)
        pipe = Pipe(link, clock)
        uart = UartAdapter(dict(enabled=True, pins_verified=True, uart_id=2, tx_pin=11, rx_pin=12),
                           transport=pipe, clock_ms=lambda: clock[0])
        shown, story = [], []
        stage = ["DRIVE"]
        link.select("DRIVE")

        def controller():
            """Stands in for the mission: change the requested perception when the current one delivered."""
            state = link.diagnostics()
            if stage[0] == "DRIVE":
                taken = link.take_features()
                if taken:
                    story.append(("K", taken))
                    link.select("QR")
                    stage[0] = "QR"
            elif stage[0] == "QR" and state["task_code"]:
                story.append(("QR", state["task_code"], state["camera"]))
                link.status(1, "RUN", 2, 0, 0, clock[0] // 100, state["task_code"])
                link.select("RING", 2, "PROCESS")
                stage[0] = "RING"
            elif stage[0] == "RING" and state["observation_valid"] and state["has_pixels"]:
                story.append(("RING", state["camera"]))
                link.status(1, "RUN", 2, 1, 1, clock[0] // 100, TASK)
                link.select("IDLE")
                stage[0] = "DONE"

        def advance(ms):
            clock[0] += 10
            controller()
            pipe.pump()
        pipe.pump()
        run_loop(Camera(clock), Vision(), uart, {"DEFAULT_MODE": "IDLE", "CONFIG_ID": k230_config_id},
                 clock_ms=lambda: clock[0], sleep_ms=advance, emit=lambda event: None, max_iterations=steps,
                 features=Features(), display=shown.append)
        return link, pipe, story, shown, stage[0]

    def test_hello_drive_features_qr_ring_observation_and_status(self):
        link, pipe, story, shown, stage = self.pair("a1b2c3d4")
        self.assertEqual(stage, "DONE", story)
        self.assertEqual([row[0] for row in story], ["K", "QR", "RING"])
        self.assertEqual(story[0][1]["points"], list(POINTS))
        self.assertEqual(story[0][1]["age_ms"], 30)
        self.assertEqual(story[1][1:], (TASK, 1))  # Task code from the QR camera role.
        self.assertEqual(story[2][1], 0)           # Ring observation from the arm camera role.
        to_k230 = StreamParser().feed(bytes(pipe.to_k230))
        commands = [(f["command"], f["mode"]) for f in to_k230 if f["type"] == "C" and f["command"] != "PING"]
        self.assertEqual(commands, [("HELLO", None), ("MODE", "DRIVE"), ("MODE", "QR"), ("MODE", "RING"),
                                    ("MODE", "IDLE")])
        to_f407 = StreamParser().feed(bytes(pipe.to_f407))
        self.assertEqual(sorted({f["type"] for f in to_f407}), ["A", "K", "V"])
        self.assertEqual(link.diagnostics()["rejected"], 0)
        distinct = []
        for s in shown:  # Periodic repeats carry the same snapshot.
            row = (s["state"], s["task"], s["picks"], s["places"])
            if not distinct or distinct[-1] != row:
                distinct.append(row)
        self.assertEqual(distinct, [("BOOT", None, 0, 0), ("RUN", TASK, 0, 0), ("RUN", TASK, 1, 1)])

    def test_configuration_mismatch_keeps_the_session_closed(self):
        link, pipe, story, shown, stage = self.pair("0badc0de", steps=40)
        state = link.diagnostics()
        self.assertEqual((state["peer_alive"], state["peer_fault"]), (False, 2))
        self.assertEqual((story, shown, stage), ([], [], "DRIVE"))
        self.assertTrue(all(f["command"] == "HELLO" for f in StreamParser().feed(bytes(pipe.to_k230))))


if __name__ == "__main__":
    unittest.main()
