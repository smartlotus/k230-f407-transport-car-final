"""Session, mode, feature and status behaviour of the F407 vision link (real C core)."""
import unittest

from app.link.protocol import (StreamParser, encode_ack, encode_features, encode_fields, encode_observation)
from tools.linkrig import LinkHost


def observation(frame_id, kind="RING", camera="ARM", target=2, station="PROCESS", **changes):
    row = dict(status="OK", kind=kind, camera_id=camera, frame_id=frame_id, timestamp_ms=100 + frame_id,
               target_id=target, coord_frame="IMAGE_PX", u_px=320, v_px=180, stable=True,
               is_simulated=False, station=station, target_pose_valid=False)
    row.update(changes)
    return row


class VisionLinkTests(unittest.TestCase):
    def setUp(self):
        self.link = LinkHost()
        self.addCleanup(self.link.close)
        self.seq = 0  # K230 transmit sequence

    def peer(self, frame_builder, *args, **kwargs):
        frame = frame_builder(self.seq, *args, **kwargs)
        self.seq += 1
        return frame

    def open(self, now=0):
        hello = self.link.tick(now)
        self.assertEqual(hello, b"$C,1,HELLO,2,a1b2c3d4,-*03\n")
        self.link.feed(self.peer(encode_ack, "ACK", "HELLO_OK", command_seq=1), now + 1)
        self.assertTrue(self.link.diagnostics()["peer_alive"])

    def confirm(self, now, expected):
        frame = self.link.tick(now)
        self.assertEqual(frame, expected)
        sequence = int(frame.split(b",")[1])
        self.link.feed(self.peer(encode_ack, "ACK", "MODE_SET", command_seq=sequence), now + 1)
        self.assertTrue(self.link.diagnostics()["mode_confirmed"])

    def test_hello_opens_the_session_then_mode_then_status(self):
        self.assertEqual(self.link.tick(0), b"$C,1,HELLO,2,a1b2c3d4,-*03\n")
        self.assertEqual(self.link.tick(199), b"")
        again = self.link.tick(200)
        self.assertEqual(StreamParser().feed(again)[0]["command"], "HELLO")
        self.link.feed(self.peer(encode_ack, "ACK", "HELLO_OK", command_seq=1), 201)
        self.assertFalse(self.link.diagnostics()["peer_alive"])  # Reply to a superseded request.
        self.link.feed(self.peer(encode_ack, "ACK", "HELLO_OK", command_seq=2), 202)
        self.assertTrue(self.link.diagnostics()["peer_alive"])
        self.confirm(203, encode_fields(("C", 3, "MODE", "QR", None, None)))
        status = StreamParser().feed(self.link.tick(205))[0]
        self.assertEqual((status["type"], status["state"], status["zone"], status["task"]), ("M", "BOOT", 1, None))
        self.assertEqual(self.link.tick(206), b"")

    def test_refused_hello_reports_the_reason_and_slows_down(self):
        for reason, code in (("CONFIG_MISMATCH", 2), ("PROTO_MISMATCH", 1), ("NOPE", 3)):
            link = LinkHost()
            self.addCleanup(link.close)
            link.tick(0)
            link.feed(encode_ack(0, "ERROR", reason, command_seq=1), 1)
            state = link.diagnostics()
            self.assertEqual((state["peer_alive"], state["peer_fault"]), (False, code))
            self.assertEqual(link.tick(999), b"")
            self.assertEqual(StreamParser().feed(link.tick(1000))[0]["command"], "HELLO")

    def test_reply_timeout_closes_the_session_and_hello_waits_for_rest(self):
        self.open()
        self.confirm(2, encode_fields(("C", 2, "MODE", "QR", None, None)))
        self.link.tick(4)  # status
        ping = self.link.tick(1002)
        self.assertEqual(StreamParser().feed(ping)[0]["command"], "PING")
        waiting = self.link.tick(1502)  # Status may still go out while the PING is unanswered.
        self.assertEqual(StreamParser().feed(waiting)[0]["type"], "M")
        self.assertTrue(self.link.diagnostics()["peer_alive"])
        self.link.allow_session(False)
        self.assertEqual(self.link.tick(1503), b"")
        state = self.link.diagnostics()
        self.assertEqual((state["peer_alive"], state["mode_confirmed"]), (False, False))
        self.assertEqual(self.link.tick(3000), b"")  # Still moving: no HELLO.
        self.link.allow_session(True)
        self.assertEqual(StreamParser().feed(self.link.tick(3001))[0]["command"], "HELLO")

    def test_sequence_wraps_past_65535_and_skips_zero(self):
        link = LinkHost(first_sequence=65534)
        self.addCleanup(link.close)
        parser = StreamParser()
        first = parser.feed(link.tick(0))[0]
        link.feed(encode_ack(0, "ACK", "HELLO_OK", command_seq=65534), 1)
        second = parser.feed(link.tick(2))[0]
        link.feed(encode_ack(1, "ACK", "MODE_SET", command_seq=65535), 3)
        third = parser.feed(link.tick(4))[0]
        self.assertEqual([first["seq"], second["seq"], third["seq"]], [65534, 65535, 1])
        self.assertEqual(third["type"], "M")

    def test_peer_sequence_wrap_and_peer_restart(self):
        self.seq = 65533
        self.open()
        self.confirm(2, encode_fields(("C", 2, "MODE", "QR", None, None)))
        before = self.link.diagnostics()["accepted"]
        self.link.feed(encode_ack(65535, "PONG", "HEARTBEAT", command_seq=0), 5)
        self.link.feed(encode_ack(0, "PONG", "HEARTBEAT", command_seq=0), 6)
        self.link.feed(encode_ack(65535, "PONG", "HEARTBEAT", command_seq=0), 7)  # replay
        self.assertEqual(self.link.diagnostics()["accepted"], before + 2)
        self.link.loss()
        self.link.feed(encode_ack(0, "PONG", "HEARTBEAT", command_seq=0), 8)  # restarted peer
        self.assertEqual(self.link.diagnostics()["accepted"], before + 3)

    def test_observation_needs_confirmed_mode_matching_target_station_and_role_camera(self):
        self.open()
        self.assertTrue(self.link.select("RING", 2, "PROCESS"))
        self.link.feed(self.peer(encode_observation, observation(1)), 2)
        self.assertFalse(self.link.diagnostics()["observation_valid"])  # MODE not yet confirmed.
        self.confirm(3, encode_fields(("C", 2, "MODE", "RING", 2, "PROCESS")))
        for row in (observation(2, station="BUFFER"), observation(3, target=1), observation(4, kind="TOP"),
                    observation(5, is_simulated=True), observation(6, camera=None)):
            self.link.feed(self.peer(encode_observation, row), 5)
            self.assertFalse(self.link.diagnostics()["observation_valid"])
        self.link.feed(self.peer(encode_observation, observation(7)), 6)
        state = self.link.diagnostics()
        self.assertEqual((state["observation_valid"], state["has_pixels"], state["camera"]), (True, True, 0))
        self.link.feed(self.peer(encode_observation, observation(7)), 7)  # Same camera frame again.
        self.assertTrue(self.link.diagnostics()["observation_valid"])
        self.link.tick(306)
        self.assertTrue(self.link.diagnostics()["observation_valid"])
        self.link.tick(307)
        self.assertFalse(self.link.diagnostics()["observation_valid"])  # Older than 300 ms.

    def test_qr_observation_carries_the_task_code_from_the_qr_camera(self):
        self.open()
        self.confirm(2, encode_fields(("C", 2, "MODE", "QR", None, None)))
        row = observation(1, kind="QR", camera="QR", target=None, station=None, coord_frame="NONE",
                          u_px=None, v_px=None, raw_payload="156+123+516+231")
        self.link.feed(self.peer(encode_observation, row), 4)
        state = self.link.diagnostics()
        self.assertEqual((state["task_code"], state["camera"]), ("156+123+516+231", 1))
        self.link.feed(self.peer(encode_observation, dict(row, frame_id=2, raw_payload="123+123+456+123")), 5)
        self.assertIsNone(self.link.diagnostics()["task_code"])  # Batches use different colour sets.

    def test_features_only_in_confirmed_drive_each_frame_once(self):
        points = [(0, 3184, 1502, 91), (2, 4120, 640, 77)]
        edges = [(0, 200, 1710, 6100, 1695, 83)]
        self.open()
        self.confirm(2, encode_fields(("C", 2, "MODE", "QR", None, None)))
        self.link.feed(self.peer(encode_features, 10, 60, points), 4)
        self.assertIsNone(self.link.take_features())  # Not in DRIVE.
        self.link.select("DRIVE")
        self.link.feed(self.peer(encode_features, 11, 60, points), 5)
        self.assertIsNone(self.link.take_features())  # DRIVE not confirmed.
        self.confirm(6, encode_fields(("C", 3, "MODE", "DRIVE", None, None)))
        self.link.feed(self.peer(encode_features, 12, 62, points, edges), 8)
        taken = self.link.take_features()
        self.assertEqual((taken["frame_id"], taken["received_ms"], taken["age_ms"]), (12, 8, 62))
        self.assertEqual((taken["points"], taken["edges"]), (points, edges))
        self.assertIsNone(self.link.take_features())
        self.link.feed(self.peer(encode_features, 12, 30, points), 9)  # Same camera frame.
        self.assertIsNone(self.link.take_features())
        self.link.feed(self.peer(encode_features, 13, 40, ()), 10)  # Empty frame is still liveness.
        self.assertEqual(self.link.take_features()["points"], [])
        self.assertEqual(self.link.diagnostics()["feature_frames"], 2)
        self.link.select("RING", 1, "BUFFER")
        self.link.feed(self.peer(encode_features, 14, 40, points), 11)
        self.assertIsNone(self.link.take_features())

    def test_field_feature_service_output_parses_with_matching_pixels(self):
        from app.perception.field_features import FieldFeatures
        detector = lambda image: [(0, 40.0, 48.0, 0.9), (1, 80.25, 50.5, 0.5)]
        features = FieldFeatures({}, detector=detector)
        points, edges = features.observe({"image": object(), "camera_id": "ARM",
                                          "frame_id": 12, "timestamp_ms": 62,
                                          "is_simulated": False})
        expected = [(0, 1615, 1815, 90), (1, 3225, 1915, 50)]
        self.assertEqual((points, edges), (tuple(expected), ()))
        self.open()
        self.confirm(2, encode_fields(("C", 2, "MODE", "QR", None, None)))
        self.link.select("DRIVE")
        self.confirm(6, encode_fields(("C", 3, "MODE", "DRIVE", None, None)))
        self.link.feed(self.peer(encode_features, 12, 30, points, edges), 9)
        taken = self.link.take_features()
        self.assertEqual(taken["points"], expected)
        self.assertEqual(taken["edges"], [])
        self.assertEqual(taken["frame_id"], 12)

    def test_status_frames_follow_changes_and_repeat_every_half_second(self):
        self.open()
        self.confirm(2, encode_fields(("C", 2, "MODE", "QR", None, None)))
        parser = StreamParser()
        parser.feed(self.link.tick(4))
        self.assertEqual(self.link.tick(100), b"")
        self.link.status(3, "RUN", 2, 4, 3, 412, "156+123+516+231")
        shown = parser.feed(self.link.tick(101))[0]
        self.assertEqual({k: shown[k] for k in ("round_id", "state", "zone", "task", "picks", "places", "elapsed_ds")},
                         dict(round_id=3, state="RUN", zone=2, task="156+123+516+231", picks=4, places=3,
                              elapsed_ds=412))
        self.link.status(3, "RUN", 2, 4, 3, 415, "156+123+516+231")
        self.assertEqual(self.link.tick(150), b"")  # Elapsed time alone waits for the periodic frame.
        self.assertEqual(parser.feed(self.link.tick(601))[0]["elapsed_ds"], 415)
        self.link.status(3, "FAULT", 2, 4, 3, 420, "156+123+516+231", "POSE_LOST")
        self.assertEqual(parser.feed(self.link.tick(602))[0]["fault"], "POSE_LOST")
        self.link.status(3, "RUN", 2, 3, 4, 430)  # More places than picks is never sent.
        ping = parser.feed(self.link.tick(1200))[0]
        self.assertEqual(ping["command"], "PING")
        self.link.feed(self.peer(encode_ack, "PONG", "OBSERVATION_ONLY", command_seq=ping["seq"]), 1201)
        self.assertEqual(self.link.tick(1900), b"")

    def test_invalid_scans_are_refused(self):
        self.assertFalse(self.link.select("RING", 4, "PROCESS"))
        self.assertFalse(self.link.select("DRIVE", 1))
        self.assertTrue(self.link.select("TOP", 6, "BUFFER"))


if __name__ == "__main__":
    unittest.main()
