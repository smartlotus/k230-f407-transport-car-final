"""wire_decode judges captured conversations the way runbook RB-2 states."""
import contextlib
import io
from pathlib import Path
import tempfile
import unittest

from app.link.protocol import encode_ack, encode_control, encode_fields, encode_observation, encode_status
from host.tools import wire_decode

QR = dict(status="OK", kind="QR", camera_id="QR", frame_id=3, timestamp_ms=10, coord_frame="NONE", stable=True,
          is_simulated=False, target_pose_valid=False, raw_payload="156+123+516+231")


def judge(protocol, f407, k230):
    with tempfile.TemporaryDirectory() as folder:
        a, b = Path(folder) / "f407.bin", Path(folder) / "k230.bin"
        a.write_bytes(f407)
        b.write_bytes(k230)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = wire_decode.main(["--protocol", protocol, "--f407", str(a), "--k230", str(b)])
    return code, out.getvalue()


class WireDecodeTests(unittest.TestCase):
    def test_v2_conversation_passes_and_lists_frames(self):
        f407 = (encode_fields(("C", 1, "HELLO", 2, "81a046b0", None)) + encode_control(2, "MODE", "QR")
                + encode_status(3, 0, "BOOT", 1, None, 0, 0, 0) + encode_control(4, "PING")
                + encode_control(5, "MODE", "DRIVE") + encode_control(6, "MODE", "QR"))
        k230 = (encode_ack(0, "ACK", "HELLO_OK", command_seq=1) + encode_ack(1, "ACK", "MODE_SET", command_seq=2)
                + encode_observation(2, QR) + encode_ack(3, "PONG", "OBSERVATION_ONLY", command_seq=4))
        code, text = judge("v2", f407, k230)
        self.assertEqual(code, 0, text)
        self.assertIn("C seq=1 HELLO 2 81a046b0", text)
        self.assertIn("payload=156+123+516+231", text)
        self.assertNotIn("FAIL", text)

    def test_v1_capture_from_the_legacy_contract_passes(self):
        f407 = b"$C,1,PING,-,-,-*63\n$C,2,MODE,QR,-,-*5D\n$C,3,PING,-,-,-*61\n"
        k230 = (b"$A,0,0,PONG,HEARTBEAT*0F\n$A,1,1,PONG,OBSERVATION_ONLY*5E\n$A,2,2,ACK,MODE_SET*16\n"
                b"$V,3,OK,QR,CSI1,17,410,-,NONE,-,-,-,-,-,-,1,0,-,-,-,-,0,-,521+231+125+312*05\n")
        code, text = judge("v1", f407, k230)
        self.assertEqual(code, 0, text)

    def test_failures_are_named(self):
        f407 = encode_fields(("C", 1, "HELLO", 2, "81a046b0", None)) + encode_control(2, "MODE", "QR") \
            + encode_control(3, "MODE", "QR")
        k230 = encode_ack(0, "ERROR", "CONFIG_MISMATCH", command_seq=1) + b"$A,1,2,ACK,MODE_SET*00\n" + b"$A,9"
        code, text = judge("v2", f407, k230)
        self.assertEqual(code, 1)
        for name in ("hello_acknowledged", "mode_acknowledged", "mode_not_repeated_after_ack",
                     "task_code_observed", "no_damaged_frames", "status_frames_sent", "ping_answered"):
            self.assertRegex(text, name + r"\s+FAIL")
        self.assertIn("K230 transmitted 1 frames, 2 damaged", text)


if __name__ == "__main__":
    unittest.main()
