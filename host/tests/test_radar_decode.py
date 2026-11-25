"""host/tools/radar_decode.py: synthesized captures end to end.

Byte streams are produced by the REAL C client (CoreClient via radar_core)
talking to the v6 device model — no hand-built frames."""
import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

from host.tools import radar_decode as rd
from host.ref import radar_v6 as v6

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "k230"))
_FW_TESTS = str(Path(__file__).resolve().parents[2] / "firmware" / "tests")
sys.path.insert(0, _FW_TESTS)

import radar_core                                # noqa: E402

# firmware/tests must not stay on sys.path: its test_telemetry.py would
# shadow host/tests/test_telemetry.py during suite discovery.
sys.path.remove(_FW_TESTS)
from host.sim.kin.radar_peer import RadarPeer    # noqa: E402


def capture(until_ms=20000, scan_ms=0):
    """Run client+peer, recording every wire chunk as (ms, dir, bytes)."""
    client = radar_core.CoreClient(zone=1)
    peer = RadarPeer(grids=[3, 7], scan_ms=scan_ms)
    chunks = []
    for now in range(1000, 1000 + until_ms, 10):
        client.step(now)
        data = client.take()
        if data:
            chunks.append((now, "F", bytes(data)))
        peer.feed(data)
        answer = peer.poll(now)
        if answer:
            chunks.append((now, "R", bytes(answer)))
        client.feed(answer, now)
        if client.state == "READY" and client.scans >= 1:
            break
    return chunks, client, peer


def write_log(chunks):
    fh = tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False)
    for ms, direction, data in chunks:
        fh.write("%d %s %s\n" % (ms, direction, data.hex()))
    fh.close()
    return fh.name


def run_tool(*argv):
    buf = io.StringIO()
    with redirect_stdout(buf):
        code = rd.main(list(argv))
    return code, buf.getvalue()


class RadarDecode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chunks, cls.client, cls.peer = capture()

    def test_clean_log_all_checks_pass(self):
        path = write_log(self.chunks)
        code, out = run_tool("--log", path)
        self.assertEqual(code, 0, out)
        for check in rd.CHECKS:
            self.assertIn("check %s: pass" % check, out, check)
        self.assertIn("bad=0", out)
        self.assertIn("firmware:", out)
        self.assertIn("EVT_HELLO", out)

    def test_binary_direction_files(self):
        with tempfile.TemporaryDirectory() as td:
            f_path, r_path = Path(td, "f.bin"), Path(td, "r.bin")
            f_path.write_bytes(b"".join(b for _, d, b in self.chunks if d == "F"))
            r_path.write_bytes(b"".join(b for _, d, b in self.chunks if d == "R"))
            code, out = run_tool("--f407", str(f_path), "--radar", str(r_path))
        self.assertEqual(code, 0, out)
        self.assertIn("check scan_acked: pass", out)
        self.assertIn("check locked_status: pass", out)

    def test_truncated_capture_fails_checks(self):
        # chop the stream after the handshake but before scan results
        path = write_log(self.chunks[:6])
        code, out = run_tool("--log", path)
        self.assertEqual(code, 1, out)
        self.assertIn("check locked_status: fail", out)

    def test_noise_bytes_counted_but_passed(self):
        noisy = list(self.chunks)
        noisy.insert(2, (self.chunks[2][0], "R", b"\xde\xad\xbe\xefgarbage"))
        path = write_log(noisy)
        code, out = run_tool("--log", path)
        self.assertIn("R good=7 bad=1", out)

    def test_json_output(self):
        path = write_log(self.chunks)
        code, out = run_tool("--log", path, "--json")
        self.assertEqual(code, 0, out)
        doc = json.loads(out)
        self.assertTrue(all(doc["checks"][k] is True for k in rd.CHECKS))
        self.assertEqual(doc["bad_frames"], {"F": 0, "R": 0})
        self.assertTrue(doc["frames"])
        self.assertIn("scan_ms", doc["facts"])

    def test_tlm_record_radar_direction_only(self):
        from host.sim.kin.scenario import run_scenario
        with tempfile.TemporaryDirectory() as td:
            tlm_path = str(Path(td, "run.tlm"))
            run_scenario({"max_ms": 8000}, record=tlm_path)
            code, out = run_tool("--tlm", tlm_path, "--json")
        self.assertEqual(code, 0, out)
        doc = json.loads(out)
        # radar direction only: command-side checks are n/a
        self.assertEqual(doc["checks"]["scan_acked"], "n/a")
        self.assertTrue(doc["checks"]["hello_answered"])
        self.assertTrue(doc["checks"]["locked_status"])


if __name__ == "__main__":
    unittest.main()
