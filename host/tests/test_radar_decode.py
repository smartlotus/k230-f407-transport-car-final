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


def capture(until_ms=20000, scan_ms=0, peer=None):
    """Run client+peer, recording every wire chunk as (ms, dir, bytes)."""
    client = radar_core.CoreClient(zone=1)
    if peer is None:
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
        # garbage without a 0x00 swallows the next frame whole: insert it
        # before a sacrificial mid-scan progress status, which no check needs.
        chunks, _c, _p = capture(scan_ms=1400)
        spot = None
        for i, (_ms, direction, data) in enumerate(chunks):
            if direction != "R":
                continue
            fr = v6.Splitter().feed(data)
            if fr and fr[0][1] == v6.EVT_STATUS and \
                    v6.parse_status(fr[0][3])["status"] != v6.STATUS_LOCKED:
                spot = i
                break
        self.assertIsNotNone(spot, "no sacrificial status frame captured")
        noisy = list(chunks)
        noisy.insert(spot, (chunks[spot][0], "R", b"\xde\xad\xbe\xefgarbage"))
        path = write_log(noisy)
        code, out = run_tool("--log", path)
        self.assertEqual(code, 0, out)
        for check in rd.CHECKS:
            self.assertIn("check %s: pass" % check, out, check)
        self.assertIn("bad=1", out)

    def test_json_output(self):
        path = write_log(self.chunks)
        code, out = run_tool("--log", path, "--json")
        self.assertEqual(code, 0, out)
        doc = json.loads(out)
        self.assertTrue(all(doc["checks"][k] is True for k in rd.CHECKS))
        self.assertEqual(doc["bad_frames"], {"F": 0, "R": 0})
        self.assertTrue(doc["frames"])
        self.assertIn("scan_ms", doc["facts"])

    def test_scan_duration_from_log(self):
        # --log with a 1400 ms device scan: R-side ACK -> locked status.
        chunks, _c, _p = capture(scan_ms=1400)
        path = write_log(chunks)
        code, out = run_tool("--log", path, "--json")
        self.assertEqual(code, 0, out)
        doc = json.loads(out)
        durations = doc["facts"]["scan_ms"]
        self.assertEqual(len(durations), 1)
        self.assertTrue(1390 <= durations[0] <= 1410, durations)

    def test_tlm_scan_duration_and_timestamps(self):
        # --tlm: same 1400 ms scan, real step times from the I frames.
        from host.sim.kin.scenario import run_scenario
        with tempfile.TemporaryDirectory() as td:
            tlm_path = str(Path(td, "run.tlm"))
            run_scenario({"max_ms": 8000, "radar": {"scan_ms": 1400}},
                         record=tlm_path)
            code, out = run_tool("--tlm", tlm_path, "--json")
        self.assertEqual(code, 0, out)
        doc = json.loads(out)
        durations = doc["facts"]["scan_ms"]
        self.assertTrue(durations)
        self.assertTrue(all(1380 <= d <= 1410 for d in durations), durations)
        first_ms = doc["frames"][0]["ms"]
        self.assertTrue(10 <= first_ms <= 200,
                        "first R frame stamped %r, not a plausible now_ms"
                        % first_ms)

    def test_refused_select_then_recovery(self):
        # peer.nack refuses CMD_SELECT_ZONE once; the client recovers.
        # boot_zone=1 so the post-refusal hello already carries a live zone:
        # a z12 hello then follows the refused ACK, which makes "the last
        # select ACK was accepted" the deciding part of the check.
        peer = RadarPeer(grids=[3, 7], boot_zone=1)
        peer.nack[v6.CMD_SELECT_ZONE] = 1
        client = radar_core.CoreClient(zone=2)
        chunks = []
        for now in range(1000, 21000, 10):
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
        refused = [e for e in peer.log
                   if e[1] == "radar" and e[3] == v6.EVT_ACK
                   and e[5][:1] == bytes([v6.CMD_SELECT_ZONE])
                   and len(e[5]) >= 2 and e[5][1] != 0]
        self.assertEqual(len(refused), 1, "peer never refused the select")
        code, out = run_tool("--log", write_log(chunks), "--json")
        self.assertEqual(code, 0, out)
        doc = json.loads(out)
        for check in rd.CHECKS:
            self.assertTrue(doc["checks"][check],
                            (check, doc["checks"]))
        # cut after the hello that follows the refusal, before the retry:
        # the last select ACK on the wire is the refused one -> fail.
        hello_ms = next(e[0] for e in peer.log
                        if e[1] == "radar" and e[3] == v6.EVT_HELLO
                        and e[0] > refused[0][0])
        truncated = [c for c in chunks if c[0] <= hello_ms]
        code, out = run_tool("--log", write_log(truncated), "--json")
        doc = json.loads(out)
        self.assertFalse(doc["checks"]["zone_selected"], doc["checks"])
        self.assertEqual(code, 1, out)

    def test_protocol_five_hello_fails(self):
        peer = RadarPeer(grids=[3, 7], protocol=5)
        chunks, _c, _p = capture(until_ms=4000, peer=peer)
        path = write_log(chunks)
        code, out = run_tool("--log", path, "--json")
        doc = json.loads(out)
        self.assertFalse(doc["checks"]["protocol_6"], doc["checks"])
        self.assertEqual(code, 1, out)

    def test_binary_single_direction(self):
        with tempfile.TemporaryDirectory() as td:
            f_path, r_path = Path(td, "f.bin"), Path(td, "r.bin")
            f_path.write_bytes(b"".join(b for _, d, b in self.chunks if d == "F"))
            r_path.write_bytes(b"".join(b for _, d, b in self.chunks if d == "R"))
            # radar direction alone: every check is decided, none n/a
            code, out = run_tool("--radar", str(r_path), "--json")
            doc = json.loads(out)
            for check in rd.CHECKS:
                self.assertTrue(doc["checks"][check],
                                (check, doc["checks"]))
            self.assertEqual(code, 0, out)
            # command direction alone: nothing decidable, nothing fails
            code, out = run_tool("--f407", str(f_path), "--json")
            doc = json.loads(out)
            for check in rd.CHECKS:
                self.assertEqual(doc["checks"][check], "n/a", check)
            self.assertEqual(code, 0, out)

    def test_tlm_record_radar_direction_only(self):
        from host.sim.kin.scenario import run_scenario
        with tempfile.TemporaryDirectory() as td:
            tlm_path = str(Path(td, "run.tlm"))
            run_scenario({"max_ms": 8000}, record=tlm_path)
            code, out = run_tool("--tlm", tlm_path, "--json")
        self.assertEqual(code, 0, out)
        doc = json.loads(out)
        # radar direction only: every check is decided from R frames alone
        for check in rd.CHECKS:
            self.assertTrue(doc["checks"][check],
                            (check, doc["checks"]))


if __name__ == "__main__":
    unittest.main()
