"""host/tools radar bench tools without hardware.

Conversations come from the real C client (host.sim.kin.radar_client.CoreClient)
talking to host.sim.kin.radar_peer.RadarPeer on a virtual clock."""
import argparse
import io
import tempfile
import unittest

from host.sim.kin import radar_client
from host.sim.kin.radar_peer import RadarPeer
from host.tools import radar_capture, radar_decode as rd, radar_probe, radar_sim


class FakePort:
    """Queue-backed stand-in for serial.Serial(timeout=0)."""

    def __init__(self):
        self.incoming = bytearray()   # bytes waiting to be read
        self.written = bytearray()    # bytes the port got written

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, n):
        out = bytes(self.incoming[:n])
        del self.incoming[:n]
        return out

    def write(self, data):
        self.written += bytes(data)
        return len(data)


class PeerPort(FakePort):
    """FakePort whose far end is a RadarPeer: reads drain peer.poll(now)."""

    def __init__(self, peer, clock):
        super().__init__()
        self.peer = peer
        self.clock = clock

    @property
    def in_waiting(self):
        self.incoming += self.peer.poll(self.clock[0])
        return len(self.incoming)

    def write(self, data):
        self.peer.feed(bytes(data))
        return len(data)


def analyze_log(text):
    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as fh:
        fh.write(text)
    chunks = rd.chunks_log(fh.name)
    events, good, bad = rd.decode(chunks)
    return events, good, bad, rd.analyze(events, good, bad)


class TestCapture(unittest.TestCase):

    def _conversation(self, ports, out, scan_ms=1400, until_ms=25000):
        """Client + peer, each wire chunk pushed into the ports per 10 ms tick."""
        client = radar_client.CoreClient(zone=1, start_ms=0)
        peer = RadarPeer(grids=[3, 7], scan_ms=scan_ms)
        port_f, port_r = ports.get("F"), ports.get("R")
        counts = {"F": 0, "R": 0}
        for now in range(0, until_ms, 10):
            client.step(now)
            data = client.take()
            if data and port_f is not None:
                port_f.incoming += data
            peer.feed(data)
            answer = peer.poll(now)
            if answer and port_r is not None:
                port_r.incoming += answer
            client.feed(answer, now)
            got = radar_capture.capture_once(ports, out, now, 0)
            counts["F"] += got["F"]
            counts["R"] += got["R"]
            if client.state == "READY" and client.scans >= 1:
                break
        return client, counts

    def test_both_directions_decode_clean(self):
        out = io.StringIO()
        client, counts = self._conversation(
            {"F": FakePort(), "R": FakePort()}, out, scan_ms=1400)
        self.assertEqual(client.state, "READY")
        self.assertGreater(counts["F"], 0)
        self.assertGreater(counts["R"], 0)
        _events, good, bad, (facts, checks) = analyze_log(out.getvalue())
        self.assertEqual(bad, {"F": 0, "R": 0})
        self.assertGreater(good["F"], 0)
        self.assertGreater(good["R"], 0)
        self.assertTrue(all(v is True for v in checks.values()), checks)
        self.assertTrue(all(abs(ms - 1400) <= 10 for ms in facts["scan_ms"]),
                        facts["scan_ms"])

    def test_radar_direction_only(self):
        out = io.StringIO()
        self._conversation({"F": None, "R": FakePort()}, out, scan_ms=1400)
        self.assertNotIn(" F ", out.getvalue())
        _events, good, bad, (facts, checks) = analyze_log(out.getvalue())
        self.assertEqual(bad["R"], 0)
        self.assertEqual(good["F"], 0)
        self.assertTrue(all(v is True for v in checks.values()), checks)

    def test_capture_loop_until_stop(self):
        port = FakePort()
        port.incoming += b"\x01\x02\x03"
        out = io.StringIO()
        counts = radar_capture.capture(
            {"F": port, "R": None}, out, clock_ms=lambda: 5000,
            stop=lambda: not port.in_waiting, poll_s=0)
        self.assertEqual(counts, {"F": 3, "R": 0})
        self.assertEqual(out.getvalue(), "0 F 010203\n")


class TestSim(unittest.TestCase):

    def test_serve_satisfies_the_core_client(self):
        port = FakePort()
        client = radar_client.CoreClient(zone=1, start_ms=0)
        peer = RadarPeer(grids=[3, 7], scan_ms=1400)
        log = io.StringIO()
        echoes = []
        seen = [0]
        for now in range(0, 30000, 10):
            client.step(now)
            port.incoming += client.take()
            radar_sim.serve_once(port, peer, now, log=log, echo=echoes.append,
                                 seen=seen)
            client.feed(bytes(port.written), now)
            port.written.clear()
            if client.state == "READY" and client.scans >= 1:
                break
        self.assertEqual(client.state, "READY")
        self.assertEqual(client.grids, [3, 7])
        self.assertTrue(any("EVT_OBSTACLE_GRID" in line for line in echoes))
        self.assertTrue(any("F407->radar" in line for line in echoes))
        self.assertTrue(any("radar->F407" in line for line in echoes))
        _events, _good, bad, (_facts, checks) = analyze_log(log.getvalue())
        self.assertEqual(bad, {"F": 0, "R": 0})
        self.assertTrue(all(v is True for v in checks.values()), checks)

    def test_parse_grids(self):
        self.assertEqual(radar_sim.parse_grids(""), [])
        self.assertEqual(radar_sim.parse_grids("3,7"), [3, 7])
        self.assertEqual(radar_sim.parse_grids("  "), [])
        with self.assertRaises(argparse.ArgumentTypeError):
            radar_sim.parse_grids("25")
        with self.assertRaises(argparse.ArgumentTypeError):
            radar_sim.parse_grids("x")
        with self.assertRaises(SystemExit):
            radar_sim.build_parser().parse_args(["--port", "P", "--grids", "3,25"])


class TestProbe(unittest.TestCase):

    def _clock(self):
        clock = [0]
        return clock, lambda: clock[0], lambda ms: clock.__setitem__(0, clock[0] + ms)

    def test_clean_run_three_scans(self):
        clock, clock_ms, sleep_ms = self._clock()
        peer = RadarPeer(grids=[3, 7], scan_ms=1400)
        port = PeerPort(peer, clock)
        client = radar_client.CoreClient(zone=1, start_ms=0)
        log = io.StringIO()
        result = radar_probe.probe(port, client, clock_ms, sleep_ms,
                                   scans=3, idle_ms=6000, timeout_ms=30000, log=log)
        self.assertTrue(result["ready"])
        self.assertTrue(result["idle_ok"])
        self.assertTrue(radar_probe.result_ok(result))
        self.assertEqual(len(result["scans"]), 3)
        self.assertEqual(peer.scans_started, 3)
        self.assertLess(result["scans"][0]["ms"], 100)             # the handshake scan
        self.assertGreaterEqual(result["scans"][1]["ms"], 6000)    # after the idle phase
        for scan in result["scans"]:
            self.assertLessEqual(abs(scan["duration_ms"] - 1400), 20, scan)
            self.assertEqual(scan["grids"], [3, 7])
            self.assertFalse(scan["overflow"])
        self.assertEqual(result["hello"]["zone"], 1)
        self.assertIsNotNone(result["persisted"])
        self.assertEqual(result["failures"], 0)
        _events, _good, bad, (_facts, checks) = analyze_log(log.getvalue())
        self.assertEqual(bad, {"F": 0, "R": 0})
        self.assertTrue(all(v is True for v in checks.values()), checks)
        states = [name for _ms, name in result["states"]]
        self.assertIn("READY", states)
        self.assertNotIn("FAULT", states)

    def test_silent_device_times_out(self):
        clock, clock_ms, sleep_ms = self._clock()
        port = PeerPort(RadarPeer(silent=True), clock)
        client = radar_client.CoreClient(zone=1, start_ms=0)
        result = radar_probe.probe(port, client, clock_ms, sleep_ms,
                                   scans=2, idle_ms=1000, timeout_ms=8000)
        self.assertFalse(result["ready"])
        self.assertFalse(result["idle_ok"])
        self.assertFalse(radar_probe.result_ok(result))
        self.assertEqual(clock[0] // 10 * 10, 8000)

    def test_silence_during_idle_breaks_idle_ok(self):
        clock, clock_ms, sleep_ms = self._clock()

        class QuietPort(PeerPort):
            def write(self, data):
                if self.clock[0] >= 1500:
                    self.peer.silent = True
                return super().write(data)

        peer = RadarPeer(grids=[3], scan_ms=200)
        port = QuietPort(peer, clock)
        client = radar_client.CoreClient(zone=1, start_ms=0)
        result = radar_probe.probe(port, client, clock_ms, sleep_ms,
                                   scans=1, idle_ms=10000, timeout_ms=30000)
        self.assertTrue(result["ready"])
        self.assertFalse(result["idle_ok"])
        self.assertFalse(radar_probe.result_ok(result))

    def test_grids_reported_per_scan(self):
        clock, clock_ms, sleep_ms = self._clock()

        class RotatingPort(PeerPort):
            def write(self, data):
                # The field changes after the first scan: the rescan sees it.
                if self.peer.scans_done >= 1:
                    self.peer.grids = [11]
                return super().write(data)

        peer = RadarPeer(grids=[3, 7], scan_ms=400)
        port = RotatingPort(peer, clock)
        client = radar_client.CoreClient(zone=1, start_ms=0)
        result = radar_probe.probe(port, client, clock_ms, sleep_ms,
                                   scans=2, idle_ms=2000, timeout_ms=30000)
        self.assertTrue(radar_probe.result_ok(result))
        self.assertEqual([scan["grids"] for scan in result["scans"]], [[3, 7], [11]])
        self.assertEqual(peer.scans_started, 2)        # --scans counts the first scan


if __name__ == "__main__":
    unittest.main()
