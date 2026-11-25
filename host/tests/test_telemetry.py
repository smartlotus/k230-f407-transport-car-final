"""Host-side tests for host.tools.telemetry (parser/decode) and
host.tools.telemetry_recorder (in-memory byte stream -> .tlm + sidecar).

The C/Python encoder differential and the record/replay acceptance live in
firmware/tests/test_telemetry.py; this file covers the tool layer only.
"""
import json
import tempfile
import unittest
from pathlib import Path

from host.tools import telemetry as tlm
from host.tools.telemetry_recorder import TelemetryRecorder


def _mkline(fields):
    """Build one checksummed $T,...*XX line from field strings."""
    body = "T," + ",".join(str(f) for f in fields)
    return ("$%s*%02X\n" % (body, tlm.checksum(body.encode()))).encode()


def _s_values(step=1, **over):
    """One plausible value per S_NAMES entry (floats as f32 bit patterns)."""
    out = []
    for name in tlm.S_NAMES:
        if name in over:
            out.append(over[name])
        elif name in tlm.S_FLOAT_FIELDS:
            out.append(tlm.f32_bits(1.5))
        elif name == "task":
            out.append("-")
        elif name in tlm._S_ENUMS:
            out.append("1")
        else:
            out.append(str(step))
    return out


def _sample_stream():
    return b"".join([
        _mkline(["H", "1", "6C56A38F", "2", "0", "65535"]),
        _mkline(["I", 1, 100, 3, 1, 90, 91, 92, 93, 7, 0, 1, 1, 96]),
        _mkline(["O", 1, 4095, 1, "42C80000", "C2C80000", "42C80000",
                 "C2C80000", 0, 16, "3B37", 2, "0E7C", "1D71BBE8"]),
        _mkline(["S", 1] + _s_values(1, state="2", mission="1", loc="1",
                                     follow_state="2")),
        _mkline(["I", 2, 110, 3, 1, 90, 91, 92, 93, 7, 0, 1, 1, 96]),
        _mkline(["S", 5] + _s_values(5)),
    ])


class DecodeTests(unittest.TestCase):
    def test_decode_restores_enums_and_floats(self):
        data = _sample_stream()
        lines = list(tlm.decode(data))
        s_lines = [ln for ln in lines if ln.startswith("S ")]
        self.assertEqual(len(s_lines), 2)
        # state=2 -> RUN, mission=1 -> DRIVE, loc=1 -> OK, follow_state=2 -> MOVE
        self.assertIn("state=RUN(2)", s_lines[0])
        self.assertIn("mission=DRIVE(1)", s_lines[0])
        self.assertIn("loc=OK(1)", s_lines[0])
        self.assertIn("follow_state=MOVE(2)", s_lines[0])
        # Floats are restored to numbers, not hex.
        self.assertIn("x=1.5", s_lines[0])
        self.assertNotIn("3FC00000", s_lines[0])

    def test_short_s_frame_parses_with_none_tail(self):
        # Older firmware appended S fields only at the tail: a record down
        # to the M1-7 layout (64 names) parses, missing tail -> None;
        # below that floor or above the current count is an error.
        vals = _s_values(1)
        frames, errors = tlm.parse_stream(_mkline(["S", 1] + vals[:-1]))
        self.assertEqual(errors, [])
        d = tlm.frame_dict(frames[0])
        self.assertEqual(len(d["s_fields"]), len(tlm.S_NAMES))
        self.assertIsNone(d["s_fields"][-1])
        self.assertEqual(d["s_fields"][-2], vals[-2])
        self.assertNotIn("route_scan", tlm.decode_line(frames[0]))
        frames, errors = tlm.parse_stream(_mkline(["S", 1] + vals[:64]))
        self.assertEqual(errors, [])
        self.assertIsNone(tlm.frame_dict(frames[0])["s_fields"][-1])
        frames, errors = tlm.parse_stream(_mkline(["S", 1] + vals[:63]))
        self.assertEqual(frames, [])
        self.assertEqual(len(errors), 1)
        frames, errors = tlm.parse_stream(_mkline(["S", 1] + vals + ["0"]))
        self.assertEqual(frames, [])
        self.assertEqual(len(errors), 1)

    def test_parse_and_group_by_step(self):
        frames, errors = tlm.parse_stream(_sample_stream())
        self.assertEqual(errors, [])
        by_step = tlm.frames_by_step(frames)
        self.assertEqual(sorted(s for s in by_step if s), [1, 2, 5])
        self.assertEqual(by_step[1][0].type, "H")


class RecorderTests(unittest.TestCase):
    def test_in_memory_feed_writes_tlm_and_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "run.tlm"
            rec = TelemetryRecorder(out, meta={
                "source": "host",
                "configure": {"telemetry_level": 2},
                "scenario": {"zone": 1, "grids": [3]},
            })
            data = _sample_stream()
            rec.feed(data[:100])
            rec.feed(data[100:])
            side = rec.finish()
            self.assertEqual(out.read_bytes(), data)
            self.assertEqual(side["bytes"], len(data))
            self.assertEqual(side["frames"], 6)
            self.assertEqual(side["parse_errors"], 0)
            self.assertEqual(side["telemetry_level"], 2)
            self.assertEqual(side["drill"], 0)
            self.assertEqual(side["config_id"], "6C56A38F")
            self.assertEqual(side["source"], "host")
            self.assertEqual(side["configure"]["telemetry_level"], 2)
            side_path = Path(str(out) + ".json")
            self.assertEqual(json.loads(side_path.read_text()), side)

    def test_parse_errors_counted_in_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "bad.tlm"
            rec = TelemetryRecorder(out, meta={"source": "host"})
            bad = _mkline(["I", 1, 100])[:-2] + b"0\n"   # corrupt checksum
            rec.feed(_sample_stream() + bad)
            side = rec.finish()
            self.assertEqual(side["parse_errors"], 1)


if __name__ == "__main__":
    unittest.main()
