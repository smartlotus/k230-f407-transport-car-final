"""Telemetry recorder: raw .tlm capture plus a JSON sidecar.

Two layers, per the M1-7 brief: TelemetryRecorder does byte-stream -> file +
sidecar work and is drivable from in-memory bytes in tests; the CLI adds the
pyserial read loop on top.

    python -B -m host.tools.telemetry_recorder --port /dev/cu.usbserial \
        --baud 460800 --out run.tlm [--seconds 60] [--source board]
"""
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

from host.tools import telemetry as tlm


def git_commit(root=None):
    try:
        out = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=root or Path(__file__).resolve().parents[2],
            capture_output=True, text=True, timeout=10)
        return out.stdout.strip() if out.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


class TelemetryRecorder:
    """Append raw telemetry bytes to a .tlm file; finish() writes the sidecar.

    meta seeds the sidecar: source, configure, scenario, port/baud, ... The
    recorder fills in commit, config_id (from the first H frame), bytes and
    sha256 itself.
    """

    def __init__(self, out_path, meta=None):
        self.out_path = Path(out_path)
        self.meta = dict(meta or {})
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = open(self.out_path, "wb")
        self.bytes_written = 0
        self._head = bytearray()   # enough bytes to find the first H frame

    def feed(self, data):
        data = bytes(data)
        if not data:
            return
        self._fh.write(data)
        self.bytes_written += len(data)
        if len(self._head) < 4096:
            self._head += data[:4096 - len(self._head)]

    def finish(self):
        self._fh.close()
        data = self.out_path.read_bytes()
        frames, errors = tlm.parse_stream(data)
        h = next((f for f in frames if f.type == "H"), None)
        sidecar = dict(self.meta)
        sidecar.update({
            "commit": git_commit(),
            "config_id": tlm.frame_dict(h).get("config_id") if h else None,
            "telemetry_level": tlm.frame_dict(h).get("level") if h else None,
            "drill": tlm.frame_dict(h).get("drill") if h else None,
            "source": sidecar.get("source", "board"),
            "bytes": len(data),
            "sha256": hashlib.sha256(data).hexdigest(),
            "frames": len(frames),
            "parse_errors": len(errors),
        })
        side_path = self.out_path.with_name(self.out_path.name + ".json")
        side_path.write_text(json.dumps(sidecar, indent=2, sort_keys=True) + "\n")
        return sidecar


def record_serial(port, baud, out_path, seconds=None, meta=None,
                  clock=time.monotonic):
    """pyserial capture loop; returns the sidecar dict."""
    try:
        import serial  # noqa: F401
    except ImportError:
        print("telemetry_recorder: pyserial is required for --port "
              "(pip install pyserial)", file=sys.stderr)
        return None
    import serial
    rec = TelemetryRecorder(out_path, meta)
    deadline = clock() + seconds if seconds else None
    try:
        with serial.Serial(port, baud, timeout=0.2) as ser:
            while True:
                chunk = ser.read(4096)
                if chunk:
                    rec.feed(chunk)
                if deadline is not None and clock() >= deadline:
                    break
                if seconds is None and not chunk:
                    # No timeout given: run until interrupted.
                    pass
    except KeyboardInterrupt:
        pass
    return rec.finish()


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(
        prog="host.tools.telemetry_recorder",
        description="Record a telemetry UART stream to .tlm + .tlm.json")
    parser.add_argument("--port", required=True, help="serial port device")
    parser.add_argument("--baud", type=int, default=460800)
    parser.add_argument("--out", required=True, help="output .tlm path")
    parser.add_argument("--seconds", type=float, default=None,
                        help="stop after N seconds (default: until Ctrl-C)")
    parser.add_argument("--source", default="board",
                        help="sidecar source tag (host|board)")
    args = parser.parse_args(argv)
    meta = {"source": args.source, "port": args.port, "baud": args.baud}
    sidecar = record_serial(args.port, args.baud, args.out,
                            seconds=args.seconds, meta=meta)
    if sidecar is None:
        return 2
    print("recorded %d bytes -> %s (%d frames)" %
          (sidecar["bytes"], args.out, sidecar["frames"]))
    print("sidecar: %s" % (args.out + ".json"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
