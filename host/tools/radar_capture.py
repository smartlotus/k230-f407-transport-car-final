"""Listen-only radar wire capture for the bench (runbook H8).

    python -B -m host.tools.radar_capture --f407 PORT_A --radar PORT_B \
        --out capture.txt [--baud 115200] [--seconds N]

PORT_A's RX is on the F407's TX line, PORT_B's RX on the radar's TX line.
Either adapter may be omitted to record a single direction.  capture() is a
plain loop over port-like objects so tests run without hardware; main() adds
pyserial and then runs the host.tools.radar_decode analysis on the result.
"""
import argparse
import sys
import time

from host.tools import radar_decode as rd


def capture_once(ports, out, now, start_ms):
    """Drain whatever waits on both ports; one line '<ms> <F|R> <hex>' per read."""
    counts = {"F": 0, "R": 0}
    for direction in ("F", "R"):
        port = ports.get(direction)
        if port is None:
            continue
        waiting = port.in_waiting
        if not waiting:
            continue
        data = bytes(port.read(waiting))
        if not data:
            continue
        counts[direction] += len(data)
        out.write("%d %s %s\n" % (now - start_ms, direction, data.hex()))
        out.flush()
    return counts


def capture(ports, out, clock_ms, stop, poll_s=0.002):
    """Read both ports until stop(); returns {"F": bytes, "R": bytes}."""
    start = clock_ms()
    totals = {"F": 0, "R": 0}
    while not stop():
        got = capture_once(ports, out, clock_ms(), start)
        totals["F"] += got["F"]
        totals["R"] += got["R"]
        if not (got["F"] or got["R"]):
            time.sleep(poll_s)
    return totals


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="host.tools.radar_capture",
        description="Listen-only capture of the F407<->radar link into a text log")
    parser.add_argument("--f407", help="serial port whose RX sits on the F407 TX line")
    parser.add_argument("--radar", help="serial port whose RX sits on the radar TX line")
    parser.add_argument("--out", required=True, help="capture file '<ms> <F|R> <hex>'")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=None,
                        help="stop after N seconds (default: until Ctrl-C)")
    args = parser.parse_args(argv)
    if not (args.f407 or args.radar):
        parser.error("at least one of --f407/--radar is required")

    try:
        import serial
    except ImportError:
        print("radar_capture: pyserial is required (pip install pyserial)",
              file=sys.stderr)
        return 2

    clock_ms = lambda: int(time.monotonic() * 1000)
    deadline = clock_ms() + args.seconds * 1000 if args.seconds else None
    ports = {"F": serial.Serial(args.f407, args.baud, timeout=0) if args.f407 else None,
             "R": serial.Serial(args.radar, args.baud, timeout=0) if args.radar else None}
    totals = {"F": 0, "R": 0}
    try:
        with open(args.out, "w", encoding="ascii") as out:
            totals = capture(ports, out, clock_ms,
                             stop=lambda: deadline is not None and clock_ms() >= deadline)
    except KeyboardInterrupt:
        print("radar_capture: interrupted")
    finally:
        for port in ports.values():
            if port is not None:
                port.close()
    print("captured: F %d bytes | R %d bytes -> %s" % (totals["F"], totals["R"], args.out))
    try:
        chunks = rd.chunks_log(args.out)
    except (OSError, ValueError) as exc:
        print("radar_capture: %s" % exc, file=sys.stderr)
        return 2
    events, good, bad = rd.decode(chunks)
    return rd.report(events, good, bad)


if __name__ == "__main__":
    raise SystemExit(main())
