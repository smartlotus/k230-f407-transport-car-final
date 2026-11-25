"""Bench radar simulator: the PC plays the radar for an F407 over one serial port.

    python -B -m host.tools.radar_sim --port PORT [--baud 115200] [--grids 3,7]
        [--scan-ms 1400] [--zone 0] [--heartbeat-ack] [--status-period-ms N]
        [--log capture.txt]

The device behaviour comes from host.sim.kin.radar_peer.RadarPeer — the same
model the test rigs use.  serve_once() is a single loop iteration so tests can
interleave it with the core client on a virtual clock; serve() loops it.
"""
import argparse
import sys
import time

from host.ref import radar_v6 as v6
from host.sim.kin.radar_peer import RadarPeer


def parse_grids(text):
    """'3,7' -> [3, 7], '' -> []; ids must be 0..24."""
    if not text.strip():
        return []
    try:
        grids = [int(part) for part in text.split(",")]
    except ValueError:
        raise argparse.ArgumentTypeError("--grids expects comma-separated grid ids")
    if any(grid < 0 or grid > 24 for grid in grids):
        raise argparse.ArgumentTypeError("grid ids must be 0..24")
    return grids


def serve_once(port, peer, now, log=None, log_start_ms=0, echo=None, seen=None):
    """One iteration: drain the port into the peer, write its answer.

    `log` receives '<ms> <F|R> <hex>' lines (F = bytes from the F407, R = bytes
    sent back).  `seen` is a one-element cursor into peer.log so `echo` is
    called with describe() for every new frame in both directions.
    """
    waiting = port.in_waiting
    if waiting:
        data = bytes(port.read(waiting))
        if data:
            if log is not None:
                log.write("%d F %s\n" % (now - log_start_ms, data.hex()))
                log.flush()
            peer.feed(data)
    answer = peer.poll(now)
    if answer:
        port.write(answer)
        if log is not None:
            log.write("%d R %s\n" % (now - log_start_ms, bytes(answer).hex()))
            log.flush()
    if echo is not None and seen is not None:
        for entry in peer.log[seen[0]:]:
            ms, who, node, msg_type, sequence, payload = entry
            prefix = "F407->radar" if who == "car" else "radar->F407"
            echo("%d %s %s" % (ms, prefix, v6.describe(node, msg_type, sequence, payload)))
        seen[0] = len(peer.log)


def serve(port, peer, clock_ms, stop, log=None, echo=None, poll_s=0.002):
    """Serve until stop(); returns total bytes relayed (read, written)."""
    start = clock_ms()
    seen = [0]
    totals = [0, 0]
    while not stop():
        waiting = port.in_waiting
        totals[0] += waiting
        serve_once(port, peer, clock_ms(), log=log, log_start_ms=start,
                   echo=echo, seen=seen)
        if not waiting:
            time.sleep(poll_s)
    return tuple(totals)


def build_parser():
    parser = argparse.ArgumentParser(
        prog="host.tools.radar_sim",
        description="Play the radar side of the v6 link for an F407 on the bench")
    parser.add_argument("--port", required=True, help="serial port connected to the F407")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--grids", type=parse_grids, default=[3],
                        help="comma-separated grid ids the scans report ('' = none)")
    parser.add_argument("--scan-ms", type=int, default=0, dest="scan_ms",
                        help="duration of the 14-turn grid scan in ms")
    parser.add_argument("--zone", type=int, default=0,
                        help="zone the device reports before CMD_SELECT_ZONE")
    parser.add_argument("--heartbeat-ack", action="store_true",
                        help="answer CMD_HEARTBEAT with an ACK")
    parser.add_argument("--status-period-ms", type=int, default=0, dest="status_period_ms",
                        help="idle EVT_STATUS period; 0 sends none")
    parser.add_argument("--log", help="also write the wire log '<ms> <F|R> <hex>'")
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        import serial
    except ImportError:
        print("radar_sim: pyserial is required (pip install pyserial)", file=sys.stderr)
        return 2

    peer = RadarPeer(grids=args.grids, scan_ms=args.scan_ms, boot_zone=args.zone,
                     heartbeat_ack=args.heartbeat_ack,
                     status_period_ms=args.status_period_ms)
    clock_ms = lambda: int(time.monotonic() * 1000)
    log_fh = open(args.log, "w", encoding="ascii") if args.log else None
    try:
        with serial.Serial(args.port, args.baud, timeout=0) as port:
            serve(port, peer, clock_ms, stop=lambda: False,
                  log=log_fh, echo=print)
    except KeyboardInterrupt:
        print("radar_sim: stopped (%d frames decoded)" % len(peer.log))
    finally:
        if log_fh is not None:
            log_fh.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
