"""Bench probe: run the real C radar client against a REAL radar.

    python -B -m host.tools.radar_probe --port PORT --zone 1 [--node 1]
        [--baud 115200] [--scans 2] [--idle-s 10] [--timeout-s 30]
        [--out capture.txt]

Safety: no motors are involved; the lidar will spin; every scan makes the
radar store its grid result in its own flash, so keep --scans small
(default 2).

The client is firmware/core/radar/Radar.c itself, driven through the shared
ctypes harness host.sim.kin.radar_client — this is meant to talk to the real
device before any firmware is flashed.
"""
import argparse
import sys
import time

from host.ref import radar_v6 as v6
from host.sim.kin import radar_client


def probe(port, client, clock_ms, sleep_ms, scans, idle_ms, timeout_ms,
          log=None, echo=None, poll_ms=10):
    """Drive the core client against the device behind `port`.

    Phases: (1) wait for READY (the first scan) or timeout_ms; (2) stay idle for
    idle_ms - the link must remain READY; (3) rescan until `scans` results are in
    (the first scan counts), each bounded by timeout_ms.  result["scans"] lists
    every accepted scan: the time it was requested, how long it took, its grids.
    """
    start = clock_ms()
    splitters = {"F": v6.Splitter(), "R": v6.Splitter()}
    result = {"ready": False, "states": [], "scans": [], "requested": scans,
              "idle_ok": False}

    def note_state(now):
        if not result["states"] or result["states"][-1][1] != client.state:
            result["states"].append((now - start, client.state))

    def cycle():
        now = clock_ms()
        client.step(now)
        sent = client.take()
        if sent:
            port.write(sent)
            if log is not None:
                log.write("%d F %s\n" % (now - start, bytes(sent).hex()))
                log.flush()
            if echo is not None:
                for frame in splitters["F"].feed(sent):
                    echo("%d F407->radar %s" % (now - start, v6.describe(*frame)))
        waiting = port.in_waiting
        if waiting:
            data = bytes(port.read(waiting))
            if data:
                if log is not None:
                    log.write("%d R %s\n" % (now - start, data.hex()))
                    log.flush()
                if echo is not None:
                    for frame in splitters["R"].feed(data):
                        echo("%d radar->F407 %s" % (now - start, v6.describe(*frame)))
                client.feed(data, now)
        note_state(now)
        sleep_ms(poll_ms)

    def finish():
        result.update(hello=client.hello, persisted=client.persisted,
                      failures=client.failures, link_drops=client.link_drops,
                      error=client.error, accepted=client.accepted,
                      rejected=client.rejected)
        return result

    def note_scan(requested_at):
        result["scans"].append({"ms": requested_at - start,
                                "duration_ms": clock_ms() - requested_at,
                                "grids": list(client.grids),
                                "scan_sequence": client.scan_sequence,
                                "overflow": client.scan_overflow})

    while client.state != "READY":
        if clock_ms() - start >= timeout_ms:
            return finish()
        cycle()
    result["ready"] = True
    # The first scan is timed from the moment the handshake reached SCAN.
    note_scan(start + next(ms for ms, name in reversed(result["states"]) if name == "SCAN"))

    result["idle_ok"] = True
    idle_end = clock_ms() + idle_ms
    while clock_ms() < idle_end:
        cycle()
        if client.state != "READY":
            result["idle_ok"] = False

    while len(result["scans"]) < scans:
        rescan_at = clock_ms()
        if not client.rescan(rescan_at):
            return finish()
        have = client.scans
        while client.scans == have:
            if clock_ms() - rescan_at >= timeout_ms:
                return finish()
            cycle()
        note_scan(rescan_at)
    return finish()


def result_ok(result):
    """The probe's exit condition: ready, idle kept, every scan landed."""
    return (result["ready"] and result["idle_ok"]
            and len(result["scans"]) == result["requested"])


def build_parser():
    parser = argparse.ArgumentParser(
        prog="host.tools.radar_probe",
        description="Drive the real C radar client against a real radar. "
                    "No motors are involved; the lidar will spin; every scan "
                    "stores its grid result in the radar's own flash, so keep "
                    "--scans small (default 2).")
    parser.add_argument("--port", required=True, help="serial port on the radar's UART")
    parser.add_argument("--zone", type=int, required=True, choices=(1, 2),
                        help="session zone the client selects")
    parser.add_argument("--node", type=int, default=1, help="client node address")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--scans", type=int, default=2,
                        help="grid scans in total, the first one included "
                             "(each stores into the radar's flash)")
    parser.add_argument("--idle-s", type=float, default=10, dest="idle_s",
                        help="idle phase between READY and the rescans, seconds")
    parser.add_argument("--timeout-s", type=float, default=30, dest="timeout_s",
                        help="per-phase timeout, seconds")
    parser.add_argument("--out",
                        help="capture file '<ms> <F|R> <hex>' "
                             "(default radar-probe-<timestamp>.txt)")
    return parser


def _summary(result):
    print("states: %s" % ", ".join("%s@%dms" % (s, ms) for ms, s in result["states"]))
    hello = result.get("hello")
    if hello:
        print("hello: firmware %d.%d, zone %d, pose %s, max_points %d"
              % (hello["firmware"][0], hello["firmware"][1], hello["zone"],
                 hello["pose"], hello["max_points"]))
    persisted = result.get("persisted")
    if persisted:
        print("persisted: record %d, source zone %d, zone1 %s, zone2 %s"
              % (persisted["record_sequence"], persisted["source_zone"],
                 persisted["zone1"], persisted["zone2"]))
    for index, scan in enumerate(result["scans"]):
        print("scan %d: at %d ms, %d ms, grids %s, sequence %d, overflow %d"
              % (index + 1, scan["ms"], scan["duration_ms"], scan["grids"],
                 scan["scan_sequence"], scan["overflow"]))
    print("ready=%s idle_ok=%s failures=%d link_drops=%d error=%s"
          % (result["ready"], result["idle_ok"], result.get("failures", 0),
             result.get("link_drops", 0), result.get("error")))
    print("frames: accepted=%d rejected=%d"
          % (result.get("accepted", 0), result.get("rejected", 0)))


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        import serial
    except ImportError:
        print("radar_probe: pyserial is required (pip install pyserial)", file=sys.stderr)
        return 2

    out_path = args.out or "radar-probe-%s.txt" % time.strftime("%Y%m%d-%H%M%S")
    clock_ms = lambda: int(time.monotonic() * 1000)
    client = radar_client.CoreClient(zone=args.zone, node=args.node,
                                     start_ms=clock_ms())
    if not client.begun:
        print("radar_probe: node must be 1..254", file=sys.stderr)
        return 2
    result = {"ready": False, "states": [], "scans": [], "requested": args.scans,
              "idle_ok": False}
    with open(out_path, "w", encoding="ascii") as log:
        try:
            with serial.Serial(args.port, args.baud, timeout=0) as port:
                result = probe(port, client, clock_ms,
                               sleep_ms=lambda ms: time.sleep(ms / 1000.0),
                               scans=args.scans, idle_ms=int(args.idle_s * 1000),
                               timeout_ms=int(args.timeout_s * 1000),
                               log=log, echo=print)
        except KeyboardInterrupt:
            print("radar_probe: interrupted")
        except serial.SerialException as exc:
            print("radar_probe: %s" % exc, file=sys.stderr)
            return 2
    _summary(result)
    from host.tools import radar_decode as rd
    try:
        events, good, bad = rd.decode(rd.chunks_log(out_path))
    except (OSError, ValueError) as exc:
        print("radar_probe: %s" % exc, file=sys.stderr)
        return 2
    code = rd.report(events, good, bad)
    return code if result_ok(result) and code == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
