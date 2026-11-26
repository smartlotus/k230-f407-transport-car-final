"""Bench tool: talk to the ZDT wheel bus over a USB-serial adapter.

Subcommands:
    scan   --addresses 1-8 : read version/position/flags/params per address (no motion frames)
    info   --address N     : same, one address
    watch  --addresses 1-4 --seconds 10 : poll positions, print counts and turns
    jog    --address N --rpm 30 --seconds 1 --i-am-present : one motor turns
    drive  --rpm 30 --seconds 2 --i-am-present : all four wheels via the car's C driver

Commands that move a motor (jog, drive) refuse to run without --i-am-present
and are capped at 120 rpm / 5 s. The wheels must be off the ground.
The optional log file gets "<ms> <T|R> <hex>" per chunk.
"""
import sys
import time

VERSION = bytes([0x1F])
POSITION = bytes([0x36])
FLAGS = bytes([0x3A])
PARAMS = bytes([0x42, 0x6C])

COUNTS_PER_REV = 65536.0


def _ms():
    return time.monotonic() * 1000.0


def _sleep(ms):
    time.sleep(ms / 1000.0)


def frame(command, address):
    return bytes([address]) + command + bytes([0x6B])


def speed_frame(address, rpm, accel=0, sync=0):
    rpm = max(-3000.0, min(3000.0, float(rpm)))
    mag = int(abs(rpm) + 0.5)
    return bytes([address, 0xF6, 1 if rpm >= 0 else 0,
                  mag >> 8, mag & 0xFF, accel, sync, 0x6B])


def stop_frame(address, sync=0):
    return bytes([address, 0xFE, 0x98, sync, 0x6B])


def _send(port, data, now_ms, log):
    if data:
        port.write(data)
        if log is not None:
            log.write("%d T %s\n" % (int(now_ms), data.hex()))


def _read_all(port, now_ms, log):
    n = port.in_waiting
    if not n:
        return b""
    data = port.read(n)
    if data and log is not None:
        log.write("%d R %s\n" % (int(now_ms), data.hex()))
    return data


def exchange(port, request, clock_ms=_ms, sleep_ms=_sleep, timeout_ms=80,
             idle_gap_ms=8, log=None):
    """Send one request, collect bytes until a short idle gap; returns bytes."""
    t0 = clock_ms()
    _send(port, request, t0, log)
    out = bytearray()
    while clock_ms() - t0 < timeout_ms:
        chunk = _read_all(port, clock_ms(), log)
        if chunk:
            out += chunk
            last = clock_ms()
            while clock_ms() - last < idle_gap_ms:
                more = _read_all(port, clock_ms(), log)
                if more:
                    out += more
                    last = clock_ms()
                else:
                    sleep_ms(1)
            break
        sleep_ms(1)
    return bytes(out)


def _counts(reply):
    """addr 36 sign p3 p2 p1 p0 6B -> signed counts (big-endian, sign flag)."""
    mag = int.from_bytes(reply[3:7], "big")
    return -mag if reply[2] == 1 else mag


def describe(address, reply):
    """Best-effort decode of one reply; unknown answers print as raw hex."""
    if len(reply) < 2 or reply[0] != address:
        return "hex=" + reply.hex()
    cmd = reply[1]
    if cmd == 0x36 and len(reply) == 8:
        counts = _counts(reply)
        return "position counts=%d turns=%.3f" % (counts, counts / COUNTS_PER_REV)
    if cmd == 0x3A and len(reply) >= 4:
        f = reply[2]
        flags = [n for i, n in enumerate(("enabled", "in-position", "stalled",
                                          "stall-protected")) if f & (1 << i)]
        return "flags 0x%02X %s" % (f, ",".join(flags) or "-")
    if cmd == 0x1F and len(reply) == 7:
        return "firmware=%d.%d hardware=%d.%d" % tuple(reply[2:6])
    if reply[1] == 0x00 and len(reply) >= 3:
        return "error 0x%02X hex=%s" % (reply[2], reply.hex())
    if len(reply) >= 3 and reply[2] == 0x02:
        return "ack hex=" + reply.hex()
    return "hex=" + reply.hex()


def scan(port, addresses, clock_ms=_ms, sleep_ms=_sleep, log=None, echo=print):
    """Read version, position, flags, parameters per address. No motion frames."""
    answered = []
    for addr in addresses:
        echo("address %d:" % addr)
        got = False
        for name, req in (("version", VERSION), ("position", POSITION),
                          ("flags", FLAGS), ("params", PARAMS)):
            reply = exchange(port, frame(req, addr), clock_ms, sleep_ms, log=log)
            if reply:
                got = True
                echo("  %-8s %s" % (name, describe(addr, reply)))
            else:
                echo("  %-8s (no answer)" % name)
        if got:
            answered.append(addr)
    return answered


def watch(port, addresses, seconds, clock_ms=_ms, sleep_ms=_sleep,
          poll_ms=100, log=None, echo=print):
    """Poll positions; prints counts/turns and the per-address difference."""
    t0 = clock_ms()
    first = {}
    while clock_ms() - t0 < seconds * 1000.0:
        line = []
        for addr in addresses:
            reply = exchange(port, frame(POSITION, addr), clock_ms, sleep_ms,
                             timeout_ms=60, log=log)
            if len(reply) == 8 and reply[0] == addr and reply[1] == 0x36:
                counts = _counts(reply)
                first.setdefault(addr, counts)
                line.append("%d:%d(%.2f turns)" % (addr, counts,
                                                   counts / COUNTS_PER_REV))
            else:
                line.append("%d:-" % addr)
        echo("  " + "  ".join(line))
        sleep_ms(poll_ms)
    last = {}
    for addr in addresses:
        reply = exchange(port, frame(POSITION, addr), clock_ms, sleep_ms,
                         timeout_ms=60, log=log)
        if len(reply) == 8 and reply[0] == addr:
            last[addr] = _counts(reply)
    for addr in addresses:
        if addr in first and addr in last:
            delta = last[addr] - first[addr]
            echo("address %d: %+d counts (%.3f turns)"
                 % (addr, delta, delta / COUNTS_PER_REV))
    return {a: last[a] - first[a] for a in addresses
            if a in first and a in last}


def jog(port, address, rpm, seconds, clock_ms=_ms, sleep_ms=_sleep,
        log=None, echo=print):
    """One motor: positions, speed frame, wait, zero-speed + stop, positions."""
    before = exchange(port, frame(POSITION, address), clock_ms, sleep_ms, log=log)
    t0 = clock_ms()
    try:
        _send(port, speed_frame(address, rpm), clock_ms(), log)
        while clock_ms() - t0 < seconds * 1000.0:
            sleep_ms(10)
    except KeyboardInterrupt:
        pass
    finally:
        _send(port, speed_frame(address, 0), clock_ms(), log)
        _send(port, stop_frame(address), clock_ms(), log)
    after = exchange(port, frame(POSITION, address), clock_ms, sleep_ms, log=log)
    delta = None
    if len(before) == 8 and len(after) == 8:
        delta = _counts(after) - _counts(before)
        measured = delta * 60000.0 / (COUNTS_PER_REV * max(1.0, clock_ms() - t0))
        echo("moved %+d counts (%.3f turns), measured %.1f rpm %s"
             % (delta, delta / COUNTS_PER_REV, abs(measured),
                "forward" if delta >= 0 else "backward"))
    return delta


def drive(port, rpm, seconds, clock_ms=_ms, sleep_ms=_sleep, addresses=(1, 2, 3, 4),
          signs=(1, -1, 1, -1), ack=0, log=None, echo=print):
    """Run the car's C driver on a 1 ms loop; report bus stats and measured rpm.

    `signs` is the vehicle.wheels.sign table (wheel-forward -> motor-forward);
    the driver works in the motor frame, so the probe applies it on the way in
    and back on the way out."""
    from host.sim.kin.zdt_client import ZdtDriver
    driver = ZdtDriver(now_ms=int(clock_ms()), address=tuple(addresses), ack=ack)
    driver.set_rpm([float(rpm) * float(signs[i]) for i in range(4)])
    t0 = clock_ms()
    next_ms = int(t0)
    try:
        while clock_ms() - t0 < seconds * 1000.0:
            now = int(clock_ms())
            rx = _read_all(port, now, log)
            tx = driver.step(now, rx)
            _send(port, tx, now, log)
            next_ms += 1
            delay = next_ms - clock_ms()
            if delay > 0:
                sleep_ms(delay)
            else:
                sleep_ms(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        # Direct, driver-independent stop: a zero-speed frame (sync 0, the
        # LEGACY-confirmed layout) and a stop frame to every address.
        for a in addresses:
            _send(port, speed_frame(a, 0), clock_ms(), log)
        for a in addresses:
            _send(port, stop_frame(a), clock_ms(), log)
        driver.set_rpm([0.0] * 4)
        stop_at = clock_ms() + 1500
        while clock_ms() < stop_at:
            now = int(clock_ms())
            rx = _read_all(port, now, log)
            tx = driver.step(now, rx)
            _send(port, tx, now, log)
            sleep_ms(1)
    stats = driver.stats()
    sample = driver.read()
    echo("cycles=%d overruns=%d timeouts=%d stray=%d replies=%d errors=%d"
         % (stats["cycles"], stats["overruns"], stats["timeouts"],
            stats["stray"], stats["replies"], stats["errors"]))
    echo("note: through a USB serial adapter a round takes longer than its 10 ms period, so "
         "overruns are expected here; round timing is judged on the F407, not from a PC")
    if sample:
        wheel = [sample["pulses"][i] * signs[i] for i in range(4)]
        echo("feedback set at %d ms, wheel-frame pulses=%s"
             % (sample["ms"], wheel))
    return {"stats": stats, "sample": sample}


def _addresses(text):
    text = str(text).strip()
    if "-" in text:
        a, _, b = text.partition("-")
        return list(range(int(a), int(b) + 1))
    return [int(v) for v in text.split(",") if v != ""]


def _need_present(args, max_seconds=5.0):
    if not args.i_am_present:
        return "refused: pass --i-am-present (motors move; wheels must be off the ground)"
    if args.rpm is not None and abs(args.rpm) > 120:
        return "refused: rpm above 120"
    if args.seconds is not None and args.seconds > max_seconds:
        return "refused: --seconds above %g" % max_seconds
    return None


def main(argv=None):
    import argparse
    p = argparse.ArgumentParser(
        prog="zdt_probe",
        description="ZDT wheel-bus bench probe. scan/info/watch never move a "
                    "motor; jog and drive DO -- a person must be present and the "
                    "wheels must be off the ground.")
    p.add_argument("--port", required=True)
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--out", default=None, help="log file: '<ms> <T|R> <hex>' per chunk")
    sub = p.add_subparsers(dest="command", required=True)
    s = sub.add_parser("scan"); s.add_argument("--addresses", default="1-8")
    s = sub.add_parser("info"); s.add_argument("--address", type=int, required=True)
    s = sub.add_parser("watch")
    s.add_argument("--addresses", default="1-4"); s.add_argument("--seconds", type=float, default=10)
    for name in ("jog", "drive"):
        s = sub.add_parser(name)
        s.add_argument("--rpm", type=float, default=30)
        s.add_argument("--seconds", type=float, default=1 if name == "jog" else 2)
        s.add_argument("--i-am-present", action="store_true")
        if name == "jog":
            s.add_argument("--address", type=int, required=True)
        else:
            s.add_argument("--addresses", default="1,2,3,4")
            s.add_argument("--signs", default="1,-1,1,-1")
            s.add_argument("--ack", type=int, default=0, choices=(0, 1))
    args = p.parse_args(argv)
    try:
        import serial
    except ImportError:
        print("pyserial is required: pip install pyserial", file=sys.stderr)
        return 2
    try:
        port = serial.Serial(args.port, args.baud, timeout=0)
    except Exception as exc:
        print("cannot open %s: %s" % (args.port, exc), file=sys.stderr)
        return 2
    log = open(args.out, "w") if args.out else None
    try:
        if args.command == "scan":
            answered = scan(port, _addresses(args.addresses), log=log)
            ok = bool(answered)
        elif args.command == "info":
            answered = scan(port, [args.address], log=log)
            ok = bool(answered)
        elif args.command == "watch":
            watch(port, _addresses(args.addresses), args.seconds, log=log)
            ok = True
        elif args.command == "jog":
            refuse = _need_present(args)
            if refuse:
                print(refuse, file=sys.stderr)
                return 2
            ok = jog(port, args.address, args.rpm, args.seconds, log=log) is not None
        else:
            refuse = _need_present(args)
            if refuse:
                print(refuse, file=sys.stderr)
                return 2
            result = drive(port, args.rpm, args.seconds, log=log,
                           addresses=tuple(_addresses(args.addresses)),
                           signs=tuple(int(v) for v in args.signs.split(",")),
                           ack=args.ack)
            ok = result["stats"]["replies"] > 0
        return 0 if ok else 1
    finally:
        if log:
            log.close()
        port.close()


if __name__ == "__main__":
    raise SystemExit(main())
