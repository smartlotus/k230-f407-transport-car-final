"""Bench tool: run the C Yahboom IMU parser on a live serial stream.

    python -B -m host.tools.imu_probe --port PORT [--baud N | --scan-baud]
                                    [--seconds 20] [--out imu.bin] [--turn]
    python -B -m host.tools.imu_probe --replay imu.bin

Reports group rate, checksum and incomplete counts, at-rest mean/stddev of each
gyro axis and the accelerometer norm. --scan-baud tries common bauds for 2 s
each. --turn asks for a 90 deg counter-clockwise rotation and reports the
integrated angle per axis (which axis and sign is yaw). No motors involved.
"""
import math
import sys
import time

BAUDS = (9600, 115200, 230400, 460800, 921600)
_GYRO_SCALE = 2000.0 * math.pi / 180.0


def _ms():
    return time.monotonic() * 1000.0


def _sleep(ms):
    time.sleep(ms / 1000.0)


def feed_stream(imu, port, clock_ms, sleep_ms, seconds, stopped=0, out=None):
    """Read `port` for `seconds`, feed each chunk to the C parser. Returns the
    parser stats dict."""
    t0 = clock_ms()
    while clock_ms() - t0 < seconds * 1000.0:
        n = port.in_waiting
        if n:
            data = port.read(n)
            now = int(clock_ms())
            imu.feed(data, now, stopped)
            if out is not None:
                out.write(data)
        else:
            sleep_ms(1)
    return imu.stats()


def summarize(samples):
    """mean/stddev per gyro axis + accel norm over collected (gyro,accel) samples."""
    if not samples:
        return None
    axes = list(zip(*(s[0] for s in samples)))
    norms = [math.sqrt(sum(v * v for v in s[1])) for s in samples]
    def ms(vals):
        m = sum(vals) / len(vals)
        return m, math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals))
    return {"gyro": [ms(a) for a in axes], "accel_norm": ms(norms)}


def probe(port, imu, seconds, clock_ms=_ms, sleep_ms=_sleep, stopped=0,
          out=None, sample_ms=50):
    """Collect stats + a sample series; returns a result dict."""
    t0 = clock_ms()
    samples = []
    next_s = t0
    while clock_ms() - t0 < seconds * 1000.0:
        n = port.in_waiting
        if n:
            data = port.read(n)
            now = int(clock_ms())
            imu.feed(data, now, stopped)
            if out is not None:
                out.write(data)
        now = int(clock_ms())
        if now >= next_s:
            s = imu.stats()
            samples.append((s["gyro"], s["accel"]))
            next_s = now + sample_ms
        sleep_ms(1)
    stats = imu.stats()
    return {"stats": stats, "samples": samples,
            "summary": summarize(samples[4:] if len(samples) > 8 else samples)}


def scan_baud(open_port, bauds, seconds, imu_factory, clock_ms=_ms,
              sleep_ms=_sleep, echo=print):
    """open_port(baud) -> fresh port; imu_factory() -> fresh ImuClient."""
    found = []
    for baud in bauds:
        port = open_port(baud)
        imu = imu_factory()
        stats = feed_stream(imu, port, clock_ms, sleep_ms, seconds)
        echo("%6d baud: groups=%d bad_checksum=%d incomplete=%d"
             % (baud, stats["groups"], stats["bad_checksum"], stats["incomplete"]))
        if stats["groups"]:
            found.append(baud)
    return found


def turn(port, imu, seconds, clock_ms=_ms, sleep_ms=_sleep, echo=print):
    """Operator rotates the car ~90 deg CCW; integrate each gyro axis."""
    echo("rotate the car 90 degrees counter-clockwise during the next %g s" % seconds)
    t0 = clock_ms()
    integ = [0.0, 0.0, 0.0]
    last = t0
    while clock_ms() - t0 < seconds * 1000.0:
        n = port.in_waiting
        if n:
            data = port.read(n)
            imu.feed(data, int(clock_ms()), 0)
            s = imu.stats()
            now = clock_ms()
            dt = (now - last) / 1000.0
            last = now
            for i in range(3):
                integ[i] += s["gyro"][i] * dt
        else:
            sleep_ms(1)
    deg = [math.degrees(v) for v in integ]
    for i, d in enumerate(deg):
        echo("axis %d integrated %+7.1f deg" % (i, d))
    yaw = max(range(3), key=lambda i: abs(deg[i]))
    echo("yaw axis: %d, sign %s" % (yaw, "+" if deg[yaw] >= 0 else "-"))
    return deg


def _report(result):
    s = result["stats"]
    print("groups=%d bad_checksum=%d incomplete=%d"
          % (s["groups"], s["bad_checksum"], s["incomplete"]))
    summ = result.get("summary")
    if summ:
        for i, (m, sd) in enumerate(summ["gyro"]):
            print("gyro axis %d: mean %+.4f std %.4f rad/s" % (i, m, sd))
        m, sd = summ["accel_norm"]
        print("accel norm: mean %.3f std %.3f m/s^2" % (m, sd))
    return 0 if s["groups"] else 1


def main(argv=None):
    import argparse
    p = argparse.ArgumentParser(
        prog="imu_probe",
        description="Yahboom IMU bench probe (no motors involved).")
    p.add_argument("--port")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--scan-baud", action="store_true")
    p.add_argument("--seconds", type=float, default=20)
    p.add_argument("--out", default=None, help="record the raw stream to this file")
    p.add_argument("--turn", action="store_true",
                   help="integrate each gyro axis over a manual 90 deg turn")
    p.add_argument("--replay", default=None, help="rerun a saved stream instead of a port")
    args = p.parse_args(argv)

    from host.sim.kin.imu_client import ImuClient

    if args.replay:
        imu = ImuClient()
        data = open(args.replay, "rb").read()
        # byte-time accounting at the recorded baud: one byte per 10 bit-times
        byte_ms = 10000.0 / args.baud
        for i in range(0, len(data), 64):
            imu.feed(data[i:i + 64], int(i * byte_ms))
        return _report({"stats": imu.stats(), "summary": None, "samples": []})

    try:
        import serial
    except ImportError:
        print("pyserial is required: pip install pyserial", file=sys.stderr)
        return 2
    try:
        if args.scan_baud:
            def open_port(baud):
                return serial.Serial(args.port, baud, timeout=0)
            found = scan_baud(open_port, BAUDS, 2.0, ImuClient)
            print("valid groups at: %s" % (found or "none"))
            return 0 if found else 1
        port = serial.Serial(args.port, args.baud, timeout=0)
    except Exception as exc:
        print("cannot open %s: %s" % (args.port, exc), file=sys.stderr)
        return 2
    out = open(args.out, "wb") if args.out else None
    try:
        imu = ImuClient()
        if args.turn:
            turn(port, imu, args.seconds)
        result = probe(port, imu, args.seconds, out=out)
        return _report(result)
    finally:
        if out:
            out.close()
        port.close()


if __name__ == "__main__":
    raise SystemExit(main())
