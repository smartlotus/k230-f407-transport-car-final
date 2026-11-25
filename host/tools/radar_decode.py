"""Radar protocol v6 capture decoder.

Reads a bidirectional radar UART capture in one of three forms and lists the
frames, the facts a reader can extract, and the named protocol checks:

    python -B -m host.tools.radar_decode --f407 f407_tx.bin --radar radar_tx.bin
    python -B -m host.tools.radar_decode --log capture.txt
    python -B -m host.tools.radar_decode --tlm run.tlm

`--f407/--radar` take raw byte streams per direction (no timestamps). `--log`
is text, one line per chunk: ``<milliseconds> <F|R> <hex>`` with blank lines
and ``#`` comments allowed. `--tlm` uses a telemetry record's R frames — the
bytes the car read from the radar per step — so only the radar direction is
available there.

Frames are split and parsed with host.ref.radar_v6 (the reference codec);
the good/bad counts match the firmware link_decoder_t counters. Exit code is
0 when no named check failed, 1 otherwise; checks the given input cannot
decide report "n/a".
"""
import argparse
import json
import sys

from host.ref import radar_v6 as v6

CHECKS = ("hello_answered", "protocol_6", "zone_selected", "persisted_read",
          "scan_acked", "grid_received", "locked_status")


# -- input ------------------------------------------------------------------
def chunks_binary(f407_path, radar_path):
    """[(None, dir, bytes)] for the raw two-file form."""
    out = []
    if f407_path is not None:
        with open(f407_path, "rb") as fh:
            out.append((None, "F", fh.read()))
    if radar_path is not None:
        with open(radar_path, "rb") as fh:
            out.append((None, "R", fh.read()))
    return out


def chunks_log(path):
    """[(ms, dir, bytes)] for the '<ms> <F|R> <hex>' text form."""
    out = []
    with open(path, "r", encoding="ascii") as fh:
        for lineno, line in enumerate(fh, 1):
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 3 or parts[1] not in ("F", "R"):
                raise ValueError("line %d: expected '<ms> <F|R> <hex>'" % lineno)
            out.append((int(parts[0]), parts[1], bytes.fromhex(parts[2])))
    return out


def chunks_tlm(path):
    """[(ms, 'R', bytes)] from a telemetry record's R frames."""
    from host.tools import telemetry as tlm
    with open(path, "rb") as fh:
        frames, _errors = tlm.parse_stream(fh.read())
    steps = tlm.frames_by_step(frames)
    out = []
    for step in sorted(steps):
        now = None
        for fr in steps[step]:
            if fr.type == "I":
                now = tlm.frame_dict(fr)["now_ms"]
        if now is None:
            now = step * 10
        for fr in steps[step]:
            if fr.type == "R":
                out.append((now, "R", tlm.frame_dict(fr)["data"]))
    return out


# -- analysis ---------------------------------------------------------------
def decode(chunks):
    """Split every chunk into frames; returns (events, good, bad).

    events: [(ms|None, dir, node, msg_type, seq, payload)] in wire order."""
    splitters = {"F": v6.Splitter(), "R": v6.Splitter()}
    events = []
    for ms, direction, data in chunks:
        for node, msg_type, seq, payload in splitters[direction].feed(data):
            events.append((ms, direction, node, msg_type, seq, payload))
    good = {d: splitters[d].good for d in splitters}
    bad = {d: splitters[d].bad for d in splitters}
    return events, good, bad


def _ack_for(events, index, command):
    """First EVT_ACK after `index` acknowledging `command` (any direction order)."""
    for ev in events[index + 1:]:
        if ev[3] == v6.EVT_ACK and ev[5][:1] == bytes([command]):
            return ev
    return None


def analyze(events, good, bad):
    """Facts + named check results for a decoded event list.

    Every event the radar emits is visible in the R direction, so all named
    checks are decided from R frames alone and report "n/a" only when there
    is no R data."""
    have_f = any(ev[1] == "F" for ev in events)
    have_r = any(ev[1] == "R" for ev in events)
    facts = {"good_frames": good, "bad_frames": bad}

    hellos = [ev for ev in events if ev[1] == "R" and ev[3] == v6.EVT_HELLO]
    hello_valid = [(i, v6.parse_hello(ev[5]))
                   for i, ev in enumerate(events)
                   if ev[1] == "R" and ev[3] == v6.EVT_HELLO]
    hello_valid = [(i, h) for i, h in hello_valid if h]
    first_hello = hello_valid[0][1] if hello_valid else None
    if first_hello:
        facts["firmware"] = "%d.%d" % first_hello["firmware"]
        facts["protocol"] = first_hello["protocol"]
        facts["hello_zone"] = first_hello["zone"]
        x, y, h = first_hello["pose"]
        facts["hello_pose"] = [x, y, round(h / 64.0, 2)]
        facts["node"] = hellos[0][2]

    persisted = None
    persisted_legal = False
    for ev in events:
        if ev[1] == "R" and ev[3] == v6.EVT_PERSISTED_STATE:
            parsed = v6.parse_persisted(ev[5])
            if parsed:
                persisted = parsed
                persisted_legal = True
    if persisted:
        facts["persisted_zone1"] = list(persisted["zone1"][:2]) + \
            [round(persisted["zone1"][2] / 64.0, 2)]
        facts["persisted_zone2"] = list(persisted["zone2"][:2]) + \
            [round(persisted["zone2"][2] / 64.0, 2)]
        facts["persisted_grids"] = persisted["grids"]

    grid_legal = False
    for ev in events:
        if ev[1] == "R" and ev[3] == v6.EVT_OBSTACLE_GRID:
            grid = v6.parse_grid(ev[5])
            if grid:
                grid_legal = True
                facts["grids"] = grid["grids"]
                facts["scan_sequence"] = grid["scan_sequence"]

    statuses = [v6.parse_status(ev[5]) for ev in events
                if ev[1] == "R" and ev[3] == v6.EVT_STATUS
                and v6.parse_status(ev[5])]
    if statuses:
        facts["status_codes"] = sorted({s["status"] for s in statuses})

    # heartbeat ACK: a CMD_HEARTBEAT answered by an EVT_ACK for command 0x02
    for i, ev in enumerate(events):
        if ev[3] == v6.CMD_HEARTBEAT:
            ack = _ack_for(events, i, v6.CMD_HEARTBEAT)
            facts["heartbeat_ack"] = bool(ack and ack[5][1] == 0)
            break
    else:
        facts["heartbeat_ack"] = None

    # idle EVT_STATUS period: non-running status frames only
    idle_ms = [ev[0] for ev in events
               if ev[3] == v6.EVT_STATUS and ev[0] is not None
               and v6.parse_status(ev[5]) and v6.parse_status(ev[5])["running"] == 0]
    if len(idle_ms) >= 2:
        gaps = [b - a for a, b in zip(idle_ms, idle_ms[1:])]
        facts["status_period_ms"] = min(gaps)

    # scan duration (R side): each accepted CMD_SINGLE_MEASURE -> next locked
    # EVT_STATUS. Works for --tlm where only the radar direction exists.
    durations = []
    for i, ev in enumerate(events):
        if ev[1] != "R" or ev[3] != v6.EVT_ACK or ev[0] is None:
            continue
        if len(ev[5]) < 2 or ev[5][0] != v6.CMD_SINGLE_MEASURE or ev[5][1] != 0:
            continue
        for ev2 in events[i + 1:]:
            if ev2[1] == "R" and ev2[3] == v6.EVT_STATUS:
                s = v6.parse_status(ev2[5])
                if s and s["status"] == v6.STATUS_LOCKED and ev2[0] is not None:
                    durations.append(ev2[0] - ev[0])
                    break
    if durations:
        facts["scan_ms"] = durations

    scan_acks = [ev for ev in events
                 if ev[1] == "R" and ev[3] == v6.EVT_ACK and
                 len(ev[5]) >= 2 and ev[5][0] == v6.CMD_SINGLE_MEASURE]

    checks = {}
    if not have_r:
        checks = {name_: "n/a" for name_ in CHECKS}
        return facts, checks

    # hello_answered: a valid EVT_HELLO exists; with F data also a CMD_HELLO.
    checks["hello_answered"] = bool(hello_valid) and (
        not have_f or
        any(ev[1] == "F" and ev[3] == v6.CMD_HELLO for ev in events))

    # protocol_6: a 13-byte EVT_HELLO exists and carries protocol byte 6.
    hellos13 = [ev for ev in hellos if len(ev[5]) == 13]
    checks["protocol_6"] = "n/a" if not hellos13 else \
        any(ev[5][2] == v6.VERSION for ev in hellos13)

    # zone_selected: a valid hello with zone 1/2. When a select command or its
    # ACK is visible, the LAST such ACK must be accepted and a later valid
    # hello must carry zone 1/2 - a select only sent, or refused, cannot pass.
    z12 = [(i, ev) for i, ev in enumerate(events)
           if ev[1] == "R" and ev[3] == v6.EVT_HELLO
           and (h := v6.parse_hello(ev[5])) and h["zone"] in (1, 2)]
    sel_cmds = [i for i, ev in enumerate(events)
                if ev[1] == "F" and ev[3] == v6.CMD_SELECT_ZONE]
    sel_acks = [(i, ev) for i, ev in enumerate(events)
                if ev[1] == "R" and ev[3] == v6.EVT_ACK
                and ev[5][:1] == bytes([v6.CMD_SELECT_ZONE])]
    ok = bool(z12)
    if sel_cmds or sel_acks:
        if not sel_acks:
            ok = False
        else:
            last_i, last_ack = sel_acks[-1]
            ok = (len(last_ack[5]) >= 2 and last_ack[5][1] == 0
                  and any(i > last_i for i, _ in z12))
    checks["zone_selected"] = ok

    checks["persisted_read"] = persisted_legal
    checks["scan_acked"] = any(len(ev[5]) >= 2 and ev[5][1] == 0
                             for ev in scan_acks)
    checks["grid_received"] = grid_legal
    checks["locked_status"] = any(s["status"] == v6.STATUS_LOCKED
                                for s in statuses)
    return facts, checks


def report(events, good, bad):
    """Text listing + facts + checks; returns the exit code."""
    for ms, direction, node, msg_type, seq, payload in events:
        stamp = ("%d " % ms) if ms is not None else "- "
        print("%s%s %s" % (stamp, direction, v6.describe(node, msg_type, seq, payload)))
    print("frames: F good=%d bad=%d | R good=%d bad=%d"
          % (good["F"], bad["F"], good["R"], bad["R"]))
    facts, checks = analyze(events, good, bad)
    for key in sorted(facts):
        print("%s: %s" % (key, facts[key]))
    failed = 0
    for name_ in CHECKS:
        result = checks.get(name_, "n/a")
        print("check %s: %s" % (name_, "pass" if result is True else
                                "fail" if result is False else "n/a"))
        if result is False:
            failed += 1
    return 1 if failed else 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog="host.tools.radar_decode",
                                     description=__doc__.splitlines()[0])
    src = parser.add_mutually_exclusive_group()
    src.add_argument("--log", help="text capture '<ms> <F|R> <hex>'")
    src.add_argument("--tlm", help="telemetry record (radar direction only)")
    parser.add_argument("--f407", help="raw bytes sent by the F407")
    parser.add_argument("--radar", help="raw bytes sent by the radar")
    parser.add_argument("--json", action="store_true", help="emit JSON")
    args = parser.parse_args(argv)
    if args.log is None and args.tlm is None and not (args.f407 or args.radar):
        parser.error("one of --log, --tlm or --f407/--radar is required")

    try:
        if args.log:
            chunks = chunks_log(args.log)
        elif args.tlm:
            chunks = chunks_tlm(args.tlm)
        else:
            chunks = chunks_binary(args.f407, args.radar)
    except (OSError, ValueError) as exc:
        print("radar_decode: %s" % exc, file=sys.stderr)
        return 2

    events, good, bad = decode(chunks)
    if args.json:
        facts, checks = analyze(events, good, bad)
        out = {"frames": [
            {"ms": ev[0], "dir": ev[1], "node": ev[2], "type": ev[3],
             "name": v6.name(ev[3]), "seq": ev[4], "payload": ev[5].hex()}
            for ev in events],
            "good_frames": good, "bad_frames": bad,
            "facts": facts, "checks": checks}
        print(json.dumps(out, indent=2, sort_keys=True))
        return 0 if not any(v is False for v in checks.values()) else 1
    return report(events, good, bad)


if __name__ == "__main__":
    raise SystemExit(main())
