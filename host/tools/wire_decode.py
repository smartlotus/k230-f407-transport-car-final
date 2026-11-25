"""Decode captured UART bytes of the F407-K230 link and summarise the conversation.

    python -B -m host.tools.wire_decode --protocol v2 --f407 f407_tx.bin --k230 k230_tx.bin

Each capture holds the raw bytes one side transmitted. Frames are listed per direction in
order; captures carry no timestamps, so the two directions are not interleaved.
"""
import argparse
from pathlib import Path
import sys


def split(data):
    """Return (frames, damaged): complete $BODY*HH LF frames with a correct checksum, and the rest."""
    frames, damaged = [], 0
    for chunk in data.split(b"$")[1:]:
        line, newline, _ = chunk.partition(b"\n")
        if not newline:
            damaged += 1
            continue
        body, star, tail = line.rpartition(b"*")
        checksum = 0
        for byte in body:
            checksum ^= byte
        if not star or tail != b"%02X" % checksum:
            damaged += 1
            continue
        try:
            frames.append(body.decode("ascii").split(","))
        except UnicodeDecodeError:
            damaged += 1
    return frames, damaged


def describe(fields):
    kind = fields[0]
    if kind == "C" and len(fields) == 6:
        return "C seq=%s %s %s" % (fields[1], fields[2], " ".join(f for f in fields[3:] if f != "-"))
    if kind == "A" and len(fields) == 5:
        return "A seq=%s reply_to=%s %s %s" % tuple(fields[1:5])
    if kind == "V" and len(fields) == 24:
        return "V seq=%s %s %s cam=%s frame=%s stable=%s payload=%s" % (
            fields[1], fields[2], fields[3], fields[4], fields[5], fields[15], fields[23])
    if kind == "K" and len(fields) >= 7:
        return "K seq=%s frame=%s age=%sms points=%s edges=%s" % (fields[1], fields[2], fields[4], fields[5], fields[6])
    if kind == "M" and len(fields) == 10:
        return "M seq=%s round=%s %s zone=%s task=%s picks=%s places=%s fault=%s" % (
            fields[1], fields[2], fields[3], fields[4], fields[5], fields[6], fields[7], fields[9])
    return kind + " " + ",".join(fields[1:])


def checks(protocol, f407, k230):
    """Named pass/fail observations for runbook RB-2."""
    replies = {(f[2], f[3]) for f in k230 if f[0] == "A" and len(f) == 5}
    commands = [f for f in f407 if f[0] == "C" and len(f) == 6]

    def answered(command, status):
        return any(c[2] == command and (c[1], status) in replies for c in commands)
    result = {}
    if protocol == "v2":
        result["hello_acknowledged"] = answered("HELLO", "ACK")
        result["status_frames_sent"] = any(f[0] == "M" for f in f407)
    result["ping_answered"] = answered("PING", "PONG")
    result["mode_acknowledged"] = answered("MODE", "ACK")
    modes = [tuple(c[3:]) for c in commands if c[2] == "MODE"]
    result["mode_not_repeated_after_ack"] = bool(modes) and all(a != b for a, b in zip(modes, modes[1:]))
    result["task_code_observed"] = any(f[0] == "V" and len(f) == 24 and f[2] == "OK" and f[3] == "QR"
                                       and len(f[23]) == 15 for f in k230)
    return result


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--protocol", choices=("v1", "v2"), required=True)
    cli.add_argument("--f407", required=True, help="bytes transmitted by the F407")
    cli.add_argument("--k230", required=True, help="bytes transmitted by the K230")
    args = cli.parse_args(argv)
    sides, damaged_total = {}, 0
    for name in ("f407", "k230"):
        frames, damaged = split(Path(getattr(args, name)).read_bytes())
        sides[name] = frames
        damaged_total += damaged
        print("== %s transmitted %d frames, %d damaged" % (name.upper(), len(frames), damaged))
        for fields in frames:
            print("   " + describe(fields))
    result = checks(args.protocol, sides["f407"], sides["k230"])
    result["no_damaged_frames"] = damaged_total == 0
    print("== checks (%s)" % args.protocol)
    for name, passed in result.items():
        print("   %-30s %s" % (name, "PASS" if passed else "FAIL"))
    return 0 if all(result.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
