"""Golden wire vectors for the radar v6 protocol.

    python -B -m host.tools.gen_radar_vectors [--check]

Writes docs/contracts/radar-v6-vectors.json from the Python reference codec. The tests
require the original C client and firmware/core/radar/Radar.c to reproduce every vector.
"""
import argparse
import json
from pathlib import Path
import sys

from host.ref import radar_v6 as v6

ROOT = Path(__file__).resolve().parents[2]
TARGET = ROOT / "docs" / "contracts" / "radar-v6-vectors.json"


def cases():
    rows = [
        ("car hello", 1, v6.CMD_HELLO, 1, b""),
        ("car hello, sequence with a zero byte", 1, v6.CMD_HELLO, 0x0100, b""),
        ("car hello, sequence 0xFFFF", 1, v6.CMD_HELLO, 0xFFFF, b""),
        ("car hello, broadcast node", 0, v6.CMD_HELLO, 7, b""),
        ("car hello, node 254", 254, v6.CMD_HELLO, 7, b""),
        ("car heartbeat", 1, v6.CMD_HEARTBEAT, 2, b""),
        ("car select zone 1", 1, v6.CMD_SELECT_ZONE, 3, bytes([1])),
        ("car select zone 2", 1, v6.CMD_SELECT_ZONE, 3, bytes([2])),
        ("car get persisted state", 1, v6.CMD_GET_PERSISTED_STATE, 4, b""),
        ("car single measure", 1, v6.CMD_SINGLE_MEASURE, 5, b""),
        ("radar hello, no zone", 1, v6.EVT_HELLO, 10, v6.hello_payload(0)),
        ("radar hello, zone 1", 1, v6.EVT_HELLO, 11,
         v6.hello_payload(1, (150, 2250, 5760), firmware=(2, 3))),
        ("radar hello, zone 2, negative x, running", 1, v6.EVT_HELLO, 12,
         v6.hello_payload(2, (-120, 150, 23039), running=1, max_points=1200)),
        ("radar ack select ok", 1, v6.EVT_ACK, 13, bytes([v6.CMD_SELECT_ZONE, 0])),
        ("radar ack single measure refused", 1, v6.EVT_ACK, 14,
         bytes([v6.CMD_SINGLE_MEASURE, 3])),
        ("radar status scanning", 1, v6.EVT_STATUS, 15, v6.status_payload(2, 1, 1, 6, 0)),
        ("radar status locked", 1, v6.EVT_STATUS, 16,
         v6.status_payload(v6.STATUS_LOCKED, 1, 0, 14, 0)),
        ("radar status locked with overflow", 1, v6.EVT_STATUS, 17,
         v6.status_payload(v6.STATUS_LOCKED, 1, 0, 14, 1)),
        ("radar grid empty", 1, v6.EVT_OBSTACLE_GRID, 18, v6.grid_payload(101, [])),
        ("radar grid 3", 1, v6.EVT_OBSTACLE_GRID, 19, v6.grid_payload(102, [3])),
        ("radar grid 3 7", 1, v6.EVT_OBSTACLE_GRID, 20, v6.grid_payload(0x01020304, [3, 7])),
        ("radar grid all 25", 1, v6.EVT_OBSTACLE_GRID, 21,
         v6.grid_payload(103, list(range(25)))),
        ("radar persisted, no grid", 1, v6.EVT_PERSISTED_STATE, 22,
         v6.persisted_payload([], valid=0)),
        ("radar persisted, grids 3 7", 1, v6.EVT_PERSISTED_STATE, 23,
         v6.persisted_payload([3, 7], valid=1, source_zone=2, zone1=(140, 2260, 5700),
                              zone2=(160, 140, 17280), storage_version=3,
                              record_sequence=0x00010002)),
        ("radar error need zone", 1, v6.EVT_ERROR, 24,
         bytes([v6.ERROR_NEED_ZONE, v6.CMD_SINGLE_MEASURE, 0])),
        ("largest payload, no zero bytes", 1, v6.EVT_SCAN_POINTS, 25,
         bytes(1 + (i % 255) for i in range(v6.MAX_PAYLOAD))),
        ("largest payload, all zero bytes", 1, v6.EVT_SCAN_POINTS, 26, bytes(v6.MAX_PAYLOAD)),
    ]
    return [dict(name=name, node=node, type=kind, type_name=v6.name(kind), sequence=sequence,
                 payload=payload.hex(), wire=v6.encode(node, kind, sequence, payload).hex())
            for name, node, kind, sequence, payload in rows]


def render():
    document = {
        "protocol": "radar v6",
        "source": "docs/hardware/radar/original/radar_v6.h, radar_v6.c",
        "frame": "COBS('L' 'R' version node type seq16le len16le payload crc16le) 0x00",
        "crc": "CRC-16/CCITT-FALSE over 'L' .. payload",
        "vectors": cases(),
    }
    return json.dumps(document, indent=1, ensure_ascii=False) + "\n"


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--check", action="store_true", help="fail if the file is out of date")
    args = cli.parse_args(argv)
    text = render()
    if args.check:
        if not TARGET.exists() or TARGET.read_text(encoding="utf-8") != text:
            print("radar-v6-vectors.json is out of date", file=sys.stderr)
            return 1
        print("radar-v6-vectors.json up to date, %d vectors" % len(cases()))
        return 0
    TARGET.write_text(text, encoding="utf-8")
    print("wrote %s, %d vectors" % (TARGET.relative_to(ROOT), len(cases())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
