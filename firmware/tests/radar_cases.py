"""Shared inputs for the radar v6 tests: random payloads, damaged frames, and the
command conversation of a clean start."""
from host.ref import radar_v6 as v6


def random_payload(rng, size=None):
    size = rng.randrange(0, v6.MAX_PAYLOAD + 1) if size is None else size
    style = rng.randrange(4)
    if style == 0:
        return bytes(size)
    if style == 1:
        return bytes(rng.randrange(1, 256) for _ in range(size))
    if style == 2:
        return bytes(rng.choice((0, 0, 1, 255)) for _ in range(size))
    return bytes(rng.getrandbits(8) for _ in range(size))


def corrupt(rng, wire):
    """One damaged variant of a wire frame (delimiter included)."""
    data = bytearray(wire)
    kind = rng.randrange(7)
    if kind == 0 and len(data) > 2:                      # flip one bit of the block
        data[rng.randrange(len(data) - 1)] ^= 1 << rng.randrange(8)
    elif kind == 1 and len(data) > 3:                    # cut bytes out of the middle
        start = rng.randrange(1, len(data) - 1)
        del data[start:start + rng.randrange(1, 4)]
    elif kind == 2:                                      # stray delimiter inside
        data.insert(rng.randrange(1, len(data)), 0)
    elif kind == 3:                                      # lost delimiter: merges with the next
        del data[-1:]
    elif kind == 4:                                      # over-long junk without a delimiter
        data = bytearray(rng.randrange(1, 256) for _ in range(rng.randrange(230, 300))) + b"\x00"
    elif kind == 5:                                      # short junk block
        data = bytearray(rng.randrange(1, 256) for _ in range(rng.randrange(1, 20))) + b"\x00"
    else:                                                # duplicated bytes
        at = rng.randrange(len(data))
        data[at:at] = data[at:at + rng.randrange(1, 5)]
    return bytes(data)


def car_commands(peer, after_connect=False):
    """(type, payload) of the frames the client sent, heartbeats excluded. Probes (a
    CMD_HELLO after the first EVT_HELLO) are excluded unless after_connect is set."""
    out = []
    connected = False
    for _, side, _, kind, _, payload in peer.log:
        if side == "radar":
            connected = connected or kind == v6.EVT_HELLO
            continue
        if kind == v6.CMD_HEARTBEAT:
            continue
        if kind == v6.CMD_HELLO and connected and not after_connect:
            continue
        out.append((kind, payload))
    return out


def handshake(zone, boot_zone):
    """The command conversation both clients must produce in a clean start."""
    steps = [(v6.CMD_HELLO, b"")]
    if boot_zone != zone:
        steps.append((v6.CMD_SELECT_ZONE, bytes([zone])))
    return steps + [(v6.CMD_GET_PERSISTED_STATE, b""), (v6.CMD_SINGLE_MEASURE, b"")]
