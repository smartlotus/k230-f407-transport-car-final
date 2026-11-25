"""ctypes access to firmware/core/radar/Radar.c, shared by tests and bench tools."""
import ctypes
import re

from tools import hostcc

CORE = hostcc.CORE
INCLUDES = hostcc.core_includes()
sources = hostcc.core_sources
HOST_C = hostcc.ROOT / "firmware" / "host" / "radar_host.c"

STATES = ("DISABLED", "HELLO", "SELECT", "READ", "SCAN", "READY", "FAULT")
ERRORS = ("NONE", "DEVICE", "TIMEOUT", "BAD_EVENT", "LINK_LOST", "ZONE", "OVERFLOW", "PROTOCOL")

_LIB = None


def library():
    global _LIB
    if _LIB is None:
        path = hostcc.build([HOST_C, *sources("radar/Radar.c")],
                            "radar_client", includes=INCLUDES, shared=True)
        lib = ctypes.CDLL(str(path))
        u32, size = ctypes.c_uint32, ctypes.c_size_t
        lib.Core_Begin.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_int, u32]
        lib.Core_Step.argtypes = [u32]
        lib.Core_Step.restype = size
        lib.Core_Prepare.argtypes = [u32, ctypes.c_char_p, size]
        lib.Core_Prepare.restype = size
        lib.Core_Feed.argtypes = [ctypes.c_char_p, size, u32]
        lib.Core_Take.argtypes = [ctypes.c_char_p, size]
        lib.Core_Take.restype = size
        lib.Core_Rescan.argtypes = [u32]
        lib.Core_SetNextSequence.argtypes = [ctypes.c_uint16]
        lib.Core_Grids.argtypes = [ctypes.c_char_p]
        for name in ("Core_ScanSequence", "Core_ScanMs", "Core_Accepted", "Core_Rejected"):
            getattr(lib, name).restype = u32
        lib.Core_Error.argtypes = [ctypes.POINTER(ctypes.c_uint)]
        lib.Core_Hello.argtypes = [ctypes.POINTER(ctypes.c_int)]
        lib.Core_Persisted.argtypes = [ctypes.POINTER(ctypes.c_long)]
        lib.Core_Encode.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8,
                                    ctypes.c_uint16, ctypes.c_char_p, ctypes.c_uint16,
                                    ctypes.c_char_p, size]
        lib.Core_Encode.restype = size
        lib.Core_Decode.argtypes = [ctypes.c_char_p, size, ctypes.POINTER(ctypes.c_uint),
                                    ctypes.c_char_p]
        _LIB = lib
    return _LIB


def header_constants():
    """Numeric RADAR_* macros of firmware/core/radar/Radar.h: {name: value}."""
    text = (CORE / "radar" / "Radar.h").read_text(encoding="utf-8")
    return {name: int(value, 0) for name, value in
            re.findall(r"#define\s+(RADAR_[A-Z0-9_]+)\s+(0x[0-9A-Fa-f]+|\d+)u\b", text)}


def encode(node, msg_type, sequence, payload=b"", version=6, capacity=300):
    wire = ctypes.create_string_buffer(capacity)
    n = library().Core_Encode(version, node, msg_type, sequence, bytes(payload), len(payload),
                              wire, capacity)
    return wire.raw[:n]


def decode(block):
    """Radar_Decode on one COBS block: (node, type, sequence, payload) or None."""
    out = (ctypes.c_uint * 4)()
    payload = ctypes.create_string_buffer(256)
    if not library().Core_Decode(bytes(block), len(block), out, payload):
        return None
    return out[0], out[1], out[2], payload.raw[:out[3]]


class CoreClient:
    """One RadarStartup driven like Car_Step drives it."""

    def __init__(self, zone=1, node=1, confirmed=True, start_ms=1000):
        self.lib = library()
        self.begun = bool(self.lib.Core_Begin(node, zone, 1 if confirmed else 0,
                                              start_ms & 0xFFFFFFFF))
        self._buffer = ctypes.create_string_buffer(16384)

    def step(self, now):
        return self.lib.Core_Step(now & 0xFFFFFFFF)

    def prepare(self, now):
        """Radar_Prepare without Radar_Sent: the frame offered this cycle."""
        count = self.lib.Core_Prepare(now & 0xFFFFFFFF, self._buffer, len(self._buffer))
        return self._buffer.raw[:count]

    def feed(self, data, now):
        if data:
            self.lib.Core_Feed(bytes(data), len(data), now & 0xFFFFFFFF)

    def take(self):
        count = self.lib.Core_Take(self._buffer, len(self._buffer))
        return self._buffer.raw[:count]

    def rescan(self, now):
        return bool(self.lib.Core_Rescan(now & 0xFFFFFFFF))

    def park(self):
        self.lib.Core_Park()

    def refuse_writes(self, on):
        self.lib.Core_RefuseWrites(1 if on else 0)

    def set_next_sequence(self, value):
        self.lib.Core_SetNextSequence(value)

    @property
    def state(self):
        return STATES[self.lib.Core_State()]

    @property
    def scans(self):
        return self.lib.Core_Scans()

    @property
    def grids(self):
        ids = ctypes.create_string_buffer(25)
        self.lib.Core_Grids(ids)
        return list(ids.raw[:self.lib.Core_GridCount()])

    @property
    def scan_sequence(self):
        return self.lib.Core_ScanSequence()

    @property
    def scan_ms(self):
        return self.lib.Core_ScanMs()

    @property
    def scan_overflow(self):
        return bool(self.lib.Core_ScanOverflow())

    @property
    def failures(self):
        return self.lib.Core_Failures()

    @property
    def link_drops(self):
        return self.lib.Core_LinkDrops()

    @property
    def accepted(self):
        return self.lib.Core_Accepted()

    @property
    def rejected(self):
        return self.lib.Core_Rejected()

    @property
    def error(self):
        """(kind name, code, detail, state name) of the last recorded error."""
        out = (ctypes.c_uint * 4)()
        self.lib.Core_Error(out)
        return ERRORS[out[0]], out[1], out[2], STATES[out[3]]

    @property
    def hello(self):
        out = (ctypes.c_int * 9)()
        self.lib.Core_Hello(out)
        if not out[0]:
            return None
        return dict(firmware=(out[1], out[2]), zone=out[3], pose=(out[4], out[5], out[6]),
                    running=out[7], max_points=out[8])

    @property
    def persisted(self):
        out = (ctypes.c_long * 12)()
        self.lib.Core_Persisted(out)
        if not out[0]:
            return None
        return dict(storage_version=out[1], record_sequence=out[2], source_zone=out[3],
                    grid_valid=out[4], grid_count=out[5], zone1=(out[6], out[7], out[8]),
                    zone2=(out[9], out[10], out[11]))


def converse(client, peer, start_ms, until_ms, step_ms=10, on_tick=None, stop=None,
             states=None, deliver=None):
    """Run the core client and the device model together on a 10 ms cycle.

    on_tick(t) runs before the cycle; stop() ends the run after a cycle and makes
    converse return the elapsed time. `states` collects (t, state) on every change.
    `deliver(bytes)` may reshape what reaches the client (returns the bytes to feed now).
    """
    for now in range(start_ms, start_ms + until_ms, step_ms):
        t = now - start_ms
        if on_tick is not None:
            on_tick(t)
        client.step(now)
        peer.feed(client.take())
        answer = peer.poll(now)
        if deliver is not None:
            answer = deliver(answer)
        client.feed(answer, now)
        if states is not None and (not states or states[-1][1] != client.state):
            states.append((t, client.state))
        if stop is not None and stop():
            return t
    return None
