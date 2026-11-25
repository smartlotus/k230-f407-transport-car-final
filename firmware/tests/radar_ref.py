"""The team's original radar client, built unmodified for the host, as a reference.

Sources: docs/hardware/radar/original/{radar_v6.c,radar_startup.c,path_plan.c} behind
the HAL shim in firmware/tests/c/radar_ref/. One client per process.
"""
import ctypes
import re

from corepaths import ROOT, TESTS_C
from tools import hostcc

ORIGINAL = ROOT / "docs" / "hardware" / "radar" / "original"
SHIM = TESTS_C / "radar_ref"

STATUS = ("IDLE", "WAIT_READY", "SCANNING", "PLANNING", "DONE", "ERROR")
FAULT = ("NONE", "BAD_PARAMETER", "REQUEST_REJECTED", "RADAR", "TIMEOUT", "NO_PATH")
LINK = ("DISCONNECTED", "WAIT_HELLO", "NEED_ZONE", "WAIT_ZONE_CONFIRM", "READING_STATE", "READY")

_LIB = None


def library():
    global _LIB
    if _LIB is None:
        path = hostcc.build(
            [SHIM / "radar_ref_host.c", ORIGINAL / "radar_v6.c", ORIGINAL / "radar_startup.c",
             ORIGINAL / "path_plan.c"],
            "radar_ref", includes=[SHIM, ORIGINAL], shared=True)
        lib = ctypes.CDLL(str(path))
        u8p = ctypes.POINTER(ctypes.c_uint8)
        lib.Ref_Reset.argtypes = [ctypes.c_uint32]
        lib.Ref_Start.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint32]
        lib.Ref_Step.argtypes = [ctypes.c_uint32]
        lib.Ref_Poll.argtypes = [ctypes.c_uint32]
        lib.Ref_Feed.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Ref_Take.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Ref_Take.restype = ctypes.c_size_t
        lib.Ref_ScanSequence.restype = ctypes.c_uint32
        lib.Ref_Grids.argtypes = [ctypes.c_char_p]
        lib.Ref_Encode.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16,
                                   ctypes.c_char_p, ctypes.c_uint16, ctypes.c_char_p,
                                   ctypes.c_size_t]
        lib.Ref_Encode.restype = ctypes.c_size_t
        lib.Ref_Decode.argtypes = [ctypes.c_char_p, ctypes.c_size_t,
                                   ctypes.POINTER(ctypes.c_uint)]
        lib.Ref_Decode.restype = ctypes.c_uint
        lib.Ref_Decoded.argtypes = [ctypes.c_uint, u8p, u8p, ctypes.POINTER(ctypes.c_uint16),
                                    ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint16)]
        lib.Ref_GridToEdges.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
        _LIB = lib
    return _LIB


def header_constants():
    """Numeric LINK_* constants of the original radar_v6.h: {name: value}."""
    text = (ORIGINAL / "radar_v6.h").read_text(encoding="utf-8")
    values = {}
    for name, value in re.findall(r"#define\s+(LINK_[A-Z_]+)\s+(\d+)U\b", text):
        values[name] = int(value)
    for name, value in re.findall(r"\b(LINK_(?:CMD|EVT)_[A-Z_]+)\s*=\s*(0x[0-9A-Fa-f]+)", text):
        values[name] = int(value, 16)
    return values


def encode(node, msg_type, sequence, payload=b"", capacity=300):
    """link_encode_message(); b"" when the original refuses the frame."""
    wire = ctypes.create_string_buffer(capacity)
    n = library().Ref_Encode(node, msg_type, sequence, bytes(payload), len(payload), wire,
                             capacity)
    return wire.raw[:n]


def decode(stream):
    """link_decoder_feed() on a fresh decoder: ([(node, type, sequence, payload)], bad)."""
    lib = library()
    bad = ctypes.c_uint(0)
    good = lib.Ref_Decode(bytes(stream), len(stream), ctypes.byref(bad))
    frames = []
    node, kind = ctypes.c_uint8(), ctypes.c_uint8()
    sequence, size = ctypes.c_uint16(), ctypes.c_uint16()
    payload = ctypes.create_string_buffer(256)
    for index in range(good):
        if not lib.Ref_Decoded(index, ctypes.byref(node), ctypes.byref(kind),
                               ctypes.byref(sequence), payload, ctypes.byref(size)):
            raise RuntimeError("reference decoder kept fewer frames than it counted")
        frames.append((node.value, kind.value, sequence.value, payload.raw[:size.value]))
    return frames, bad.value


def grid_to_edges(grid_id):
    edges = (ctypes.c_int * 2)()
    count = library().Ref_GridToEdges(grid_id, edges)
    return list(edges[:count])


class RefClient:
    """RadarStartup_* driven on a virtual clock."""

    def __init__(self, zone, node=1, timeout_ms=0, start_ms=1000):
        self.lib = library()
        self.lib.Ref_Reset(start_ms)
        self.started = bool(self.lib.Ref_Start(node, zone, timeout_ms))
        self._buffer = ctypes.create_string_buffer(8192)

    def step(self, now):
        """RadarStartup_Process(): stops polling once DONE or ERROR."""
        self.lib.Ref_Step(now)

    def poll(self, now):
        """RadarClient_Poll() directly: keeps the link serviced after DONE."""
        self.lib.Ref_Poll(now)

    def feed(self, data):
        if data:
            self.lib.Ref_Feed(bytes(data), len(data))

    def take(self):
        count = self.lib.Ref_Take(self._buffer, len(self._buffer))
        return self._buffer.raw[:count]

    @property
    def status(self):
        return STATUS[self.lib.Ref_Status()]

    @property
    def fault(self):
        return FAULT[self.lib.Ref_Fault()]

    @property
    def link(self):
        return LINK[self.lib.Ref_LinkState()]

    @property
    def ready(self):
        return bool(self.lib.Ref_Ready())

    @property
    def grids(self):
        """Grid ids of the received result, or None before one arrived."""
        count = self.lib.Ref_GridCount()
        if count < 0:
            return None
        ids = ctypes.create_string_buffer(25)
        self.lib.Ref_Grids(ids)
        return list(ids.raw[:count])

    @property
    def last_error(self):
        return self.lib.Ref_LastErrorKind(), self.lib.Ref_LastErrorCode()


def converse(client, peer, start_ms, until_ms, step_ms=5, keep_polling=False, on_tick=None):
    """Run client and device model together. Returns the time the startup finished
    (DONE or ERROR) relative to start_ms, or None."""
    finished = None
    for now in range(start_ms, start_ms + until_ms, step_ms):
        if on_tick is not None:
            on_tick(now - start_ms)
        if finished is None:
            client.step(now)
        else:
            client.poll(now)
        peer.feed(client.take())
        client.feed(peer.poll(now))
        if finished is None and client.status in ("DONE", "ERROR"):
            finished = now - start_ms
            if not keep_polling:
                break
    return finished
