"""ctypes access to firmware/core/drivers/zdt_bus.c (driver) and
firmware/host/zdt_sim.c (motor model), shared by tests and bench tools.

BusRig steps both sides on a virtual millisecond clock with byte-time
accounting: a frame the driver emits at ms t occupies the wire starting at
t*1000 us; reply bytes are handed to the driver at the first Step after their
wire time completed — exactly what a UART delivers."""
import ctypes

from tools import hostcc

HOST_C = hostcc.ROOT / "firmware" / "host" / "zdt_host.c"
BYTE_US = 868.055 / 10.0

_STATES = ("cycles", "overruns", "timeouts", "stray", "replies", "errors", "last_set_ms")

_LIB = None


def library():
    global _LIB
    if _LIB is None:
        path = hostcc.build([HOST_C, hostcc.core_sources("drivers/zdt_bus.c")[0],
                             hostcc.ROOT / "firmware" / "host" / "zdt_sim.c",
                             hostcc.core_sources("drivers/zdt_frame.c")[0]],
                            "zdt_client", includes=hostcc.core_includes()
                            + [hostcc.ROOT / "firmware" / "host"], shared=True)
        lib = ctypes.CDLL(str(path))
        u8p, i32p, u32p, f32p = (ctypes.POINTER(ctypes.c_uint8),
                                 ctypes.POINTER(ctypes.c_int32),
                                 ctypes.POINTER(ctypes.c_uint32),
                                 ctypes.POINTER(ctypes.c_float))
        lib.Zdt_BusInit.argtypes = [u8p, ctypes.POINTER(ctypes.c_int8)] + \
            [ctypes.c_uint8] * 3 + [ctypes.c_uint32] * 9
        lib.Zdt_BusSetRpm.argtypes = [f32p]
        lib.Zdt_BusMoveRel.argtypes = [i32p, ctypes.c_uint32]
        lib.Zdt_BusEnable.argtypes = [ctypes.c_int]
        lib.Zdt_BusStep.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_size_t,
                                   u8p, ctypes.c_size_t]
        lib.Zdt_BusStep.restype = ctypes.c_size_t
        lib.Zdt_BusRead.argtypes = [u32p, i32p, u32p, ctypes.POINTER(ctypes.c_int)]
        lib.Zdt_BusStats.argtypes = [u32p]
        lib.Zdt_SimInit.argtypes = [u8p, ctypes.c_uint8, ctypes.c_uint8,
                                    ctypes.c_uint32, ctypes.c_uint8, i32p,
                                    ctypes.c_double]
        lib.Zdt_SimFeed.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_double]
        lib.Zdt_SimPoll.argtypes = [ctypes.c_double, u8p, ctypes.c_size_t]
        lib.Zdt_SimPoll.restype = ctypes.c_size_t
        lib.Zdt_SimAdvance.argtypes = [ctypes.c_double]
        lib.Zdt_SimRpm.restype = ctypes.c_double
        lib.Zdt_SimPosition.restype = ctypes.c_int32
        lib.Zdt_SimSet.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int32,
                                  ctypes.c_double]
        _LIB = lib
    return _LIB


def _u8(values):
    return (ctypes.c_uint8 * len(values))(*values)


def _i8(values):
    return (ctypes.c_int8 * len(values))(*values)


def _i32(values):
    return (ctypes.c_int32 * len(values))(*values)


def _f32(values):
    return (ctypes.c_float * len(values))(*values)


class ZdtDriver:
    """The real ZdtBus, configured field by field."""

    def __init__(self, now_ms=0, address=(1, 2, 3, 4), sign=(1, -1, 1, -1),
                 accel=0, ack=0, sync=1, period_ms=10, reply_timeout_ms=3,
                 feedback_timeout_ms=100, counts_per_rev=65536,
                 steps_per_rev=3200, move_rpm=60, move_settle_ms=50,
                 move_tol_counts=200):
        self.lib = library()
        self.begun = bool(self.lib.Zdt_BusInit(
            _u8(address), _i8(sign), accel, ack, sync, period_ms,
            reply_timeout_ms, feedback_timeout_ms, counts_per_rev,
            steps_per_rev, move_rpm, move_settle_ms, move_tol_counts, now_ms))
        self._tx = ctypes.create_string_buffer(64)

    def set_rpm(self, rpm):
        self.lib.Zdt_BusSetRpm(_f32(rpm))

    def move_rel(self, counts, move_id):
        return bool(self.lib.Zdt_BusMoveRel(_i32(counts), move_id))

    def enable(self, on):
        self.lib.Zdt_BusEnable(1 if on else 0)

    def step(self, now_ms, rx=b""):
        n = self.lib.Zdt_BusStep(now_ms & 0xFFFFFFFF, bytes(rx), len(rx),
                                 ctypes.cast(self._tx, ctypes.POINTER(ctypes.c_uint8)),
                                 len(self._tx))
        return self._tx.raw[:n]

    def read(self):
        ms, move_id, done = ctypes.c_uint32(0), ctypes.c_uint32(0), ctypes.c_int(0)
        pulses = (ctypes.c_int32 * 4)()
        if not self.lib.Zdt_BusRead(ctypes.byref(ms), pulses,
                                    ctypes.byref(move_id), ctypes.byref(done)):
            return None
        return {"ms": ms.value, "pulses": list(pulses),
                "move_id": move_id.value, "move_done": bool(done.value)}

    def stats(self):
        out = (ctypes.c_uint32 * 7)()
        self.lib.Zdt_BusStats(out)
        return dict(zip(_STATES, out))


class ZdtMotors:
    """The four-motor model."""

    def __init__(self, now_us=0.0, address=(1, 2, 3, 4), ack_writes=0,
                 silent_addr=0, drop_every=0, enabled=1, position=None):
        self.lib = library()
        self.lib.Zdt_SimInit(_u8(address), ack_writes, silent_addr, drop_every,
                             enabled, _i32(position or [0, 0, 0, 0]), now_us)

    def feed(self, data, first_byte_us):
        if data:
            self.lib.Zdt_SimFeed(bytes(data), len(data), first_byte_us)

    def advance(self, now_us):
        self.lib.Zdt_SimAdvance(now_us)

    def poll(self, now_us, cap=256):
        out = ctypes.create_string_buffer(cap)
        n = self.lib.Zdt_SimPoll(now_us, ctypes.cast(out, ctypes.POINTER(ctypes.c_uint8)), cap)
        return out.raw[:n]

    def rpm(self, wheel):
        return self.lib.Zdt_SimRpm(wheel)

    def position(self, wheel):
        return self.lib.Zdt_SimPosition(wheel)

    def flags(self, wheel):
        return self.lib.Zdt_SimFlags(wheel)

    def set(self, wheel, enabled, position, rpm):
        self.lib.Zdt_SimSet(wheel, enabled, position, rpm)


class BusRig:
    """Driver + model wired together, stepped on a virtual ms clock.

    Outgoing frames hit the wire at now*1000 us; reply bytes are fed to the
    driver at the next Step after their wire time completed — UART semantics.
    """

    def __init__(self, now_ms=0, driver_kw=None, model_kw=None):
        self.driver = ZdtDriver(now_ms=now_ms, **(driver_kw or {}))
        self.motors = ZdtMotors(now_us=now_ms * 1000.0, **(model_kw or {}))
        self.now = now_ms
        self.rx_pending = bytearray()
        self.wire_ms = []          # (ms, bytes) the driver emitted, for tests

    def step(self):
        """One millisecond of bus time; returns the frame the driver emitted."""
        now = self.now
        rx = self.motors.poll(now * 1000.0)
        self.rx_pending += rx
        tx = self.driver.step(now, bytes(self.rx_pending))
        self.rx_pending.clear()
        if tx:
            self.motors.feed(tx, now * 1000.0)
            self.wire_ms.append((now, bytes(tx)))
        self.motors.advance((now + 1) * 1000.0)
        self.now = now + 1
        return tx

    def run(self, ms):
        frames = []
        for _ in range(ms):
            frame = self.step()
            if frame:
                frames.append((self.now - 1, bytes(frame)))
        return frames
