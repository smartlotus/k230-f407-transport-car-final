"""ctypes access to firmware/core/drivers/yahboom_imu.c for tools and tests.

The parser counts on the byte-arrival clock: feed chunks with the ms they hit
the wire (BYTE_GAP_MS in the driver decides frame boundaries)."""
import ctypes

from tools import hostcc

HOST_C = hostcc.ROOT / "firmware" / "host" / "imu_host.c"

_LIB = None


def library():
    global _LIB
    if _LIB is None:
        path = hostcc.build([HOST_C,
                             hostcc.core_sources("drivers/yahboom_imu.c")[0],
                             hostcc.core_sources("est/imu_convert.c")[0]],
                            "imu_client", includes=hostcc.core_includes()
                            + [hostcc.ROOT / "firmware" / "host"], shared=True)
        lib = ctypes.CDLL(str(path))
        f32p, u8p, u32p = (ctypes.POINTER(ctypes.c_float),
                           ctypes.POINTER(ctypes.c_uint8),
                           ctypes.POINTER(ctypes.c_uint32))
        lib.Imu_Begin.argtypes = [f32p, f32p, f32p]
        lib.Imu_Feed.argtypes = [ctypes.c_char_p, ctypes.c_size_t,
                                 ctypes.c_uint32, ctypes.c_int]
        lib.Imu_Take.argtypes = [ctypes.c_uint32, f32p]
        lib.Imu_Stats.argtypes = [u32p, f32p, f32p, f32p]
        _LIB = lib
    return _LIB


def frame(kind, x, y, z, scale):
    """Build one 11-byte Yahboom frame: 55 kind, four little-endian words
    (three axes then a fourth word the parser ignores), checksum."""
    def w(v):
        v = int(round(v / scale * 32768.0)) & 0xFFFF
        return v & 0xFF, v >> 8
    data = bytearray([0x55, kind])
    for v in (x, y, z, 0.0):
        lo, hi = w(v)
        data += bytes([lo, hi])
    data.append(sum(data) & 0xFF)
    return bytes(data)


def accel_frame(x, y, z):   # m/s^2
    return frame(0x51, x, y, z, 16.0 * 9.80665)


def gyro_frame(x, y, z):    # rad/s
    return frame(0x52, x, y, z, 2000.0 * 0.017453292519943)


def angle_frame(roll_deg, pitch_deg, yaw_deg):
    return frame(0x53, roll_deg, pitch_deg, yaw_deg, 180.0)


class ImuClient:
    def __init__(self, body_from_sensor=None, accel_bias=None, gyro_bias=None):
        self.lib = library()
        def arr(v):
            if v is None:
                return None
            return (ctypes.c_float * len(v))(*v)
        self.lib.Imu_Begin(arr(body_from_sensor), arr(accel_bias), arr(gyro_bias))

    def feed(self, data, ms, stopped=0):
        self.lib.Imu_Feed(bytes(data), len(data), ms & 0xFFFFFFFF, stopped)

    def take(self, now_ms):
        out = (ctypes.c_float * 4)()
        if not self.lib.Imu_Take(now_ms & 0xFFFFFFFF, out):
            return None
        return {"ms": None, "ax": out[0], "ay": out[1],
                "yaw_rate": out[2], "stationary": bool(out[3])}

    def stats(self):
        u = (ctypes.c_uint32 * 3)()
        a, g, rpy = (ctypes.c_float * 3)(), (ctypes.c_float * 3)(), (ctypes.c_float * 2)()
        self.lib.Imu_Stats(u, a, g, rpy)
        return {"groups": u[0], "bad_checksum": u[1], "incomplete": u[2],
                "accel": list(a), "gyro": list(g), "roll": rpy[0], "pitch": rpy[1]}
