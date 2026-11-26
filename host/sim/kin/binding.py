"""ctypes binding for the host car library (firmware/host + firmware/core)."""
import ctypes
from pathlib import Path

from tools import hostcc

ROOT = Path(__file__).resolve().parents[3]

_LIB = None


class _GripperPose(ctypes.Structure):
    _fields_ = [("yaw_deg", ctypes.c_float), ("lift_mm", ctypes.c_float),
                ("slide_mm", ctypes.c_float), ("gap_mm", ctypes.c_float)]


class _ArmFeedback(ctypes.Structure):
    _fields_ = [("ms", ctypes.c_uint32), ("applied_id", ctypes.c_uint32),
                ("actual", _GripperPose),
                ("valid", ctypes.c_bool), ("moving", ctypes.c_bool),
                ("limit_fault", ctypes.c_bool), ("contact", ctypes.c_bool),
                ("holding", ctypes.c_bool)]


class _MissionTransfer(ctypes.Structure):
    """firmware/core/mission/TransportMission.h MissionTransfer."""
    _fields_ = [("id", ctypes.c_uint32), ("station", ctypes.c_int32),
                ("batch", ctypes.c_uint8), ("color", ctypes.c_uint8),
                ("slot", ctypes.c_uint8), ("layer", ctypes.c_uint8),
                ("pick", ctypes.c_uint8), ("carrier", ctypes.c_uint8)]


def _sources():
    core = ["app/car.c", "app/supervisor.c", "app/telemetry.c",
            "mission/TransportMission.c", "mission/status.c",
            "manip/Gripper.c", "manip/arm_kin.c", "manip/aligner.c",
            "est/localizer.c", "est/loc_update.c",
            "est/odometry.c",
            "motion/mecanum.c", "motion/profile.c", "motion/follower.c",
            "nav/Navigation.c", "nav/path_plan.c", "nav/site.c",
            "radar/Radar.c", "link/vision_link.c", "link/protocol.c",
            "geom/camera.c",
            "drivers/zdt_frame.c", "drivers/zdt_bus.c"]
    return (hostcc.core_sources(*core)
            + [ROOT / "firmware" / "board" / "car_config.c",
               ROOT / "firmware" / "host" / "host_car.c",
               ROOT / "firmware" / "host" / "host_workcell.c",
               ROOT / "firmware" / "host" / "zdt_sim.c"])


def library():
    """Build (cached) and return the shared car library."""
    global _LIB
    if _LIB is None:
        includes = hostcc.core_includes() + [ROOT / "firmware" / "board"]
        path = hostcc.build(_sources(), "car_host", includes=includes, shared=True)
        lib = ctypes.CDLL(str(path))
        u8 = ctypes.c_uint8
        lib.Host_Reset.argtypes = []
        lib.Host_Reset.restype = None
        lib.Host_Configure.argtypes = [ctypes.c_char_p, ctypes.c_double]
        lib.Host_Configure.restype = ctypes.c_int
        lib.Host_Init.argtypes = []
        lib.Host_Init.restype = None
        lib.Host_SetClock.argtypes = [ctypes.c_uint32]
        lib.Host_SetClock.restype = None
        lib.Host_SetWheels.argtypes = [ctypes.c_uint32, ctypes.POINTER(ctypes.c_int32),
                                       ctypes.c_uint32, ctypes.c_int, ctypes.c_int]
        lib.Host_SetWheels.restype = None
        lib.Host_WheelMove.argtypes = [ctypes.POINTER(ctypes.c_int32),
                                       ctypes.POINTER(ctypes.c_uint32)]
        lib.Host_WheelMove.restype = ctypes.c_int
        lib.Host_RouteDump.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Host_RouteDump.restype = ctypes.c_size_t
        lib.Host_LaneDump.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Host_LaneDump.restype = ctypes.c_size_t
        lib.Host_SiteRawDockDx.argtypes = []
        lib.Host_SiteRawDockDx.restype = ctypes.c_float
        lib.Host_SiteSetRawDockDx.argtypes = [ctypes.c_float]
        lib.Host_SiteSetRawDockDx.restype = ctypes.c_float
        lib.Host_PushImu.argtypes = [ctypes.c_uint32, ctypes.c_float, ctypes.c_float,
                                     ctypes.c_float, ctypes.c_int]
        lib.Host_PushImu.restype = None
        lib.Host_SetButtons.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int]
        lib.Host_SetButtons.restype = None
        lib.Host_FeedVision.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Host_FeedVision.restype = None
        lib.Host_FeedRadar.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Host_FeedRadar.restype = None
        lib.Host_Step.argtypes = []
        lib.Host_Step.restype = None
        lib.Host_WheelRpm.argtypes = [ctypes.POINTER(ctypes.c_float)]
        lib.Host_WheelRpm.restype = ctypes.c_int
        lib.Host_MotorsEnabled.argtypes = []
        lib.Host_MotorsEnabled.restype = ctypes.c_int
        lib.Host_BusRpm.argtypes = [ctypes.POINTER(ctypes.c_float)]
        lib.Host_BusRpm.restype = ctypes.c_int
        lib.Host_BusStats.argtypes = [ctypes.POINTER(ctypes.c_uint32)]
        lib.Host_BusStats.restype = None
        lib.Host_BusWire.restype = ctypes.c_size_t
        lib.Host_TakeVision.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Host_TakeVision.restype = ctypes.c_size_t
        lib.Host_TakeRadar.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Host_TakeRadar.restype = ctypes.c_size_t
        lib.Host_StatusLine.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Host_StatusLine.restype = ctypes.c_size_t
        lib.Host_CameraValid.argtypes = []
        lib.Host_CameraValid.restype = ctypes.c_int
        lib.Host_WorkcellFault.argtypes = [ctypes.c_char_p]
        lib.Host_WorkcellFault.restype = ctypes.c_int
        lib.Host_WorkcellCounts.argtypes = [ctypes.POINTER(ctypes.c_uint),
                                            ctypes.POINTER(ctypes.c_uint)]
        lib.Host_WorkcellCounts.restype = None
        lib.HostWorkcell_SetPose.argtypes = [ctypes.c_float, ctypes.c_float,
                                             ctypes.c_float, ctypes.c_float]
        lib.HostWorkcell_SetPose.restype = None
        lib.Host_TakeTelemetry.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        lib.Host_TakeTelemetry.restype = ctypes.c_size_t
        lib.Host_TelemetryRefuse.argtypes = [ctypes.c_int]
        lib.Host_TelemetryRefuse.restype = None
        lib.Host_Replay.argtypes = [ctypes.c_int]
        lib.Host_Replay.restype = None
        lib.Host_SetWriteResults.argtypes = [ctypes.c_uint]
        lib.Host_SetWriteResults.restype = None
        lib.Host_SetArm.argtypes = [ctypes.c_int, ctypes.c_uint32,
                                    ctypes.c_uint32,
                                    ctypes.c_float, ctypes.c_float,
                                    ctypes.c_float, ctypes.c_float,
                                    ctypes.c_uint]
        lib.Host_SetArm.restype = None
        lib.Host_SetEvidence.argtypes = [ctypes.c_int, ctypes.c_int,
                                         ctypes.POINTER(ctypes.c_uint32),
                                         ctypes.POINTER(u8),
                                         ctypes.POINTER(ctypes.c_float),
                                         ctypes.c_uint32, ctypes.c_uint]
        lib.Host_SetEvidence.restype = None
        lib.HostWorkcell_ArmRead.argtypes = [ctypes.POINTER(_ArmFeedback)]
        lib.HostWorkcell_ArmRead.restype = ctypes.c_bool
        lib.StatusCounters_Reset.argtypes = []
        lib.StatusCounters_Reset.restype = None
        lib.StatusCounters_TransferDone.argtypes = [ctypes.POINTER(_MissionTransfer)]
        lib.StatusCounters_TransferDone.restype = None
        lib.StatusCounters_Picks.argtypes = []
        lib.StatusCounters_Picks.restype = ctypes.c_uint8
        lib.StatusCounters_Places.argtypes = []
        lib.StatusCounters_Places.restype = ctypes.c_uint8
        lib.Radar_Encode.argtypes = [u8, u8, u8, ctypes.c_uint16, ctypes.c_char_p,
                                     ctypes.c_uint16, ctypes.c_char_p, ctypes.c_size_t]
        lib.Radar_Encode.restype = ctypes.c_size_t
        _LIB = lib
    return _LIB


def status():
    """Host_StatusLine parsed into a dict; numbers become int/float, lists stay lists."""
    lib = library()
    buf = ctypes.create_string_buffer(8192)
    lib.Host_StatusLine(buf, len(buf))
    out = {}
    for token in buf.value.decode("ascii").split():
        key, _, value = token.partition("=")
        if "," in value:
            items = []
            for v in value.split(","):
                try:
                    items.append(int(v))
                except ValueError:
                    items.append(float(v))   # nan/inf survive as floats
            out[key] = items
        elif value in ("-", ""):
            out[key] = None if value == "-" else ""
        else:
            try:
                out[key] = int(value)
            except ValueError:
                try:
                    out[key] = float(value)
                except ValueError:
                    out[key] = value
    return out


class CarHost:
    """One car per instance (the library is a process-wide singleton)."""

    def __init__(self):
        self.lib = library()

    def reset(self):
        self.lib.Host_Reset()

    def configure(self, key, value):
        return bool(self.lib.Host_Configure(key.encode("ascii"), float(value)))

    def init(self):
        self.lib.Host_Init()

    def set_clock(self, now_ms):
        self.lib.Host_SetClock(now_ms)

    def set_wheels(self, sample_ms, pulses, move_id=0, move_done=0, valid=1):
        arr = (ctypes.c_int32 * 4)(*pulses)
        self.lib.Host_SetWheels(sample_ms, arr, move_id, move_done, valid)

    def wheel_move(self):
        """Pending relative wheel move as (pulses[4], move_id), or None."""
        arr = (ctypes.c_int32 * 4)()
        move_id = ctypes.c_uint32(0)
        if not self.lib.Host_WheelMove(arr, ctypes.byref(move_id)):
            return None
        return list(arr), move_id.value

    def push_imu(self, sample_ms, ax, ay, yaw_rate, stationary=0):
        self.lib.Host_PushImu(sample_ms, ax, ay, yaw_rate, stationary)

    def set_buttons(self, start=0, estop=0, zone=1):
        self.lib.Host_SetButtons(start, estop, zone)

    def feed_vision(self, data):
        if data:
            self.lib.Host_FeedVision(bytes(data), len(data))

    def feed_radar(self, data):
        if data:
            self.lib.Host_FeedRadar(bytes(data), len(data))

    def step(self):
        self.lib.Host_Step()

    def wheel_rpm(self):
        arr = (ctypes.c_float * 4)()
        written = self.lib.Host_WheelRpm(arr)
        return list(arr), bool(written)

    def motors_enabled(self):
        return bool(self.lib.Host_MotorsEnabled())

    def bus_rpm(self):
        """Actual motor rpm the ZdtSim model runs at; None when the bus is off."""
        arr = (ctypes.c_float * 4)()
        return list(arr) if self.lib.Host_BusRpm(arr) else None

    def bus_wire(self, capacity=8192):
        """Driver->model frames emitted since the last call ([len][bytes]...)."""
        buf = ctypes.create_string_buffer(capacity)
        n = self.lib.Host_BusWire(buf, capacity)
        raw = buf.raw[:n]
        frames, i = [], 0
        while i < len(raw):
            frames.append(raw[i + 1:i + 1 + raw[i]])
            i += 1 + raw[i]
        return frames

    def bus_stats(self):
        out = (ctypes.c_uint32 * 6)()
        self.lib.Host_BusStats(out)
        keys = ("cycles", "overruns", "timeouts", "stray", "replies", "errors")
        return dict(zip(keys, out))

    def take_vision(self, capacity=8192):
        buf = ctypes.create_string_buffer(capacity)
        n = self.lib.Host_TakeVision(buf, capacity)
        return buf.raw[:n]

    def take_radar(self, capacity=4096):
        buf = ctypes.create_string_buffer(capacity)
        n = self.lib.Host_TakeRadar(buf, capacity)
        return buf.raw[:n]

    def status_line(self):
        buf = ctypes.create_string_buffer(8192)
        self.lib.Host_StatusLine(buf, len(buf))
        return buf.value.decode("ascii")

    def camera_valid(self):
        return bool(self.lib.Host_CameraValid())

    def status(self):
        return status()

    def workcell_fault(self, name):
        return bool(self.lib.Host_WorkcellFault(name.encode("ascii")))

    def _dump(self, fn, capacity=65536):
        buf = ctypes.create_string_buffer(capacity)
        n = fn(buf, capacity)
        return buf.raw[:n].decode("ascii")

    def route_dump(self):
        return self._dump(self.lib.Host_RouteDump)

    def lane_dump(self):
        return self._dump(self.lib.Host_LaneDump)

    def site_raw_dock_dx(self):
        return float(self.lib.Host_SiteRawDockDx())

    def site_set_raw_dock_dx(self, dx_mm):
        return float(self.lib.Host_SiteSetRawDockDx(float(dx_mm)))

    def workcell_counts(self):
        p, d = ctypes.c_uint(0), ctypes.c_uint(0)
        self.lib.Host_WorkcellCounts(ctypes.byref(p), ctypes.byref(d))
        return p.value, d.value

    def workcell_pose(self, yaw_deg, lift_mm, slide_mm, gap_mm):
        self.lib.HostWorkcell_SetPose(yaw_deg, lift_mm, slide_mm, gap_mm)

    def arm_feedback(self):
        """Simulated arm feedback as a dict, or None when the read fails."""
        out = _ArmFeedback()
        if not self.lib.HostWorkcell_ArmRead(ctypes.byref(out)):
            return None
        a = out.actual
        return {"ms": out.ms, "applied_id": out.applied_id,
                "actual": {"yaw_deg": a.yaw_deg, "lift_mm": a.lift_mm,
                           "slide_mm": a.slide_mm, "gap_mm": a.gap_mm},
                "valid": bool(out.valid), "moving": bool(out.moving),
                "limit_fault": bool(out.limit_fault), "contact": bool(out.contact),
                "holding": bool(out.holding)}

    def take_telemetry(self, capacity=65536):
        buf = ctypes.create_string_buffer(capacity)
        n = self.lib.Host_TakeTelemetry(buf, capacity)
        return buf.raw[:n]

    def telemetry_refuse(self, steps):
        self.lib.Host_TelemetryRefuse(steps)

    def replay(self, on):
        self.lib.Host_Replay(1 if on else 0)

    def set_write_results(self, calls):
        self.lib.Host_SetWriteResults(calls)

    def set_arm(self, ok, ms, applied_id, yaw, lift, slide, gap, flags):
        self.lib.Host_SetArm(ok, ms, applied_id, yaw, lift, slide, gap, flags)

    def set_evidence(self, called, ok, ids, cameras, pose, checked_transfer, flags):
        idarr = (ctypes.c_uint32 * 3)(*ids)
        camarr = (ctypes.c_uint8 * 2)(*cameras)
        posearr = (ctypes.c_float * 4)(*pose)
        self.lib.Host_SetEvidence(called, ok, idarr, camarr, posearr,
                                  checked_transfer, flags)
