"""Telemetry contract v1 (docs/contracts/telemetry.md).

Parser, an independent Python reference encoder, and a decoder. The reference
encoder is written from the contract text only — it shares no code with the C
encoder in firmware/core/app/telemetry.c — and the differential test in
firmware/tests/test_telemetry.py proves they agree byte for byte.

Frames are ``$T,<type>,<fields>*XX\\n``; the checksum is the XOR of every byte
between ``$`` and ``*`` as two uppercase hex digits. Integers are decimal,
floats are IEEE-754 single-precision bit patterns as eight uppercase hex
digits, byte strings are uppercase hex.
"""
import re
import struct
import zlib

FRAME_MAX = 512
LEVELS = ("none", "H+S", "all")

# Frame type -> number of fields after the type tag (step excluded where noted).
# ``None`` marks variable-length frames (V/R hex payloads, S/X handled by name).
FIELD_COUNTS = {
    "H": 5,    # ver,config_id,level,drill,ports
    "I": 13,   # step,now_ms,buttons,wheel_ok,wheel_ms,p0..p3,move_id,move_done,arm_ok,arm_ms
    "A": 7,    # step,applied_id,yaw,lift,slide,gap,flags
    "G": 6,    # step,ms,ax,ay,yaw_rate,stationary
    "E": 13,   # step,ok,target_id,target_frame_id,alignment_frame_id,
               # target_camera_id,alignment_camera_id,yaw,lift,slide,gap,
               # checked_transfer,flags
    "O": 13,   # step,calls,kind,w0..w3,move_id,vision_len,vision_crc,
               # radar_len,radar_crc,status_crc
    "C": 8,    # step,id,axes,yaw,lift,slide,gap,close
    "X": 3,    # step,dropped_frames,dropped_bytes
}

_FRAME_RE = re.compile(r"\$T,([A-Z]),([^\n*]*?)\*([0-9A-F]{2})\n?")
_INT_RE = re.compile(r"-?[0-9]+$")
_HEX8_RE = re.compile(r"[0-9A-F]{8}$")
_HEX4_RE = re.compile(r"[0-9A-F]{4}$")
_HEX2_RE = re.compile(r"(?:[0-9A-F]{2})+$")

# S field order from the contract (now_ms appended at the end, M1-7).
S_FLOAT_FIELDS = {"x", "y", "yaw", "sigma_major", "sigma_yaw", "gyro_bias",
                  "speed_limit", "vx", "vy", "wz", "lane_clearance",
                  "base_x", "base_y", "base_yaw", "fix_shift_mm"}
S_NAMES = ["state", "stop", "zone", "round_id", "elapsed_ms", "idle_ms",
           "flags", "loc", "x", "y", "yaw", "sigma_major", "sigma_yaw",
           "gyro_bias", "speed_limit", "vx", "vy", "wz", "lane_clearance",
           "radar", "failed_stage", "grid_count", "turn_fallbacks",
           "scan_mode", "scan_station", "scan_target",
           "vision_accepted", "vision_rejected", "feature_frames",
           "mission", "mission_fault", "stage", "waypoint", "operation",
           "t_id", "t_station", "t_batch", "t_color", "t_slot", "t_layer",
           "t_pick", "t_carrier", "base_x", "base_y", "base_yaw",
           "grip_stage", "grip_fault",
           "cargo0", "cargo1", "cargo2", "process0", "process1", "process2",
           "buffer0", "buffer1", "buffer2", "layers0", "layers1", "layers2",
           "task", "drill", "follow_state", "follow_reached", "now_ms",
           "loc_mode", "fix_pose", "fix_point", "fix_rejected", "fix_dropped",
           "fix_shift_mm", "fix_edge", "picks", "places", "selfcheck", "launch", "qr_search",
           "radar_scans", "route_scan"]

# S frames only ever gain fields at the tail, so a record from an older
# firmware parses when it carries at least the M1-7 layout (64 names +
# step) and at most the current one; missing tail fields read as None.
S_MIN_FIELDS = 65

LOC_NAMES = ("INIT", "OK", "DEGRADED", "LOST")
CAR_STATE_NAMES = ("BOOT", "READY", "RUN", "DONE", "FAULT")
STOP_NAMES = ("NONE", "CONFIG", "NOT_STARTED", "ESTOP", "ROUTE", "POSE",
              "ARM", "MISSION")
RADAR_NAMES = ("DISABLED", "HELLO", "SELECT", "READ", "SCAN", "READY", "FAULT")
MISSION_NAMES = ("IDLE", "DRIVE", "QR", "TARGET", "GRIP", "DONE", "FAULT", "DOCK")
MISSION_FAULT_NAMES = ("LINK", "POSE", "TIMEOUT", "TOOL", "INVENTORY")
GRIP_STAGE_NAMES = ("IDLE", "RAISE", "AIM", "OPEN", "LOWER", "CLAMP",
                    "PROOF", "RELEASE", "VERIFY", "RETRACT", "STOW", "DONE",
                    "FAULT", "REAIM_RAISE", "AIM_VIEW")
GRIP_FAULT_NAMES = ("-", "TIMEOUT", "INTERLOCK", "UNEXPECTED_LOAD",
                    "NO_CONTACT", "LOAD_LOST")
FOLLOW_NAMES = ("IDLE", "TURN", "MOVE", "SETTLE", "FINE", "DONE")
# C enums firmware/core/link/vision_link.h: VisionMode / VisionStation.
VISION_MODE_NAMES = ("QR", "COLOR", "RING", "DRIVE", "TOP", "IDLE")
VISION_STATION_NAMES = ("ANY", "RAW", "PROCESS", "BUFFER")

# S-frame fields whose value is a C enum index; decode shows NAME(value).
_S_ENUMS = {
    "state": CAR_STATE_NAMES,
    "stop": STOP_NAMES,
    "loc": LOC_NAMES,
    "radar": RADAR_NAMES,
    "scan_mode": VISION_MODE_NAMES,
    "scan_station": VISION_STATION_NAMES,
    "mission": MISSION_NAMES,
    "mission_fault": MISSION_FAULT_NAMES,
    "grip_stage": GRIP_STAGE_NAMES,
    "grip_fault": GRIP_FAULT_NAMES,
    "follow_state": FOLLOW_NAMES,
}


def f32_bits(value):
    """float -> 8 uppercase hex of its IEEE-754 single bit pattern."""
    return "%08X" % struct.unpack("<I", struct.pack("<f", float(value)))[0]


def bits_f32(text):
    """8 hex digits -> Python float (the f32 value)."""
    return struct.unpack("<f", struct.pack("<I", int(text, 16)))[0]


def checksum(body):
    """XOR8 of the bytes between '$' and '*' (includes the 'T')."""
    x = 0
    for b in body:
        x ^= b
    return x


def crc16_ccitt(data):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) for O-frame write records."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32_text(text):
    """CRC-32 (zlib.crc32) of an ASCII string, as 8 uppercase hex."""
    return "%08X" % (zlib.crc32(text.encode("ascii")) & 0xFFFFFFFF)


def _i32_text(v):
    return str(int(v))


def _u32_text(v):
    return str(int(v) & 0xFFFFFFFF)


def _f32_text(bits_or_float):
    if isinstance(bits_or_float, float):
        return f32_bits(bits_or_float)
    return "%08X" % (int(bits_or_float) & 0xFFFFFFFF)


class Frame:
    """One parsed frame: raw body text plus typed field access."""

    __slots__ = ("type", "fields", "raw", "line", "step")

    def __init__(self, ftype, fields, raw, line):
        self.type = ftype
        self.fields = fields      # list of str, without the type tag
        self.raw = raw            # full frame text including $T,...,*XX\n
        self.line = line          # 1-based line number in the stream
        self.step = None
        # H is the only frame without a step field (its first field is ver).
        if ftype != "H" and fields and _INT_RE.match(fields[0]):
            self.step = int(fields[0])

    def get(self, index):
        return self.fields[index] if index < len(self.fields) else None


def _validate_frame(ftype, fields, line, errors):
    """Type/shape checks; returns True when the frame is well-formed."""
    def bad(msg):
        errors.append({"line": line, "type": ftype, "error": msg})
        return False
    if ftype == "V" or ftype == "R":
        if len(fields) != 2:
            return bad("field count %d != 2" % len(fields))
        if not _HEX2_RE.match(fields[1]) or len(fields[1]) % 2:
            return bad("bad hex payload")
        return True
    if ftype == "S":
        if not S_MIN_FIELDS <= len(fields) <= len(S_NAMES) + 1:
            return bad("field count %d outside %d..%d"
                       % (len(fields), S_MIN_FIELDS, len(S_NAMES) + 1))
    else:
        count = FIELD_COUNTS.get(ftype)
        if count is None:
            return bad("unknown frame type")
        if len(fields) != count:
            return bad("field count %d != %d" % (len(fields), count))
    # Integer/hex shape checks per contract.
    if ftype == "H":
        if fields[0] != "1":
            return bad("ver != 1")
        if not _HEX8_RE.match(fields[1]):
            return bad("config_id not 8 hex")
        for i in (2, 3, 4):
            if not _INT_RE.match(fields[i]):
                return bad("field %d not an integer" % i)
        return True
    if ftype == "O":
        # step,calls,kind,w0..w3,move_id,vision_len,vision_crc,
        # radar_len,radar_crc,status_crc — ints, 4-hex CRCs, 8-hex status_crc;
        # w fields are f32 bit patterns unless kind==2 (relative pulses, ints).
        for idx in (0, 1, 2, 7, 8, 10):
            if not _INT_RE.match(fields[idx]):
                return bad("field %d not an integer" % idx)
        for idx in (9, 11):
            if not _HEX4_RE.match(fields[idx]):
                return bad("crc field not 4 hex")
        if not _HEX8_RE.match(fields[12]):
            return bad("status_crc not 8 hex")
        kind_is_rel = fields[2] == "2"
        for i in range(3, 7):
            if kind_is_rel:
                if not _INT_RE.match(fields[i]):
                    return bad("w field not an integer")
            elif not _HEX8_RE.match(fields[i]):
                return bad("w field not a float bit pattern")
        return True
        return True
    # Every remaining field of I/A/G/E/C/X is a decimal integer, except the
    # float bit-pattern fields.
    float_idx = {
        "A": {2, 3, 4, 5},
        "G": {2, 3, 4},
        "E": {7, 8, 9, 10},
        "C": {3, 4, 5, 6},
    }.get(ftype, set())
    for i, text in enumerate(fields):
        if i in float_idx:
            if not _HEX8_RE.match(text):
                return bad("field %d not a float bit pattern" % i)
        elif ftype == "S":
            name = S_NAMES[i - 1] if i >= 1 else "step"
            if name in S_FLOAT_FIELDS:
                if not _HEX8_RE.match(text):
                    return bad("field %d (%s) not a float bit pattern" % (i, name))
            elif name == "task":
                if text != "-" and not re.match(r"^[ -~]+$", text):
                    return bad("task not printable")
            elif not _INT_RE.match(text):
                return bad("field %d (%s) not an integer" % (i, name))
        elif not _INT_RE.match(text):
            return bad("field %d not an integer" % i)
    return True


def _tail_is_frame(data):
    """True when the bytes after the last newline already form a complete
    frame line (used to keep a valid unterminated final frame). The match must
    consume the whole tail: a cut inside the checksum still counts as partial."""
    if not data or data.endswith(b"\n"):
        return True
    nl = data.rfind(b"\n")
    tail = data[nl + 1:] if nl >= 0 else data
    text = tail.decode("ascii", "replace") + "\n"
    m = _FRAME_RE.match(text)
    return bool(m) and m.end() == len(text)


def parse_stream(data):
    """Parse a whole .tlm byte stream.

    Returns (frames, errors): frames is a list of Frame in stream order;
    errors counts bad lines (bad checksum, bad shape, undecodable bytes)
    without stopping the parse. A serial capture can end mid-line: the
    unterminated tail is dropped silently unless it already forms a complete
    frame (contract section 4, rule 1); partial_tail_bytes() reports its size.
    """
    frames, errors = [], []
    if not _tail_is_frame(data):
        nl = data.rfind(b"\n")
        data = data[:nl + 1] if nl >= 0 else b""
    text = data.decode("ascii", "replace")
    line = 0
    # The stream is a sequence of lines; a frame never spans lines.
    for raw_line in text.splitlines(keepends=True):
        line += 1
        stripped = raw_line.rstrip("\r\n")
        if not stripped:
            continue
        m = _FRAME_RE.match(stripped + "\n")
        if not m:
            errors.append({"line": line, "type": "?",
                           "error": "malformed frame"})
            continue
        ftype = m.group(1)
        star = stripped.rindex("*")
        # Checksum covers the bytes between '$' and '*': "T,<type>,<fields>".
        between = stripped[1:star].encode("ascii")
        expect = int(stripped[star + 1:star + 3], 16)
        got = checksum(between)
        head = stripped[3:star]           # "<type>,<fields>"
        comma = head.find(",")
        fields = head[comma + 1:].split(",") if comma >= 0 and head[comma + 1:] else []
        if got != expect:
            errors.append({"line": line, "type": ftype,
                           "error": "checksum %02X != %02X" % (expect, got)})
            continue
        if len(stripped) + 1 > FRAME_MAX:   # +1 for the newline: shell included
            errors.append({"line": line, "type": ftype,
                           "error": "frame longer than %d bytes" % FRAME_MAX})
            continue
        if not _validate_frame(ftype, fields, line, errors):
            continue
        frames.append(Frame(ftype, fields, stripped + "\n", line))
    return frames, errors


def partial_tail_bytes(data):
    """Bytes dropped as the unterminated tail of a serial capture: the bytes
    after the last newline when they do not form a complete frame, else 0."""
    if _tail_is_frame(data):
        return 0
    nl = data.rfind(b"\n")
    return len(data) - (nl + 1) if nl >= 0 else len(data)


def queue_backlog(step_sizes, baud_bps, step_ms=10):
    """Serial-queue backlog for a recorded run (contract measurement).

    Each step enqueues its telemetry byte count, then the link drains
    baud_bps/10 payload bytes per step (10 bits per byte, step_ms period).
    The backlog never goes below zero. Returns the per-step budget, the
    maximum backlog, the number of steps whose own bytes exceed the budget,
    and the final backlog."""
    budget = baud_bps / 10.0 / (1000.0 / step_ms)
    backlog = 0.0
    max_backlog = 0.0
    over = 0
    for n in step_sizes:
        backlog += float(n)
        if n > budget:
            over += 1
        backlog = max(0.0, backlog - budget)
        max_backlog = max(max_backlog, backlog)
    return {"budget_bytes_per_step": budget,
            "max_backlog_bytes": max_backlog,
            "over_budget_steps": over,
            "final_backlog_bytes": backlog}


def frames_by_step(frames):
    """Group parsed frames into {step: [Frame,...]} preserving order.

    H frames carry no step; they belong to the block of the step that follows
    them (the encoder emits H first inside steps 1 and 501)."""
    out = {}
    pending_h = []
    for fr in frames:
        if fr.type == "H":
            pending_h.append(fr)
            continue
        step = fr.step if fr.step is not None else 0
        out.setdefault(step, []).extend(pending_h)
        pending_h = []
        out[step].append(fr)
    if pending_h:
        out.setdefault(0, []).extend(pending_h)
    return out


# ---------------------------------------------------------------------------
# Reference encoder (contract text only, independent of the C implementation)
# ---------------------------------------------------------------------------

def _frame_open(parts, ftype):
    parts.append("$T,%s," % ftype)


def _frame_close(parts):
    body = "".join(parts).encode("ascii")
    x = checksum(body[1:])          # bytes between '$' and '*'
    parts.append("*%02X\n" % x)
    return "".join(parts)


def _f32(bits_or_float):
    """f32 bit-pattern int or Python float -> 8 uppercase hex digits."""
    if isinstance(bits_or_float, float):
        return f32_bits(bits_or_float)
    return "%08X" % (int(bits_or_float) & 0xFFFFFFFF)


# C enum firmware/core/mission/status.h: SelfCheck reason codes.
SELFCHECK_CODES = {"": 0, "CONFIG": 1, "ESTOP": 2, "WHEEL": 3, "IMU": 4,
                   "BIAS": 5, "ROUTE": 6, "VISION": 7, "ARM": 8, "TOOL": 9}


def _selfcheck_code(value):
    if isinstance(value, str):
        return SELFCHECK_CODES.get(value, 0)
    return int(value)


class ReferenceEncoder:
    """Stateful encoder mirroring the contract's emission rules.

    ``encode(step, status, config)`` returns the step's whole block as bytes.
    ``step``/``status``/``config`` are plain dicts; floats may be given as
    Python floats or as f32 bit-pattern ints (``_f32`` accepts both).
    Encoder state (previous A/C/S contents, pending drops) persists across
    calls, like the C encoder's statics. ``port_result(accepted, frames,
    bytes)`` feeds the X accounting.
    """

    def __init__(self, port_mask=0xFFFF):
        self.have_a = self.have_c = self.have_s = False
        self.prev_a = None
        self.prev_c = None
        self.prev_s = None
        self.pending_frames = 0
        self.pending_bytes = 0
        self.port_mask = int(port_mask)   # CarPorts bitmask reported by H

    # -- helpers ---------------------------------------------------------
    @staticmethod
    def _a_content(arm):
        flags = ((1 if arm.get("valid") else 0) | (2 if arm.get("moving") else 0) |
                 (4 if arm.get("limit_fault") else 0) | (8 if arm.get("contact") else 0) |
                 (16 if arm.get("holding") else 0))
        return (arm.get("applied_id", 0), _f32(arm.get("actual_yaw", 0)),
                _f32(arm.get("actual_lift", 0)), _f32(arm.get("actual_slide", 0)),
                _f32(arm.get("actual_gap", 0)), flags)

    @staticmethod
    def _c_content(cmd):
        return (cmd.get("id", 0), cmd.get("axes", 0), _f32(cmd.get("yaw", 0)),
                _f32(cmd.get("lift", 0)), _f32(cmd.get("slide", 0)),
                _f32(cmd.get("gap", 0)), 1 if cmd.get("close") else 0)

    @staticmethod
    def _flags(st):
        f = 0
        for bit, name in enumerate(
                ("time_up", "stationary", "wheels_still", "slip",
                 "motion_allowed", "motors_enabled", "route_ready",
                 "vision_alive", "vision_mode_confirmed", "may_hold",
                 "holding", "bias_ready")):
            if st.get(name):
                f |= 1 << bit
        return f

    @staticmethod
    def _s_fields(st):
        tr = st.get("transfer", {})
        scan = st.get("scan", {})
        bt = st.get("base_target", {})
        task = st.get("task", "")
        # Same rule as the C s_task(): printable ASCII only, stop at the first
        # non-printable, at most 15 chars, "-" when empty.
        task_text = ""
        for ch in task:
            if len(task_text) >= 15 or not (0x20 <= ord(ch) <= 0x7E):
                break
            task_text += ch
        if not task_text:
            task_text = "-"
        cargo = st.get("cargo", [0, 0, 0])
        proc = st.get("process", [0, 0, 0])
        buf = st.get("buffer", [0, 0, 0])
        layers = st.get("buffer_layers", [0, 0, 0])
        pose = st.get("pose", {})
        twist = st.get("twist", {})
        values = [
            st.get("state", 0), st.get("stop", 0), st.get("zone", 0),
            st.get("round_id", 0), st.get("elapsed_ms", 0), st.get("idle_ms", 0),
            ReferenceEncoder._flags(st), st.get("loc", 0),
            _f32(pose.get("x_mm", pose.get("x", 0))),
            _f32(pose.get("y_mm", pose.get("y", 0))),
            _f32(pose.get("yaw_rad", pose.get("yaw", 0))),
            _f32(st.get("sigma_major_mm", 0)), _f32(st.get("sigma_yaw_rad", 0)),
            _f32(st.get("gyro_bias", 0)), _f32(st.get("speed_limit_mm_s", 0)),
            _f32(twist.get("vx_mm_s", twist.get("vx", 0))),
            _f32(twist.get("vy_mm_s", twist.get("vy", 0))),
            _f32(twist.get("yaw_rate_rad_s", twist.get("wz", 0))),
            _f32(st.get("lane_clearance_mm", 0)),
            st.get("radar", 0), st.get("failed_stage", 0), st.get("grid_count", 0),
            st.get("turn_fallbacks", 0),
            scan.get("mode", 0), scan.get("station", 0), scan.get("target_id", 0),
            st.get("vision_accepted", 0), st.get("vision_rejected", 0),
            st.get("feature_frames", 0),
            st.get("mission", 0), st.get("mission_fault", 0), st.get("stage", 0),
            st.get("waypoint", 0), st.get("operation", 0),
            tr.get("id", 0), tr.get("station", 0), tr.get("batch", 0),
            tr.get("color", 0), tr.get("slot", 0), tr.get("layer", 0),
            1 if tr.get("pick") else 0, 1 if tr.get("carrier") else 0,
            _f32(bt.get("x_mm", bt.get("x", 0))), _f32(bt.get("y_mm", bt.get("y", 0))),
            _f32(bt.get("yaw_deg", bt.get("yaw", 0))),
            st.get("grip_stage", 0), st.get("grip_fault", 0),
            *[int(cargo[i]) if i < len(cargo) else 0 for i in range(3)],
            *[int(proc[i]) if i < len(proc) else 0 for i in range(3)],
            *[int(buf[i]) if i < len(buf) else 0 for i in range(3)],
            *[int(layers[i]) if i < len(layers) else 0 for i in range(3)],
            task_text,
            st.get("drill", 0), st.get("follow_state", 0),
            st.get("follow_reached", 0), st.get("now_ms", 0),
            st.get("loc_mode", 0), st.get("fix_pose", 0), st.get("fix_point", 0),
            st.get("fix_rejected", 0), st.get("fix_dropped", 0),
            _f32(st.get("fix_shift_mm", 0.0)),
            st.get("fix_edge", 0),
            st.get("picks", 0), st.get("places", 0),
            _selfcheck_code(st.get("selfcheck", 0)),
            st.get("launch", 0), st.get("qr_search", 0),
            st.get("radar_scans", 0), st.get("route_scan", 0),
        ]
        return [str(v) for v in values]

    @staticmethod
    def _s_triggers(st):
        return (st.get("state", 0), st.get("stop", 0), ReferenceEncoder._flags(st),
                st.get("loc", 0), st.get("mission", 0), st.get("mission_fault", 0),
                st.get("stage", 0), st.get("waypoint", 0), st.get("operation", 0),
                st.get("follow_state", 0), st.get("grip_stage", 0),
                st.get("grip_fault", 0))

    # -- frame emitters ---------------------------------------------------
    def _emit(self, parts):
        return _frame_close(parts)

    def _h(self, step, config):
        p = []
        _frame_open(p, "H")
        p.append("1,%08X,%d,%d,%d" % (int(config.get("config_id", 0)) & 0xFFFFFFFF,
                                   int(config.get("telemetry_level", 0)),
                                   int(config.get("drill", 0)), self.port_mask))
        return self._emit(p)

    def _i(self, step):
        wheel = step.get("wheel", {})
        arm = step.get("arm", {})
        p = []
        _frame_open(p, "I")
        p.append("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d" % (
            step["step"], step.get("now_ms", 0), step.get("buttons", 0),
            1 if step.get("wheel_ok") else 0, wheel.get("ms", 0),
            *[int(wheel.get("pulses", [0] * 4)[i]) for i in range(4)],
            wheel.get("move_id", 0), 1 if wheel.get("move_done") else 0,
            1 if step.get("arm_ok") else 0, arm.get("ms", 0)))
        return self._emit(p)

    def _a(self, step):
        a = step.get("arm", {})
        p = []
        _frame_open(p, "A")
        flags = ((1 if a.get("valid") else 0) | (2 if a.get("moving") else 0) |
                 (4 if a.get("limit_fault") else 0) | (8 if a.get("contact") else 0) |
                 (16 if a.get("holding") else 0))
        p.append("%d,%d,%s,%s,%s,%s,%d" % (
            step["step"], a.get("applied_id", 0), _f32(a.get("actual_yaw", 0)),
            _f32(a.get("actual_lift", 0)), _f32(a.get("actual_slide", 0)),
            _f32(a.get("actual_gap", 0)), flags))
        return self._emit(p)

    def _g(self, step, index):
        g = step.get("gyro", [])[index]
        p = []
        _frame_open(p, "G")
        p.append("%d,%d,%s,%s,%s,%d" % (
            step["step"], g.get("ms", 0), _f32(g.get("ax", 0)),
            _f32(g.get("ay", 0)), _f32(g.get("yaw_rate", 0)),
            1 if g.get("stationary") else 0))
        return self._emit(p)

    def _vr(self, ftype, step, data):
        out = []
        for off in range(0, len(data), 96):
            chunk = data[off:off + 96]
            p = []
            _frame_open(p, ftype)
            p.append("%d,%s" % (step["step"],
                                "".join("%02X" % b for b in chunk)))
            out.append(self._emit(p))
        return out

    def _e(self, step):
        e = step.get("sense", {})
        ok = 1 if step.get("sense_ok") else 0
        flags = ((1 if e.get("aligned") else 0) |
                 (2 if e.get("placement_confirmed") else 0)) if ok else 0
        tgt = e.get("target", {})
        p = []
        _frame_open(p, "E")
        p.append("%d,%d,%d,%d,%d,%d,%d,%s,%s,%s,%s,%d,%d" % (
            step["step"], ok,
            e.get("target_id", 0) if ok else 0,
            e.get("target_frame_id", 0) if ok else 0,
            e.get("alignment_frame_id", 0) if ok else 0,
            e.get("target_camera_id", 0) if ok else 0,
            e.get("alignment_camera_id", 0) if ok else 0,
            _f32(tgt.get("yaw", 0)) if ok else "00000000",
            _f32(tgt.get("lift", 0)) if ok else "00000000",
            _f32(tgt.get("slide", 0)) if ok else "00000000",
            _f32(tgt.get("gap", 0)) if ok else "00000000",
            e.get("checked_transfer", 0) if ok else 0, flags))
        return self._emit(p)

    def _o(self, step, status_crc):
        kind = step.get("wheel_kind", 0)
        w = []
        for i in range(4):
            if kind == 2:
                w.append(str(int(step.get("rel_pulses", [0] * 4)[i])))
            elif kind == 1:
                w.append(_f32(step.get("rpm", [0.0] * 4)[i]))
            else:
                w.append(_f32(0))
        vision = step.get("vision_out", b"")
        radar = step.get("radar_out", b"")
        p = []
        _frame_open(p, "O")
        p.append("%d,%d,%d,%s,%d,%d,%04X,%d,%04X,%s" % (
            step["step"], step.get("calls", 0), kind, ",".join(w),
            step.get("rel_move_id", 0) if kind == 2 else 0,
            len(vision), crc16_ccitt(vision),
            len(radar), crc16_ccitt(radar), status_crc))
        return self._emit(p)

    def _c(self, step):
        c = step.get("arm_cmd", {})
        p = []
        _frame_open(p, "C")
        p.append("%d,%d,%d,%s,%s,%s,%s,%d" % (
            step["step"], c.get("id", 0), c.get("axes", 0),
            _f32(c.get("yaw", 0)), _f32(c.get("lift", 0)),
            _f32(c.get("slide", 0)), _f32(c.get("gap", 0)),
            1 if c.get("close") else 0))
        return self._emit(p)

    # -- entry point -------------------------------------------------------
    def encode(self, step, status, config, capacity=None):
        """Encode one step; returns the block bytes, b"" at level 0, or
        ("drop", frames, nbytes) when the block exceeds ``capacity`` —
        mirroring Telemetry_Encode's (size_t)-1 path. Encoder state advances
        exactly as the C encoder's does, drop or not."""
        level = int(config.get("telemetry_level", 0))
        if not level:
            return b""
        out = []
        frames = 0
        sn = int(step["step"])
        # status_crc covers the S field text at level 2 regardless of S emission.
        status_crc = crc32_text(",".join(self._s_fields(status))) if level >= 2 else "00000000"
        if level >= 1 and (sn == 1 or sn % 500 == 1):
            out.append(self._h(step, config))
            frames += 1
        if level >= 2:
            out.append(self._i(step))
            frames += 1
            arm = step.get("arm", {})
            cur_a = self._a_content(arm)
            if not self.have_a or cur_a != self.prev_a:
                self.prev_a = cur_a
                self.have_a = True
                out.append(self._a(step))
                frames += 1
            gyro = step.get("gyro", [])
            for index in range(min(int(step.get("gyro_count", 0)),
                                   len(gyro), 8)):
                out.append(self._g(step, index))
                frames += 1
            out.extend(self._vr("V", step, step.get("vision", b"")))
            frames += (len(step.get("vision", b"")) + 95) // 96
            out.extend(self._vr("R", step, step.get("radar", b"")))
            frames += (len(step.get("radar", b"")) + 95) // 96
            if step.get("sense_called"):
                out.append(self._e(step))
                frames += 1
            out.append(self._o(step, status_crc))
            frames += 1
            if step.get("arm_cmd_called"):
                cur_c = self._c_content(step.get("arm_cmd", {}))
                if not self.have_c or cur_c != self.prev_c:
                    self.prev_c = cur_c
                    self.have_c = True
                    out.append(self._c(step))
                    frames += 1
        if level >= 1:
            cur_s = self._s_triggers(status)
            if sn == 1 or sn % 5 == 0 or not self.have_s or cur_s != self.prev_s:
                p = []
                _frame_open(p, "S")
                p.append(str(sn) + "," + ",".join(self._s_fields(status)))
                out.append(self._emit(p))
                frames += 1
            self.prev_s = cur_s
            self.have_s = True
        if self.pending_frames:
            p = []
            _frame_open(p, "X")
            p.append("%d,%d,%d" % (sn, self.pending_frames, self.pending_bytes))
            out.append(self._emit(p))
            frames += 1
        data = "".join(out).encode("ascii")
        if capacity is not None and len(data) > capacity:
            return ("drop", frames, len(data))
        return data

    def port_result(self, accepted, frames, nbytes):
        if accepted:
            self.pending_frames = 0
            self.pending_bytes = 0
        else:
            self.pending_frames += frames
            self.pending_bytes += nbytes


# ---------------------------------------------------------------------------
# Decoding helpers for replay and the decode CLI
# ---------------------------------------------------------------------------

def frame_dict(frame):
    """Parsed Frame -> {type, step, fields-as-typed-values} for replay."""
    f = frame.fields
    t = frame.type
    out = {"type": t, "step": frame.step, "raw": frame.raw}
    try:
        if t == "H":
            out.update(ver=int(f[0]), config_id=f[1], level=int(f[2]),
                       drill=int(f[3]),
                       ports=int(f[4]) if len(f) > 4 else None)
        elif t == "I":
            out.update(now_ms=int(f[1]), buttons=int(f[2]), wheel_ok=int(f[3]),
                       wheel_ms=int(f[4]), pulses=[int(x) for x in f[5:9]],
                       move_id=int(f[9]), move_done=int(f[10]),
                       arm_ok=int(f[11]), arm_ms=int(f[12]))
        elif t == "A":
            out.update(applied_id=int(f[1]),
                       yaw=bits_f32(f[2]), lift=bits_f32(f[3]),
                       slide=bits_f32(f[4]), gap=bits_f32(f[5]),
                       flags=int(f[6]))
        elif t == "G":
            out.update(ms=int(f[1]), ax=bits_f32(f[2]), ay=bits_f32(f[3]),
                       yaw_rate=bits_f32(f[4]), stationary=int(f[5]))
        elif t == "V" or t == "R":
            out.update(data=bytes.fromhex(f[1]))
        elif t == "E":
            out.update(ok=int(f[1]), target_id=int(f[2]),
                       target_frame_id=int(f[3]), alignment_frame_id=int(f[4]),
                       target_camera_id=int(f[5]), alignment_camera_id=int(f[6]),
                       yaw=bits_f32(f[7]), lift=bits_f32(f[8]),
                       slide=bits_f32(f[9]), gap=bits_f32(f[10]),
                       checked_transfer=int(f[11]), flags=int(f[12]))
        elif t == "O":
            w = f[3:7]
            kind = int(f[2])
            if kind == 2:
                wvals = [int(x) for x in w]
            else:
                wvals = [bits_f32(x) for x in w]
            out.update(calls=int(f[1]), kind=kind, w=wvals,
                       move_id=int(f[7]), vision_len=int(f[8]),
                       vision_crc=f[9], radar_len=int(f[10]),
                       radar_crc=f[11], status_crc=f[12])
        elif t == "C":
            out.update(id=int(f[1]), axes=int(f[2]), yaw=bits_f32(f[3]),
                       lift=bits_f32(f[4]), slide=bits_f32(f[5]),
                       gap=bits_f32(f[6]), close=int(f[7]))
        elif t == "X":
            out.update(dropped_frames=int(f[1]), dropped_bytes=int(f[2]))
        elif t == "S":
            out.update(s_fields=list(f[1:])
                       + [None] * (len(S_NAMES) - (len(f) - 1)))
    except (ValueError, IndexError, struct.error):
        pass
    return out


def decode_line(frame, max_s_fields=None):
    """Human-readable one-line decode of a parsed frame (for `telemetry decode`)."""
    d = frame_dict(frame)
    t = d["type"]
    if t == "S":
        names = S_NAMES
        parts = []
        for i, name in enumerate(names):
            if i >= len(d["s_fields"]) or d["s_fields"][i] is None:
                break
            text = d["s_fields"][i]
            if name in S_FLOAT_FIELDS:
                text = "%.6g" % bits_f32(text)
            elif name in _S_ENUMS:
                try:
                    v = int(text)
                except ValueError:
                    v = -1
                table = _S_ENUMS[name]
                if 0 <= v < len(table):
                    text = "%s(%d)" % (table[v], v)
            parts.append("%s=%s" % (name, text))
        return "S step=%d %s" % (d["step"], " ".join(parts))
    if t in ("V", "R"):
        return "%s step=%d bytes=%d" % (t, d["step"], len(d["data"]))
    return "%s %s" % (t, " ".join(str(v) for k, v in d.items()
                                 if k not in ("type", "step", "raw")))


def decode(data, limit=None):
    """Decode a .tlm stream to human-readable lines (generator)."""
    frames, _ = parse_stream(data)
    for i, fr in enumerate(frames):
        if limit is not None and i >= limit:
            break
        yield decode_line(fr)


def main(argv=None):
    import argparse
    import sys
    parser = argparse.ArgumentParser(prog="host.tools.telemetry",
                                   description="Telemetry contract v1 tools")
    sub = parser.add_subparsers(dest="command", required=True)
    dec = sub.add_parser("decode", help="print human-readable frames")
    dec.add_argument("file", help=".tlm file (use - for stdin)")
    dec.add_argument("--limit", type=int, default=None)
    dec.add_argument("--errors", action="store_true",
                     help="also print parse errors to stderr")
    args = parser.parse_args(argv)
    if args.command == "decode":
        if args.file == "-":
            data = sys.stdin.buffer.read()
        else:
            with open(args.file, "rb") as fh:
                data = fh.read()
        frames, errors = parse_stream(data)
        for i, fr in enumerate(frames):
            if args.limit is not None and i >= args.limit:
                break
            sys.stdout.write(decode_line(fr) + "\n")
        if args.errors:
            for err in errors:
                print("line %d: %s" % (err["line"], err["error"]),
                      file=sys.stderr)
        return 0
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
