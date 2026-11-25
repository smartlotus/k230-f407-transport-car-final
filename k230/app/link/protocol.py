"""Bounded ASCII UART protocol v2; compatible with CPython and MicroPython.

Wire contract: docs/contracts/protocol-v2.md.
"""
import math
import time
try:
    import json
except ImportError:
    import ujson as json

MAX_LINE = 768
PROTOCOL_VERSION = 2
MODES = ("IDLE", "DRIVE", "QR", "COLOR", "RING", "TOP")
STATUSES = ("OK", "NOT_FOUND", "UNCALIBRATED", "UNAVAILABLE", "ERROR")
KINDS = ("QR", "COLOR", "RING", "TOP")
STATIONS = ("RAW", "PROCESS", "BUFFER")
CAMERAS = ("ARM", "QR")
STATES = ("BOOT", "READY", "RUN", "RETURN", "DONE", "FAULT")
MAX_POINTS = 12
MAX_EDGES = 2
ACK_STATUSES = ("ACK", "BUSY", "DONE", "ERROR", "UNKNOWN", "STOPPED", "PONG")
OBS_FIELDS = ("status", "kind", "camera_id", "frame_id", "timestamp_ms",
              "target_id", "coord_frame", "u_px", "v_px", "x_mm", "y_mm",
              "angle_deg", "score_hint", "stable", "is_simulated",
              "calibration_id", "station", "plane", "image_profile",
              "target_pose_valid", "reason", "raw_payload")


def escape_field(value):
    """Percent-encode reserved ASCII and UTF-8; no lossy profile sanitizing."""
    if value is None or value == "":
        return "-"
    output = []
    for byte in str(value).encode("utf-8"):
        if 32 <= byte <= 126 and byte not in (37, 44, 42, 36):
            output.append(chr(byte))
        else:
            output.append("%%%02X" % byte)
    return "".join(output)


def unescape_field(value):
    if value == "-":
        return None
    output = bytearray()
    index = 0
    while index < len(value):
        if value[index] == "%":
            token = value[index+1:index+3]
            if len(token) != 2 or any(c not in "0123456789ABCDEF" for c in token):
                raise ValueError("bad percent escape")
            output.append(int(token, 16))
            index += 3
        else:
            output.append(ord(value[index]))
            index += 1
    return bytes(output).decode("utf-8")


def _canonical_json(value):
    if isinstance(value, dict):
        return "{" + ",".join(json.dumps(str(k)) + ":" + _canonical_json(value[k]) for k in sorted(value)) + "}"
    if isinstance(value, (list, tuple)):
        return "[" + ",".join(_canonical_json(v) for v in value) + "]"
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError("nonfinite profile")
    return json.dumps(value)


def _reason(value):
    # Diagnostic text is bounded and may be truncated; binding fields are never truncated.
    encoded = escape_field(value)
    if len(encoded) <= 96:
        return encoded
    encoded = encoded[:93]
    while encoded.endswith("%") or (len(encoded) > 1 and encoded[-2] == "%"):
        encoded = encoded[:-1]
    # ASCII replacement prevents cutting a multibyte UTF-8 sequence.
    while True:
        try:
            unescape_field(encoded)
            return encoded + "..."
        except UnicodeError:
            encoded = encoded[:-3]


def _text(value, limit=96):
    if value is None or value == "":
        return "-"
    value = str(value)
    if len(value) > limit or any(ord(c) < 32 or ord(c) > 126 or c in ",*$" for c in value):
        raise ValueError("invalid ASCII field")
    return value


def _uint(value, upper=65535):
    if isinstance(value, bool):
        raise ValueError("boolean integer")
    token = str(value)
    if not token or any(c not in "0123456789" for c in token):
        raise ValueError("invalid integer")
    result = int(token)
    if result > upper:
        raise ValueError("integer range")
    return result


def _number(value):
    if value == "-" or value is None:
        return None
    if isinstance(value, bool):
        raise ValueError("boolean number")
    token = str(value)
    if not token or any(c not in "0123456789+-.eE" for c in token):
        raise ValueError("invalid number encoding")
    result = float(value)
    if not math.isfinite(result) or abs(result) > 10000000:
        raise ValueError("nonfinite/out-of-range number")
    return result


def _bool(value):
    if value == "0":
        return False
    if value == "1":
        return True
    raise ValueError("boolean must be 0/1")


def _optional(value):
    return None if value == "-" else value


def _decode_features(parts, result):
    if len(parts) < 7:
        raise ValueError("feature header count")
    frame_id = _uint(parts[2], 4294967295)
    points, edges = _uint(parts[5], MAX_POINTS), _uint(parts[6], MAX_EDGES)
    if not frame_id or parts[3] != "ARM" or len(parts) != 7 + 4 * points + 6 * edges:
        raise ValueError("feature frame")
    result.update(frame_id=frame_id, cam="ARM", age_ms=_uint(parts[4], 250), points=[], edges=[])
    at = 7
    for unused in range(points):
        result["points"].append((_uint(parts[at], 3), _uint(parts[at+1], 6399),
                                 _uint(parts[at+2], 3599), _uint(parts[at+3], 100)))
        at += 4
    for unused in range(edges):
        result["edges"].append((_uint(parts[at], 2), _uint(parts[at+1], 6399), _uint(parts[at+2], 3599),
                                _uint(parts[at+3], 6399), _uint(parts[at+4], 3599), _uint(parts[at+5], 100)))
        at += 6


def _decode_status(parts, result):
    if len(parts) != 10 or parts[3] not in STATES or parts[4] not in ("1", "2"):
        raise ValueError("status fields")
    task, fault = parts[5], parts[9]
    if task != "-" and (len(task) != 15 or any((c != "+") if i % 4 == 3 else (c not in "123456")
                                               for i, c in enumerate(task))):
        raise ValueError("status task")
    if fault != "-" and (len(fault) > 16 or any(not ("A" <= c <= "Z" or c == "_") for c in fault)):
        raise ValueError("status fault")
    picks, places = _uint(parts[6], 12), _uint(parts[7], 12)
    if places > picks:
        raise ValueError("status counters")
    result.update(round_id=_uint(parts[2]), state=parts[3], zone=int(parts[4]), task=_optional(task),
                  picks=picks, places=places, elapsed_ds=_uint(parts[8]), fault=_optional(fault))


def _decode_body(body):
    parts = body.split(",")
    if len(parts) < 2:
        raise ValueError("field count")
    kind, seq = parts[0], _uint(parts[1])
    result = {"type": kind, "seq": seq}
    if kind == "C":
        if len(parts) != 6:
            raise ValueError("control field count")
        command, first, second, third = parts[2:]
        result.update(command=command, mode=None, target_id=None, station=None)
        if command == "MODE":
            if first not in MODES or (third != "-" and third not in STATIONS):
                raise ValueError("unknown mode or station")
            if second != "-":
                result["target_id"] = _uint(second, 6)
                if result["target_id"] < 1:
                    raise ValueError("target range")
            result.update(mode=first, station=_optional(third))
        elif command == "HELLO":
            if len(second) != 8 or any(c not in "0123456789abcdef" for c in second) or third != "-":
                raise ValueError("hello fields")
            result.update(protocol=_uint(first, 255), config_id=second)
        elif command not in ("STOP", "PING"):
            raise ValueError("unknown control")
        elif (first, second, third) != ("-", "-", "-"):
            raise ValueError("unused control fields")
    elif kind == "A":
        if len(parts) != 5 or parts[3] not in ACK_STATUSES:
            raise ValueError("ack fields")
        result.update(command_seq=_uint(parts[2]), status=parts[3], reason=unescape_field(parts[4]))
    elif kind == "V":
        if len(parts) != 2 + len(OBS_FIELDS):
            raise ValueError("observation field count")
        result.update(zip(OBS_FIELDS, parts[2:]))
        if result["status"] not in STATUSES or result["kind"] not in KINDS:
            raise ValueError("observation enums")
        if result["coord_frame"] not in ("IMAGE_PX", "NONE") or result["camera_id"] not in CAMERAS + ("-",):
            raise ValueError("coordinate frame or camera")
        for name in ("frame_id", "timestamp_ms"):
            if name == "frame_id" and result[name] == "-" and result["status"] != "OK":
                result[name] = None
            else:
                result[name] = _uint(result[name], 4294967295)
        for name in ("u_px", "v_px", "x_mm", "y_mm", "angle_deg", "score_hint"):
            result[name] = _number(result[name])
        for name in ("stable", "is_simulated", "target_pose_valid"):
            result[name] = _bool(result[name])
        for name in ("camera_id", "target_id", "calibration_id", "station", "plane", "image_profile"):
            result[name] = _optional(result[name])
        target = result["target_id"]
        if target is not None and all(c in "0123456789" for c in target):
            result["target_id"] = int(target)
        if result["score_hint"] is not None and not 0 <= result["score_hint"] <= 100:
            raise ValueError("score range")
        if result["x_mm"] is not None or result["y_mm"] is not None:
            raise ValueError("observations carry pixels only")
        result["reason"] = unescape_field(parts[22])
        result["raw_payload"] = unescape_field(parts[23])
        if parts[20] != "-":
            profile = unescape_field(parts[20])
            if profile.startswith("{"):
                try:
                    parsed = json.loads(profile)
                    if isinstance(parsed, dict):
                        profile = parsed
                except ValueError:
                    pass
            result["image_profile"] = profile
    elif kind == "K":
        _decode_features(parts, result)
    elif kind == "M":
        _decode_status(parts, result)
    else:
        raise ValueError("unknown frame type")
    return result


def encode_fields(fields):
    fields = list(fields)
    body = ",".join(_text(v, 384 if fields[0] == "V" and i == 20 else 96) for i, v in enumerate(fields))
    _decode_body(body)
    checksum = 0
    for value in body.encode("ascii"):
        checksum ^= value
    line = ("$%s*%02X\n" % (body, checksum)).encode("ascii")
    if len(line) > MAX_LINE:
        raise ValueError("frame too long")
    return line


def encode_control(seq, command, mode=None, target_id=None, station=None):
    return encode_fields(("C", seq, command, mode, target_id, station))


def encode_ack(seq, status, reason=None, command_seq=None):
    return encode_fields(("A", seq, seq if command_seq is None else command_seq, status, _reason(reason)))


def encode_features(seq, frame_id, age_ms, points=(), edges=()):
    """Points are (kind, u, v, score); edges are (kind, u1, v1, u2, v2, score); pixels in 0.1 px."""
    fields = ["K", seq, frame_id, "ARM", age_ms, len(points), len(edges)]
    for row, size in [(r, 4) for r in points] + [(r, 6) for r in edges]:
        if len(row) != size:
            raise ValueError("feature row")
        fields.extend(row)
    return encode_fields(fields)


def encode_status(seq, round_id, state, zone, task, picks, places, elapsed_ds, fault=None):
    return encode_fields(("M", seq, round_id, state, zone, task, picks, places, elapsed_ds, fault))


def encode_observation(seq, observation):
    fields = ["V", seq]
    for key in OBS_FIELDS:
        value = observation.get(key)
        if key in ("stable", "is_simulated", "target_pose_valid"):
            if key == "target_pose_valid" and value is None:
                value = False
            if not isinstance(value, bool):
                raise ValueError("explicit boolean required: " + key)
            value = "1" if value else "0"
        if key == "image_profile" and value is not None:
            value = escape_field(_canonical_json(value) if isinstance(value, dict) else value)
        elif key == "reason":
            value = _reason(value)
        elif key == "raw_payload":
            value = escape_field(value)
        fields.append(value)
    return encode_fields(fields)


class StreamParser:
    """One sender session. Sequences wrap; a C HELLO always starts a new session."""
    def __init__(self, max_line=MAX_LINE, timeout_ms=250):
        self.max_line = min(max_line, MAX_LINE)
        self.timeout_ms = timeout_ms
        self.buffer = bytearray()
        self.last_seq = None
        self.started_ms = None
        self.rejected = 0

    def reset_session(self, motors_disabled=False):
        if not motors_disabled:
            raise ValueError("session reset requires disabled motors")
        self.last_seq = None
        self.buffer = bytearray()
        self.started_ms = None

    def expire(self, now_ms):
        elapsed = (time.ticks_diff(now_ms, self.started_ms) if hasattr(time, "ticks_diff") else now_ms - self.started_ms) if self.started_ms is not None else 0
        if self.started_ms is not None and elapsed > self.timeout_ms:
            self.buffer = bytearray()
            self.started_ms = None
            self.rejected += 1

    def feed(self, data, now_ms=0):
        self.expire(now_ms)
        output = []
        for value in data:
            if value == 36:
                self.buffer = bytearray(b"$")
                self.started_ms = now_ms
                continue
            if not self.buffer:
                continue
            self.buffer.append(value)
            if len(self.buffer) > self.max_line:
                self.buffer = bytearray()
                self.started_ms = None
                self.rejected += 1
                continue
            if value != 10:
                continue
            line = bytes(self.buffer)
            self.buffer = bytearray()
            self.started_ms = None
            try:
                if len(line) < 7 or line[-4] != 42:
                    raise ValueError("framing")
                supplied = line[-3:-1].decode("ascii")
                if len(supplied) != 2 or any(c not in "0123456789ABCDEF" for c in supplied):
                    raise ValueError("checksum encoding")
                body = line[1:-4]
                checksum = 0
                for byte in body:
                    checksum ^= byte
                if checksum != int(supplied, 16):
                    raise ValueError("checksum")
                text = body.decode("ascii")
                for i, token in enumerate(text.split(",")):
                    if not token:
                        raise ValueError("empty field")
                    _text(token, 384 if text.startswith("V,") and i == 20 else 96)
                decoded = _decode_body(text)
                hello = decoded["type"] == "C" and decoded["command"] == "HELLO"
                if (self.last_seq is not None and not hello
                        and not 1 <= (decoded["seq"] - self.last_seq) % 65536 <= 32767):
                    raise ValueError("replayed sequence")
                self.last_seq = decoded["seq"]
                output.append(decoded)
            except (ValueError, UnicodeError, OverflowError):
                self.rejected += 1
        return output
