"""Python reference for the radar v6 wire protocol (docs/contracts/radar-v6.md).

Written from the original client sources in docs/hardware/radar/original/
(radar_v6.h, radar_v6.c). Standard library only, independent of the car library:
tests compare this module, the original C client and firmware/core/radar/Radar.c.
"""
import struct

VERSION = 6
BROADCAST_NODE, DEFAULT_NODE, MAX_NODE = 0, 1, 254
MAX_PAYLOAD = 224
MAX_RAW_FRAME = 9 + MAX_PAYLOAD + 2
MAX_ENCODED_FRAME = MAX_RAW_FRAME + MAX_RAW_FRAME // 254 + 2
MAX_GRID_IDS = 25

CMD_HELLO, CMD_HEARTBEAT, CMD_START, CMD_STOP = 0x01, 0x02, 0x03, 0x04
CMD_SELECT_ZONE, CMD_SET_POSE, CMD_SCAN_LOCKED, CMD_SINGLE_MEASURE = 0x05, 0x06, 0x07, 0x08
CMD_CALIBRATE, CMD_CLEAR, CMD_RESET_CALIBRATION = 0x09, 0x0A, 0x0B
CMD_SAVE_POSE, CMD_GET_PERSISTED_STATE, CMD_PLAN_PATH = 0x11, 0x13, 0x14
CMD_SET_NODE_ID, CMD_SET_POINT_CLOUD_OUTPUT = 0x17, 0x19
EVT_HELLO, EVT_ACK, EVT_STATUS = 0x81, 0x82, 0x83
EVT_SCAN_BEGIN, EVT_SCAN_POINTS, EVT_SCAN_END, EVT_RESULT = 0x84, 0x85, 0x86, 0x87
EVT_CALIBRATION, EVT_STATS, EVT_ERROR = 0x88, 0x89, 0x8A
EVT_OBSTACLE_GRID, EVT_PERSISTED_STATE, EVT_PATH_RESULT = 0x8D, 0x8E, 0x8F

# Names as in link_public_message_type_t (LINK_CMD_* / LINK_EVT_*).
NAMES = {
    0x01: "CMD_HELLO", 0x02: "CMD_HEARTBEAT", 0x03: "CMD_START", 0x04: "CMD_STOP",
    0x05: "CMD_SELECT_ZONE", 0x06: "CMD_SET_POSE", 0x07: "CMD_SCAN_LOCKED",
    0x08: "CMD_SINGLE_MEASURE", 0x09: "CMD_CALIBRATE", 0x0A: "CMD_CLEAR",
    0x0B: "CMD_RESET_CALIBRATION", 0x11: "CMD_SAVE_POSE",
    0x13: "CMD_GET_PERSISTED_STATE", 0x14: "CMD_PLAN_PATH", 0x17: "CMD_SET_NODE_ID",
    0x19: "CMD_SET_POINT_CLOUD_OUTPUT",
    0x81: "EVT_HELLO", 0x82: "EVT_ACK", 0x83: "EVT_STATUS", 0x84: "EVT_SCAN_BEGIN",
    0x85: "EVT_SCAN_POINTS", 0x86: "EVT_SCAN_END", 0x87: "EVT_RESULT",
    0x88: "EVT_CALIBRATION", 0x89: "EVT_STATS", 0x8A: "EVT_ERROR",
    0x8D: "EVT_OBSTACLE_GRID", 0x8E: "EVT_PERSISTED_STATE", 0x8F: "EVT_PATH_RESULT",
}

STATUS_LOCKED = 4      # handle_status(): p[0] == 4 completes a locked 14-turn scan
ERROR_NEED_ZONE = 10   # handle_error_event(): code 10 sends the client back to zone selection


def name(msg_type):
    return NAMES.get(msg_type, "0x%02X" % msg_type)


def crc16(data):
    """CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xFFFF, no reflection, no final xor."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(raw):
    out = bytearray([0])
    code_at, code = 0, 1
    for byte in raw:
        if byte == 0:
            out[code_at] = code
            code_at = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_at] = code
                code_at = len(out)
                out.append(0)
                code = 1
    out[code_at] = code
    return bytes(out)


def cobs_decode(encoded):
    """Raw bytes, or None for a malformed block (zero code byte or a run past the end)."""
    out = bytearray()
    i = 0
    while i < len(encoded):
        code = encoded[i]
        i += 1
        if code == 0 or i + code - 1 > len(encoded):
            return None
        out += encoded[i:i + code - 1]
        i += code - 1
        if code != 0xFF and i < len(encoded):
            out.append(0)
    return bytes(out)


def encode(node, msg_type, sequence, payload=b"", version=VERSION):
    """One wire frame: COBS('L' 'R' version node type seq16 len16 payload crc16) 0x00."""
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD or not 0 <= node <= MAX_NODE:
        raise ValueError("frame out of range")
    raw = (b"LR" + bytes([version, node, msg_type])
           + struct.pack("<HH", sequence & 0xFFFF, len(payload)) + payload)
    raw += struct.pack("<H", crc16(raw))
    return cobs_encode(raw) + b"\x00"


def parse(block):
    """COBS block without its delimiter -> (node, type, sequence, payload) or None.
    Same acceptance as decode_message() in radar_v6.c."""
    raw = cobs_decode(block)
    if (raw is None or len(raw) < 11 or raw[:2] != b"LR" or raw[2] != VERSION
            or raw[3] > MAX_NODE):
        return None
    size = raw[7] | (raw[8] << 8)
    if size > MAX_PAYLOAD or len(raw) != 11 + size:
        return None
    if crc16(raw[:9 + size]) != (raw[9 + size] | (raw[10 + size] << 8)):
        return None
    return raw[3], raw[4], raw[5] | (raw[6] << 8), raw[9:9 + size]


class Splitter:
    """Byte stream -> frames with the discard rule of link_decoder_feed(): a block that
    outgrows MAX_ENCODED_FRAME counts as one bad frame and is dropped up to the next
    delimiter. `good` and `bad` match link_decoder_t.good_frames / bad_frames."""

    def __init__(self):
        self.block = bytearray()
        self.discarding = False
        self.good = self.bad = 0

    def feed(self, data):
        frames = []
        for byte in data:
            if byte == 0:
                if self.discarding:
                    self.discarding = False
                elif self.block:
                    frame = parse(bytes(self.block))
                    if frame is None:
                        self.bad += 1
                    else:
                        self.good += 1
                        frames.append(frame)
                self.block = bytearray()
            elif self.discarding:
                continue
            elif len(self.block) < MAX_ENCODED_FRAME:
                self.block.append(byte)
            else:
                self.bad += 1
                self.block = bytearray()
                self.discarding = True
        return frames


# ---- payload layouts (from the handle_* parsers of radar_v6.c) -------------------
def hello_payload(zone, pose=(0, 0, 0), running=0, firmware=(1, 0), protocol=VERSION,
                  max_points=600):
    """EVT_HELLO, 13 bytes: fw major, fw minor, protocol, session zone (0 = none),
    x i16, y i16, heading_q6 u16 (degrees x 64), running, max scan points u16."""
    return struct.pack("<BBBBhhHBH", firmware[0], firmware[1], protocol, zone,
                       pose[0], pose[1], pose[2], running, max_points)


def parse_hello(payload):
    if len(payload) != 13:
        return None
    major, minor, protocol, zone, x, y, heading, running, points = struct.unpack(
        "<BBBBhhHBH", payload)
    return dict(firmware=(major, minor), protocol=protocol, zone=zone,
                pose=(x, y, heading), running=running, max_points=points)


def persisted_payload(grids, valid=1, source_zone=1, zone1=(150, 2250, 0),
                      zone2=(150, 150, 0), storage_version=1, record_sequence=1):
    """EVT_PERSISTED_STATE, 33 + count bytes. Offsets: storage version u16 @0, record
    sequence u32 @2, source zone @6, grid valid @9, grid count @10, zone-1 pose @11
    (x i16, y i16, heading u16), zone-2 pose @18, grid ids @33. Bytes 7, 8, 17 and
    24..32 are not read by the client and are written as zero here."""
    body = bytearray(33)
    struct.pack_into("<HIB", body, 0, storage_version, record_sequence, source_zone)
    body[9] = valid
    body[10] = len(grids)
    struct.pack_into("<hhH", body, 11, *zone1)
    struct.pack_into("<hhH", body, 18, *zone2)
    return bytes(body) + bytes(grids)


def parse_persisted(payload):
    if len(payload) < 33 or payload[10] > MAX_GRID_IDS or len(payload) != 33 + payload[10]:
        return None
    if any(g > 24 for g in payload[33:]):
        return None
    return dict(storage_version=payload[0] | (payload[1] << 8),
                record_sequence=struct.unpack_from("<I", payload, 2)[0],
                source_zone=payload[6], grid_valid=payload[9], grids=list(payload[33:]),
                zone1=struct.unpack_from("<hhH", payload, 11),
                zone2=struct.unpack_from("<hhH", payload, 18))


def grid_payload(scan_sequence, grids):
    """EVT_OBSTACLE_GRID, 5 + count bytes: scan sequence u32, count, grid ids."""
    return struct.pack("<IB", scan_sequence & 0xFFFFFFFF, len(grids)) + bytes(grids)


def parse_grid(payload):
    """Grid-scan acceptance: ids 0..24 only (0xFF is legal only for CMD_SCAN_LOCKED)."""
    if len(payload) < 5 or payload[4] > MAX_GRID_IDS or len(payload) != 5 + payload[4]:
        return None
    if any(g > 24 for g in payload[5:]):
        return None
    return dict(scan_sequence=struct.unpack_from("<I", payload, 0)[0], grids=list(payload[5:]))


def status_payload(status, mode=0, running=0, frame_count=0, overflow=0):
    """EVT_STATUS, 5 bytes: status, mode, running (0/1), frame count, overflow (0/1)."""
    return bytes([status, mode, running, frame_count, overflow])


def parse_status(payload):
    if len(payload) != 5 or payload[2] > 1 or payload[4] > 1:
        return None
    return dict(status=payload[0], mode=payload[1], running=payload[2],
                frame_count=payload[3], overflow=payload[4])


def describe(node, msg_type, sequence, payload):
    """One line for logs and capture listings."""
    text = "%s node=%d seq=%d" % (name(msg_type), node, sequence)
    p = bytes(payload)
    hello = parse_hello(p) if msg_type == EVT_HELLO else None
    status = parse_status(p) if msg_type == EVT_STATUS else None
    persisted = parse_persisted(p) if msg_type == EVT_PERSISTED_STATE else None
    if hello:
        text += " fw=%d.%d protocol=%d zone=%d pose=(%d,%d,%.2fdeg) running=%d max_points=%d" % (
            hello["firmware"][0], hello["firmware"][1], hello["protocol"], hello["zone"],
            hello["pose"][0], hello["pose"][1], hello["pose"][2] / 64.0, hello["running"],
            hello["max_points"])
    elif msg_type == EVT_ACK and len(p) == 2:
        text += " command=%s result=%d" % (name(p[0]), p[1])
    elif status:
        text += " status=%(status)d mode=%(mode)d running=%(running)d frames=%(frame_count)d " \
                "overflow=%(overflow)d" % status
    elif msg_type == EVT_OBSTACLE_GRID and len(p) >= 5 and len(p) == 5 + p[4]:
        text += " scan=%d grids=%s" % (struct.unpack_from("<I", p, 0)[0], list(p[5:]))
    elif persisted:
        text += " record=%d source_zone=%d grid_valid=%d grids=%s " \
                "zone1=(%d,%d,%.2fdeg) zone2=(%d,%d,%.2fdeg)" % (
                    persisted["record_sequence"], persisted["source_zone"],
                    persisted["grid_valid"], persisted["grids"],
                    persisted["zone1"][0], persisted["zone1"][1], persisted["zone1"][2] / 64.0,
                    persisted["zone2"][0], persisted["zone2"][1], persisted["zone2"][2] / 64.0)
    elif msg_type == EVT_ERROR and len(p) == 3:
        text += " code=%d detail=%d" % (p[0], p[1] | (p[2] << 8))
    elif msg_type == CMD_SELECT_ZONE and len(p) == 1:
        text += " zone=%d" % p[0]
    elif p:
        text += " payload=" + p.hex()
    return text
