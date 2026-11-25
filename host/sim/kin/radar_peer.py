"""Synthetic radar peer for the kin rig.

Decodes the COBS wire frames the car writes, recognises the command type and answers
with the event order of the frozen mission_host.c radar_fixture(): hello -> (zone
select) -> saved + ack -> ack + grid + locked status, then a status every second once
READY. Encoding goes through the real Radar_Encode exported by the car library.
"""
from .binding import radar_encode

# Synthetic peer constants, same as the frozen fixture (mission_host.c `peer`).
VERSION = 0x81
NODE = 1
HELLO_CMD, SELECT_CMD, READ_CMD, SCAN_CMD, HEARTBEAT_CMD = 0x21, 0x22, 0x23, 0x24, 0x25
HELLO_EVT, ACK_EVT, SAVED_EVT, GRID_EVT, STATUS_EVT, ERROR_EVT = 0x61, 0x62, 0x63, 0x64, 0x65, 0x66


def _cobs_block(encoded):
    out = bytearray()
    i = 0
    while i < len(encoded):
        code = encoded[i]
        i += 1
        count = code - 1
        out += encoded[i:i + count]
        i += count
        if code != 255 and i < len(encoded):
            out.append(0)
    return out


def _parse_frame(raw):
    """raw -> (version, node, type, sequence, payload) or None."""
    if len(raw) < 11 or raw[0] != 0x4C or raw[1] != 0x52:  # 'L','R'
        return None
    seq = raw[5] | (raw[6] << 8)
    size = raw[7] | (raw[8] << 8)
    if len(raw) != 11 + size:
        return None
    return raw[2], raw[3], raw[4], seq, bytes(raw[9:9 + size])


class RadarPeer:
    def __init__(self, grids=None, silent=False):
        self.grids = list(grids) if grids is not None else [3]
        self.silent = silent
        self.zone = None          # zone learned from the SELECT command payload
        self.seq = 70             # peer->car sequence space (fixture used 70)
        self.state = "IDLE"       # IDLE HELLO SELECT READ SCAN READY FAULT
        self._pending = bytearray()
        self._last_status_ms = 0
        self._encoded = bytearray()

    # -- wire in -------------------------------------------------------------
    def feed(self, data):
        """Bytes the car wrote on the radar link; 0x00 delimits COBS frames."""
        self._encoded += data
        while True:
            end = self._encoded.find(0)
            if end < 0:
                break
            block = bytes(self._encoded[:end])
            del self._encoded[:end + 1]
            if not block:
                continue
            frame = _parse_frame(bytes(_cobs_block(block)))
            if frame:
                self._command(*frame)

    def _command(self, version, node, msg_type, seq, payload):
        if self.silent:
            return
        commands = {HELLO_CMD: "HELLO", SELECT_CMD: "SELECT", READ_CMD: "READ",
                    SCAN_CMD: "SCAN", HEARTBEAT_CMD: "HB"}
        name = commands.get(msg_type)
        if name is None:
            return
        if name == "HELLO":
            self.state = "HELLO"
            # First answer advertises the *other* zone so a zone-1 car goes through
            # SELECT; a zone-2 car matches at once and skips to READ (fixture order).
            # Radar.c accepts hello_evt only with a 13-byte payload.
            self._send(HELLO_EVT, bytes([1, 0, VERSION, 2]) + bytes(9))
        elif name == "SELECT":
            if payload:
                self.zone = payload[0]
            self._send(ACK_EVT, bytes([SELECT_CMD, 0]))
            self._send(HELLO_EVT, bytes([1, 0, VERSION, self.zone or 2]) + bytes(9))
            self.state = "SELECT"
        elif name == "READ":
            count = len(self.grids)
            saved = bytearray(33)
            saved[10] = count
            saved += bytes(self.grids)
            self._send(SAVED_EVT, bytes(saved))
            self._send(ACK_EVT, bytes([READ_CMD, 0]))
            self.state = "READ"
        elif name == "SCAN":
            self._send(ACK_EVT, bytes([SCAN_CMD, 0]))
            seq4 = self.seq.to_bytes(4, "little")
            self._send(GRID_EVT, seq4 + bytes([len(self.grids)]) + bytes(self.grids))
            self._send(STATUS_EVT, bytes([4, 0, 0, 0, 0]))  # locked status
            self.state = "READY"
            self.seq += 1
        elif name == "HB":
            self._send(STATUS_EVT, bytes([1, 0, 0, 0, 0]))

    def _send(self, evt, payload):
        self._pending += radar_encode(VERSION, NODE, evt, self.seq, payload)
        self.seq = (self.seq + 1) & 0xFFFF or 1

    # -- wire out ------------------------------------------------------------
    def poll(self, now_ms):
        """Periodic traffic: a status frame once a second while READY."""
        if not self.silent and self.state == "READY" and now_ms - self._last_status_ms >= 1000:
            self._last_status_ms = now_ms
            self._send(STATUS_EVT, bytes([1, 0, 0, 0, 0]))
        out = bytes(self._pending)
        self._pending = bytearray()
        return out

    def take(self):
        out = bytes(self._pending)
        self._pending = bytearray()
        return out
