"""Radar v6 device model for the kin rig and the radar tests.

The radar firmware is not available. This model answers the way the original client
(docs/hardware/radar/original/radar_v6.c) expects to be answered: the wire format and
payload layouts are facts taken from that client, the device behaviour here (what is
sent when, how long a scan takes, whether a heartbeat is answered) is ASSUMED until
the H8 wire captures exist. The unmodified original client reaches DONE against this
model (firmware/tests/test_radar_ref.py).

feed() takes the bytes the car wrote; poll(now_ms) handles them and returns the answer.
"""
from host.ref import radar_v6 as v6


class RadarPeer:
    def __init__(self, grids=None, silent=False, node=v6.DEFAULT_NODE, scan_ms=0,
                 boot_zone=0, heartbeat_ack=False, status_period_ms=0,
                 protocol=v6.VERSION, firmware=(1, 0)):
        self.grids = list(grids) if grids is not None else [3]
        self.silent = silent
        self.node = node
        self.scan_ms = scan_ms                    # duration of the 14-turn grid scan
        self.zone = boot_zone                     # session zone; 0 until CMD_SELECT_ZONE
        self.heartbeat_ack = heartbeat_ack        # the real answer to CMD_HEARTBEAT is unknown
        self.status_period_ms = status_period_ms  # idle EVT_STATUS period; 0 sends none
        self.protocol = protocol
        self.firmware = firmware
        self.poses = {1: (150, 2250, 0), 2: (150, 150, 0)}   # radar frame, within pose_valid()
        self.seq = 1
        self.scan_sequence = 100
        self.saved = None                # grid ids stored by the last grid scan
        self.record = 1
        self.source_zone = 1
        self.scan = None                 # [done_ms, started_ms, last_status_ms] while scanning
        self.scans_started = 0
        self.scans_done = 0
        # Fault injection. Dict entries and set members are consumed by one use.
        self.nack = {}                   # command -> EVT_ACK result code
        self.error_on = {}               # command -> EVT_ERROR code sent instead of the ACK
        self.drop = set()                # event types swallowed once
        self.mangle = {}                 # event type -> function(payload) -> payload
        self.overflow = 0                # number of following scans that end with overflow = 1
        self.grid_first = True           # EVT_OBSTACLE_GRID before the locked EVT_STATUS
        self.extra = []                  # raw byte strings injected ahead of the next answer
        self.log = []                    # (now_ms, "car"|"radar", node, type, sequence, payload)
        self._splitter = v6.Splitter()
        self._inbox = []
        self._out = bytearray()
        self._last_status_ms = 0

    # -- wire in ---------------------------------------------------------------
    def feed(self, data):
        """Bytes the car wrote on the radar link."""
        self._inbox += self._splitter.feed(bytes(data))

    def send(self, now, msg_type, payload, node=None):
        """Queue one event frame (public so tests can inject arbitrary events)."""
        if msg_type in self.drop:
            self.drop.discard(msg_type)
            return
        if msg_type in self.mangle:
            payload = self.mangle.pop(msg_type)(bytes(payload))
        node = self.node if node is None else node
        self.log.append((now, "radar", node, msg_type, self.seq, bytes(payload)))
        self._out += v6.encode(node, msg_type, self.seq, payload)
        self.seq = (self.seq + 1) & 0xFFFF

    def _hello(self, now):
        self.send(now, v6.EVT_HELLO, v6.hello_payload(
            self.zone, self.poses.get(self.zone, (0, 0, 0)), 1 if self.scan else 0,
            firmware=self.firmware, protocol=self.protocol))

    def _command(self, now, node, cmd, sequence, payload):
        self.log.append((now, "car", node, cmd, sequence, bytes(payload)))
        if self.silent or node not in (self.node, v6.BROADCAST_NODE):
            return
        if cmd in self.error_on:
            self.send(now, v6.EVT_ERROR, bytes([self.error_on.pop(cmd), cmd, 0]))
            return
        if cmd in self.nack:
            self.send(now, v6.EVT_ACK, bytes([cmd, self.nack.pop(cmd)]))
            return
        if cmd == v6.CMD_HELLO:
            self._hello(now)
        elif cmd == v6.CMD_HEARTBEAT:
            if self.heartbeat_ack:
                self.send(now, v6.EVT_ACK, bytes([cmd, 0]))
        elif cmd == v6.CMD_SELECT_ZONE:
            if len(payload) != 1 or payload[0] not in (1, 2):
                self.send(now, v6.EVT_ACK, bytes([cmd, 1]))
                return
            self.zone = payload[0]
            self.send(now, v6.EVT_ACK, bytes([cmd, 0]))
            self._hello(now)
        elif cmd == v6.CMD_GET_PERSISTED_STATE:
            self.send(now, v6.EVT_ACK, bytes([cmd, 0]))
            self.send(now, v6.EVT_PERSISTED_STATE, v6.persisted_payload(
                self.saved or [], valid=0 if self.saved is None else 1,
                source_zone=self.source_zone, zone1=self.poses[1], zone2=self.poses[2],
                record_sequence=self.record))
        elif cmd == v6.CMD_SINGLE_MEASURE:
            if self.zone not in (1, 2):
                self.send(now, v6.EVT_ERROR, bytes([v6.ERROR_NEED_ZONE, cmd, 0]))
                return
            self.send(now, v6.EVT_ACK, bytes([cmd, 0]))
            self.scan = [now + self.scan_ms, now, now]
            self.scans_started += 1
        elif cmd == v6.CMD_STOP:
            self.scan = None
            self.send(now, v6.EVT_ACK, bytes([cmd, 0]))
        else:
            self.send(now, v6.EVT_ACK, bytes([cmd, 1]))

    # -- wire out --------------------------------------------------------------
    def poll(self, now):
        """Handle the commands fed since the last call and return the bytes for the car."""
        inbox, self._inbox = self._inbox, []
        for frame in inbox:
            self._command(now, *frame)
        if self.silent:
            self.scan = None
            self._out = bytearray()
            return b""
        if self.scan is not None:
            done, started, last = self.scan
            if now >= done:
                self.scan = None
                self.scans_done += 1
                self.scan_sequence += 1
                if all(grid <= 24 for grid in self.grids):
                    # Only a legal result is stored; an injected illegal grid event
                    # must not poison the persisted record read by the next handshake.
                    self.saved = list(self.grids)
                    self.record += 1
                overflow = 1 if self.overflow else 0
                self.overflow = max(0, self.overflow - 1)
                grid = (v6.EVT_OBSTACLE_GRID, v6.grid_payload(self.scan_sequence, self.grids))
                locked = (v6.EVT_STATUS, v6.status_payload(v6.STATUS_LOCKED, 1, 0, 14, overflow))
                for msg_type, payload in ((grid, locked) if self.grid_first else (locked, grid)):
                    self.send(now, msg_type, payload)
            elif self.scan_ms and now - last >= max(1, self.scan_ms // 14):
                self.scan[2] = now
                turns = min(13, (now - started) * 14 // self.scan_ms)
                self.send(now, v6.EVT_STATUS, v6.status_payload(2, 1, 1, turns, 0))
        if (self.status_period_ms and self.zone and self.scan is None
                and now - self._last_status_ms >= self.status_period_ms):
            self._last_status_ms = now
            self.send(now, v6.EVT_STATUS, v6.status_payload(1, 0, 0, 0, 0))
        out = b"".join(self.extra) + bytes(self._out)
        self.extra = []
        self._out = bytearray()
        return out
