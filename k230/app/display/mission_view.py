"""M-frame driven mission display (M3-3).

Turns the decoded status frame into screen content: task code and counters,
a cleared screen on a new round, a link-lost notice that keeps the last
content, and a bottom status line. The LCD itself owns all drawing; this
layer owns the state and redraw decisions.
"""

LINK_LOST_MS = 2000


class MissionView:
    """Feed decoded M frames in through on_status, call tick every loop."""

    def __init__(self, lcd, clock_ms):
        self.lcd = lcd
        self.clock_ms = clock_ms
        self._frame = None          # newest decoded M frame
        self._received_ms = None    # clock time of the newest M frame
        self._round_id = None
        self._link_lost = False

    def on_status(self, status):
        """One decoded M frame (the dict protocol._decode_status produces)."""
        self._frame = status
        self._received_ms = self.clock_ms()
        self._link_lost = False
        self._push()

    def tick(self):
        """Call once per service loop; flags link loss after LINK_LOST_MS."""
        if self._received_ms is None:
            return
        lost = (self.clock_ms() - self._received_ms) > LINK_LOST_MS
        if lost != self._link_lost:
            self._link_lost = lost
            self._push()

    def _push(self):
        m = self._frame or {}
        round_id = m.get("round_id")
        if round_id != self._round_id:
            self._round_id = round_id
            self.lcd.reset()    # a new round starts from a cleared screen
        self.lcd.show_mission(m.get("task"), m.get("picks") or 0,
                              m.get("places") or 0, self._status_line(m))

    def _status_line(self, m):
        parts = []
        zone = m.get("zone")
        if zone in (1, 2):
            parts.append("启停区%d" % zone)
        state = m.get("state") or ""
        if state:
            parts.append(state)
        if self._link_lost:
            parts.append("链路中断")
        else:
            reason = m.get("fault")
            if reason and state in ("BOOT", "FAULT"):
                parts.append(reason)
        return " ".join(parts)
