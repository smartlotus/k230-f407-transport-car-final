"""Competition display adapters for the console and the 800 × 480 CanMV LCD."""

from app.task.task_parser import parse_task


class ConsoleDisplay:
    def __init__(self, output=None):
        self.output = output or print
        self.task = None
        self.counters = None

    def show_task(self, task):
        payload = task.get("payload") if isinstance(task, dict) else getattr(task, "payload", task)
        self.task = payload
        self.output("TASK " + str(payload))

    def show_stats(self, counters):
        counters = counters.as_dict() if hasattr(counters, "as_dict") else dict(counters)
        picks, placements = counters.get("picks"), counters.get("placements")
        if type(picks) is not int or type(placements) is not int or picks < 0 or placements < 0:
            raise ValueError("confirmed nonnegative counters required")
        self.counters = dict(counters)
        self.output("STATS picks=%d placements=%d" % (picks, placements))


class MissionLCD:
    """Draw a confirmed mission snapshot to a caller-owned CanMV image."""

    def __init__(self, canvas, present):
        if (canvas.width(), canvas.height()) != (800, 480):
            raise ValueError("MissionLCD requires an 800 x 480 canvas")
        self.canvas = canvas
        self.present = present
        self._shown = None

    def reset(self):
        """Clear the previous round after the controller starts a new round."""
        self._render(None, 0, 0)

    def show_task(self, task):
        """Show a confirmed QR task before the first material transfer."""
        task = parse_task(task).payload
        if self._shown is None or self._shown[0] != task:
            self._render(task, 0, 0)

    def show_stats(self, counters):
        if self._shown is None or self._shown[0] is None:
            raise ValueError("Confirm a task before showing its counts")
        self.show_summary(self._shown[0], counters)

    def show_summary(self, task, counters):
        """Present the controller's complete snapshot, including after reconnect."""
        task = parse_task(task).payload
        counts = counters.as_dict() if hasattr(counters, "as_dict") else counters
        picks, placements = counts.get("picks"), counts.get("placements")
        if (type(picks) is not int or type(placements) is not int
                or not 0 <= placements <= picks <= 12):
            raise ValueError("Expected confirmed mission totals: 0 <= placements <= picks <= 12")
        self._render(task, picks, placements)

    def show_mission(self, task, picks, places, status=""):
        """Render one decoded M frame: task payload or None, counts, status line."""
        if task is not None:
            task = parse_task(task).payload
        if (type(picks) is not int or type(places) is not int
                or not 0 <= places <= picks <= 12):
            raise ValueError("Expected mission counters: 0 <= places <= picks <= 12")
        self._render(task, picks, places, status)

    def _render(self, task, picks, placements, status=""):
        snapshot = task, picks, placements, status
        if self._shown == snapshot:
            return
        canvas = self.canvas
        canvas.draw_rectangle(0, 0, 800, 480, color=(8, 18, 29), fill=True)
        canvas.draw_rectangle(32, 255, 736, 2, color=(88, 128, 152), fill=True)
        label = (171, 210, 226)
        value = (255, 255, 255)
        canvas.draw_string_advanced(32, 16, 32, "任务码", color=label)
        if task is None:
            canvas.draw_string_advanced(32, 94, 60, "等待扫码", color=value)
        else:
            canvas.draw_string_advanced(32, 57, 86, task[:8], color=value)
            canvas.draw_string_advanced(32, 151, 86, task[8:], color=value)
        canvas.draw_string_advanced(32, 276, 38, "正确抓取", color=label)
        canvas.draw_string_advanced(412, 276, 38, "正确放置", color=label)
        canvas.draw_string_advanced(32, 325, 120, "%02d" % picks, color=value)
        canvas.draw_string_advanced(412, 325, 120, "%02d" % placements, color=value)
        if status:
            canvas.draw_string_advanced(32, 448, 28, status, color=label)
        self.present(canvas)
        self._shown = snapshot
