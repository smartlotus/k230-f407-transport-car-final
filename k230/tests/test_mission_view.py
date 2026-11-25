"""M3-3: MissionView turns decoded M frames into MissionLCD content."""
import unittest

from app.display.display_port import MissionLCD
from app.display.mission_view import MissionView
from app.link.protocol import encode_status
from test_runtime_v2 import run as run_runtime


class RecordingCanvas:
    def __init__(self):
        self.text = []

    def width(self):
        return 800

    def height(self):
        return 480

    def draw_rectangle(self, x, y, width, height, **style):
        if (width, height) == (800, 480):
            self.text.clear()

    def draw_string_advanced(self, x, y, size, text, **style):
        assert x + size * len(text) <= self.width()
        assert y + size <= self.height()
        self.text.append(text)


def mframe(round_id=1, state="RUN", zone=1, task=None, picks=0, places=0,
           fault=None, seq=1):
    return {"type": "M", "seq": seq, "round_id": round_id, "state": state,
            "zone": zone, "task": task, "picks": picks, "places": places,
            "elapsed_ds": 0, "fault": fault}


TASK = "521+231+125+312"


def has(text, *subs):
    return all(any(sub in item for item in text) for sub in subs)


class MissionViewTests(unittest.TestCase):
    def setUp(self):
        self.frames = []
        self.canvas = RecordingCanvas()
        self.lcd = MissionLCD(self.canvas, lambda c: self.frames.append(list(c.text)))
        self.clock = [0]
        self.view = MissionView(self.lcd, lambda: self.clock[0])

    def test_task_counts_and_status_line(self):
        self.view.on_status(mframe(state="RUN", task=TASK, picks=3, places=2))
        text = self.frames[-1]
        self.assertIn("521+231+", text)
        self.assertIn("125+312", text)
        self.assertIn("03", text)
        self.assertIn("02", text)
        self.assertTrue(has(text, "启停区1 RUN"))

    def test_waiting_for_scan_shows_placeholder(self):
        self.view.on_status(mframe(state="READY"))
        self.assertIn("等待扫码", self.frames[-1])
        self.assertTrue(has(self.frames[-1], "启停区1 READY"))

    def test_repeated_frames_do_not_redraw(self):
        frame = mframe(state="RUN", task=TASK, picks=1, places=1)
        self.view.on_status(frame)
        count = len(self.frames)
        self.view.on_status(dict(frame))
        self.view.on_status(dict(frame))
        self.view.tick()
        self.assertEqual(len(self.frames), count)

    def test_link_loss_keeps_content_and_recovers(self):
        self.view.on_status(mframe(state="RUN", task=TASK, picks=5, places=4))
        n = len(self.frames)          # on_status may reset+draw: count relatively
        self.clock[0] += 1999
        self.view.tick()
        self.assertEqual(len(self.frames), n)
        self.clock[0] += 2
        self.view.tick()
        self.assertEqual(len(self.frames), n + 1)
        text = self.frames[-1]
        self.assertTrue(has(text, "链路中断"))
        self.assertIn("521+231+", text)
        self.assertIn("05", text)
        self.assertIn("04", text)
        self.view.tick()          # still lost: no redraw
        self.assertEqual(len(self.frames), n + 1)
        self.clock[0] += 100
        self.view.on_status(mframe(state="RUN", task=TASK, picks=5, places=4, seq=2))
        self.assertEqual(len(self.frames), n + 2)
        self.assertFalse(has(self.frames[-1], "链路中断"))

    def test_link_loss_before_any_frame_is_quiet(self):
        self.clock[0] += 10000
        self.view.tick()
        self.assertEqual(self.frames, [])

    def test_new_round_clears_screen_first(self):
        self.view.on_status(mframe(round_id=1, state="DONE", task=TASK,
                                   picks=12, places=12))
        self.assertIn("12", self.frames[-1])
        before = len(self.frames)
        self.view.on_status(mframe(round_id=2, state="BOOT", zone=1,
                                   picks=0, places=0, seq=2))
        # reset() draws the cleared screen, then the new (empty) content:
        # two presents, and the cleared frame shows 等待扫码 with 00/00.
        self.assertEqual(len(self.frames), before + 2)
        cleared = self.frames[-2]
        self.assertIn("等待扫码", cleared)
        self.assertNotIn("521+231+", cleared)
        self.assertIn("等待扫码", self.frames[-1])

    def test_boot_shows_selfcheck_reason_fault_shows_reason(self):
        self.view.on_status(mframe(state="BOOT", fault="WHEEL"))
        self.assertTrue(has(self.frames[-1], "WHEEL"))
        self.view.on_status(mframe(state="FAULT", fault="ESTOP", seq=2))
        self.assertTrue(has(self.frames[-1], "启停区1 FAULT ESTOP"))

    def test_done_keeps_task_and_counts(self):
        self.view.on_status(mframe(state="DONE", task=TASK, picks=12, places=12))
        self.clock[0] += 5000
        self.view.tick()
        text = self.frames[-1]
        self.assertIn("521+231+", text)
        self.assertIn("12", text)
        self.assertTrue(has(text, "链路中断"))


class RuntimeTickTests(unittest.TestCase):
    """run_loop calls display.tick() every iteration; on_status per new M."""

    def test_tick_runs_every_loop_and_status_once_each(self):
        class View:
            def __init__(self):
                self.statuses = []
                self.ticks = 0

            def on_status(self, status):
                self.statuses.append(status)

            def tick(self):
                self.ticks += 1

        view = View()
        script = [encode_status(1, 3, "READY", 1, None, 0, 0, 0), b"",
                  encode_status(2, 3, "RUN", 1, TASK, 2, 1, 100)]
        run_runtime(script, display=view, limit=8)
        self.assertEqual(view.ticks, 8)
        self.assertEqual([(s["state"], s["picks"]) for s in view.statuses],
                         [("READY", 0), ("RUN", 2)])

    def test_callable_display_still_supported(self):
        shown = []
        script = [encode_status(1, 3, "READY", 1, None, 0, 0, 0)]
        run_runtime(script, display=shown.append, limit=4)
        self.assertEqual(len(shown), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
