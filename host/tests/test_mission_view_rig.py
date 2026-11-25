"""M3-3 rig integration: the real car core drives MissionView on the K230 side.

A full round ends with the task code and 12/12 on the recording canvas; the
estop scenario ends with ESTOP in the status line.
"""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for entry in (str(ROOT), str(ROOT / "k230")):
    if entry not in sys.path:
        sys.path.insert(0, entry)

from app.display.display_port import MissionLCD
from app.display.mission_view import MissionView
from host.sim.kin.rig import Rig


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


def has(text, *subs):
    return all(any(sub in item for item in text) for sub in subs)


class MissionViewRigTests(unittest.TestCase):
    def _rig_with_screen(self, **kwargs):
        rig = Rig(**kwargs)
        self.frames = []
        canvas = RecordingCanvas()
        lcd = MissionLCD(canvas, lambda c: self.frames.append(list(c.text)))
        lcd.reset()
        view = MissionView(lcd, lambda: rig.clock[0])
        return rig, view

    def test_full_round_ends_on_task_and_12_12(self):
        rig, view = self._rig_with_screen()

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
        rig.on_tick = press
        st = rig.run(display=view)
        self.assertEqual(st["state"], "DONE")
        self.assertEqual((st["picks"], st["places"]), (12, 12))
        self.assertTrue(self.frames)
        last = self.frames[-1]
        self.assertIn("521+231+", last)
        self.assertIn("125+312", last)
        self.assertIn("12", last)
        self.assertTrue(has(last, "DONE"))
        # The task code appeared on screen once the QR scan was accepted.
        self.assertTrue(any("521+231+" in f for f in self.frames))

    def test_estop_ends_with_reason_on_screen(self):
        rig, view = self._rig_with_screen(fault="link-loss")

        def press(r, st):
            if st["state"] == "READY":
                r.buttons["start"] = 1
        rig.on_tick = press
        st = rig.run(display=view)
        self.assertEqual(st["state"], "FAULT")
        last = self.frames[-1]
        self.assertTrue(has(last, "FAULT", "ESTOP"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
