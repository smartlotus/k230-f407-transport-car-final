import unittest

from support.mission_engine.mission_state import MissionEngine
from app.task.task_parser import parse_task
from app.display.display_port import MissionLCD
from support.mission_engine.camera_sim import CameraSim
from support.mission_engine.field_sim import FieldSim
from support.mission_engine.motion_sim import MotionSim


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


class MissionDisplayTests(unittest.TestCase):
    task = "651+312+165+213"

    def setUp(self):
        self.frames = []
        self.screen = MissionLCD(RecordingCanvas(), lambda canvas: self.frames.append(list(canvas.text)))
        self.screen.reset()

    def run_mission(self, inject=None):
        field = FieldSim(parse_task(self.task), 3, "START_2")
        mission = MissionEngine(MotionSim(field, inject), CameraSim(self.task, inject), display=self.screen)
        return mission.run(self.task, 3, "START_2")

    def test_confirmed_qr_persists_through_return_and_final_counters(self):
        self.assertEqual(self.run_mission()["status"], "DONE")
        self.assertIn("等待扫码", self.frames[0])
        self.assertEqual(self.frames[1][1:3], ["651+312+", "165+213"])
        self.assertEqual(self.frames[1][-2:], ["00", "00"])
        self.assertEqual(self.frames[-1][1:3], self.frames[1][1:3])
        self.assertEqual(self.frames[-1][-2:], ["12", "12"])

    def test_lost_completion_ack_does_not_count_pick(self):
        report = self.run_mission("ack-loss")
        self.assertEqual(report["status"], "ERROR")
        self.assertEqual(report["counters"], {"picks": 0, "placements": 0})
        self.assertEqual(len(self.frames), 2)
        self.assertEqual(self.frames[-1][-2:], ["00", "00"])

    def test_confirmed_snapshot_reconnect_and_reset(self):
        counts = {"picks": 5, "placements": 3}
        self.screen.show_summary(self.task, counts)
        self.assertEqual(self.frames[-1][-2:], ["05", "03"])
        self.screen.show_summary(self.task, counts)
        self.screen.show_task(self.task)
        self.assertEqual(len(self.frames), 2)
        with self.assertRaises(ValueError):
            self.screen.show_summary(self.task, {"picks": 3, "placements": 4})
        with self.assertRaises(ValueError):
            self.screen.show_task("123+123+456+123")
        self.assertEqual(len(self.frames), 2)
        self.screen.reset()
        self.screen.show_task(self.task)
        self.assertEqual(self.frames[-1][-2:], ["00", "00"])


if __name__ == "__main__":
    unittest.main()
