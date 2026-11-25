"""Gripper state machine host fixture (M2-3 drive-view STOW)."""
import subprocess
import unittest

from corepaths import INCLUDES, TESTS_C, sources
from tools import hostcc


class GripperTests(unittest.TestCase):
    def test_stow_and_close_target_retry(self):
        exe = hostcc.build([TESTS_C / "gripper_host.c",
                            *sources("manip/Gripper.c")],
                           "gripper_host", includes=INCLUDES)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("gripper drive-view OK", result.stdout)
        self.assertIn("gripper close-target retry OK", result.stdout)


if __name__ == "__main__":
    unittest.main()
