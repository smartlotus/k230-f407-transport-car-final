"""Motor frame codec and mecanum kinematics (host build of the core)."""
import subprocess
import unittest

from corepaths import INCLUDES, TESTS_C, sources
from tools import hostcc


class ChassisTests(unittest.TestCase):
    def test_zdt_frames_and_mecanum_kinematics(self):
        exe = hostcc.build([TESTS_C / "chassis_host.c", *sources("drivers/zdt_frame.c", "motion/mecanum.c")],
                           "chassis_host", includes=INCLUDES)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("PASS zdt frames and mecanum kinematics", result.stdout)


if __name__ == "__main__":
    unittest.main()
