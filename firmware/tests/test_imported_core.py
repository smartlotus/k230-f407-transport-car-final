"""The imported core sources compile cleanly on this host and keep their host fixtures."""
import subprocess
import unittest

from corepaths import CORE, INCLUDES, TESTS_C, sources
from tools import hostcc


class ImportedCoreTests(unittest.TestCase):
    def test_every_core_source_compiles_with_strict_warnings(self):
        flags = ["-std=c11", *hostcc.WARNINGS, "-fsyntax-only", *("-I" + str(i) for i in INCLUDES)]
        files = sorted(CORE.rglob("*.c"))
        self.assertGreaterEqual(len(files), 9)
        for path in files:
            with self.subTest(source=str(path.relative_to(CORE))):
                result = subprocess.run([hostcc.compiler(), *flags, str(path)], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)

    def test_yahboom_receiver_fixtures(self):
        exe = hostcc.build([TESTS_C / "test_yahboom.c", *sources("drivers/yahboom_imu.c", "est/imu_convert.c")],
                           "test_yahboom", includes=INCLUDES)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("PASS 7 Yahboom UART fixtures", result.stdout)


if __name__ == "__main__":
    unittest.main()
