"""Configuration schema, config_id, generated outputs and the coordinate conventions."""
import copy
import importlib.util
import json
import math
import subprocess
import sys
import unittest

from host.ref import frames
from host.tools import gen_config
from tools import hostcc

ROOT = gen_config.ROOT


def run_tool(*args):
    return subprocess.run([sys.executable, "-B", "-m", "host.tools.gen_config", *args], cwd=ROOT,
                          capture_output=True, text=True)


class ConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = gen_config.load()
        cls.values = gen_config.validate(cls.config)

    def test_committed_generated_files_match_the_json(self):
        result = run_tool("--check")
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_config_id_follows_values_and_ignores_notes(self):
        base = gen_config.config_id(self.values)
        self.assertRegex(base, r"^[0-9a-f]{8}$")
        for path in ("vehicle.wheels.radius_mm", "field.landmarks_mm", "mission.allow_skip"):
            changed = copy.deepcopy(self.config)
            node = changed
            for key in path.split("."):
                node = node[key]
            node["value"] = 35 if path.endswith("radius_mm") else (node["value"][1:] if isinstance(node["value"], list)
                                                                   else not node["value"])
            self.assertNotEqual(gen_config.config_id(gen_config.validate(changed)), base, path)
        noted = copy.deepcopy(self.config)
        noted["vehicle"]["wheels"]["radius_mm"]["note"] = "re-measured, same value"
        noted["vehicle"]["wheels"]["radius_mm"]["source"] = "MEASURED"
        self.assertEqual(gen_config.config_id(gen_config.validate(noted)), base)

    def test_schema_rejects_bad_sources_and_value_source_mismatch(self):
        for mutate in (lambda c: c["site"]["qr_board_y_mm"].update(source="GUESSED"),
                       lambda c: c["site"]["qr_board_y_mm"].update(value=None),
                       lambda c: c["board"]["imu_uart"].update(value="UART4"),
                       lambda c: c["site"]["qr_board_y_mm"].pop("unit"),
                       lambda c: c["site"].update(loose=3)):
            broken = copy.deepcopy(self.config)
            mutate(broken)
            with self.assertRaises(gen_config.ConfigError):
                gen_config.validate(broken)

    def test_mission_time_and_idle_limits_come_from_attachment_2_2(self):
        header = (ROOT / "firmware" / "board" / "config_gen.h").read_text(encoding="utf-8")
        for define in ("CFG_MISSION_TIME_LIMIT_S 180", "CFG_MISSION_IDLE_LIMIT_S 15",
                       "CFG_MISSION_TURNTABLE_IDLE_EXTRA_S 8"):
            self.assertIn(define, header)
        self.assertEqual(self.values["mission.time_limit_s"], 180)
        self.assertEqual(self.values["mission.idle_limit_s"], 15)
        self.assertEqual(self.values["mission.turntable_idle_extra_s"], 8)

    def test_vehicle_target_refuses_unknown_required_values(self):
        result = run_tool("--target", "vehicle", "--check")
        self.assertEqual(result.returncode, 1)
        for path in ("board.k230_tx_pin", "camera_arm.fx_px", "vehicle.wheels.pulses_per_rev"):
            self.assertIn(path, result.stderr)
        self.assertTrue(set(gen_config.REQUIRED_FOR_VEHICLE) <= set(self.values))

    def test_frame_conventions(self):
        self.assertEqual(frames.field_center_to_nav(1.05, 1.05), (150.0, 150.0))     # start zone 1 centre
        self.assertEqual(frames.field_center_to_nav(-1.125, 0.0), (2325.0, 1200.0))  # buffer middle ring
        x, y = frames.body_to_nav((1000.0, 500.0, 0.0), (100.0, 50.0))
        self.assertEqual((x, y), (1100.0, 550.0))  # zero yaw: body axes equal field axes
        x, y = frames.body_to_nav((0.0, 0.0, math.pi / 2), (0.0, 1.0))
        self.assertAlmostEqual(x, -1.0)  # positive yaw turns body +Y towards field -X
        self.assertAlmostEqual(y, 0.0)
        for theta, expected in ((0.0, (0.0, 1.0)), (-math.pi / 2, (1.0, 0.0)), (math.pi / 2, (-1.0, 0.0))):
            ax, ay = frames.arm_direction(theta)
            self.assertAlmostEqual(ax, expected[0])
            self.assertAlmostEqual(ay, expected[1])

    def test_field_map_is_in_the_navigation_frame(self):
        landmarks = [tuple(row) for row in self.values["field.landmarks_mm"]]
        self.assertEqual(len(landmarks), 32)
        self.assertIn((1, 2325.0, 1200.0), landmarks)                   # buffer middle ring on the left
        self.assertIn((1, 1200.0, 2325.0), landmarks)                   # process middle ring at the bottom
        blue = {(x, y) for kind, x, y in landmarks if kind == 2}
        self.assertEqual(blue, {(0.0, 0.0), (0.0, 300.0), (300.0, 0.0), (300.0, 300.0),            # start zone 1
                                (0.0, 2100.0), (0.0, 2400.0), (300.0, 2100.0), (300.0, 2400.0)})  # start zone 2
        self.assertEqual(self.values["field.nodes_mm"][0], [150, 150])
        self.assertTrue(all(0 <= v <= 2400 for row in landmarks for v in row[1:]))
        self.assertEqual(len(self.values["field.lane_clearance_mm"]),
                         len(self.values["field.path_edges"]))
        self.assertEqual(len(self.values["field.turn_clearance_mm"]),
                         len(self.values["field.nodes_mm"]))

    def test_c_header_and_k230_module_carry_the_same_values(self):
        source = ROOT / "build" / "host" / "config_probe.c"
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_text('#include "config_gen.h"\n#include <stdio.h>\n'
                          'static const float marks[][3] = CFG_FIELD_LANDMARKS_MM;\n'
                          'static const int nodes[][2] = CFG_FIELD_NODES_MM;\n'
                          'int main(void) { printf("%08x %s %d %d %.2f %.2f %d %d %d %.3f\\n", CFG_CONFIG_ID, '
                          'CFG_CONFIG_ID_TEXT, CFG_FIELD_LANDMARKS_MM_COUNT, (int)(sizeof(marks) / sizeof(marks[0])), '
                          '(double)marks[0][1], (double)marks[0][2], nodes[8][0], CFG_UNKNOWN_COUNT, '
                          'CFG_VEHICLE_WHEELS_PULSES_PER_REV_UNKNOWN, (double)CFG_MISSION_LOCALIZER_K_ALONG); return 0; }\n')
        exe = hostcc.build([source], "config_probe", includes=[ROOT / "firmware" / "board"])
        row = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.split()
        cid = gen_config.config_id(self.values)
        first = self.values["field.landmarks_mm"][0]
        self.assertEqual(row[:4], [cid, cid, "32", "32"])
        self.assertEqual([float(row[4]), float(row[5])], first[1:])
        self.assertEqual(row[6:], ["2050", str(len(gen_config.unknown(self.values))), "1", "0.020"])
        spec = importlib.util.spec_from_file_location("config_gen", gen_config.K230)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.assertEqual(module.CONFIG_ID, cid)
        self.assertEqual((module.CAMERA_ARM_WIDTH_PX, module.CAMERA_ARM_HEIGHT_PX), (640, 360))
        self.assertIsNone(module.BOARD_K230_TX_PIN)


if __name__ == "__main__":
    unittest.main()
