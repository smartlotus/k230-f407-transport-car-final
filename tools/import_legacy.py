"""Import reusable files from the read-only legacy repository and record their provenance.

    python -B tools/import_legacy.py --source <clone of smartlotus/k230-continuous-sim>
    python -B tools/import_legacy.py --archive <clone of smartlotus/k230-continuous-sim at the archive commit>
    python -B tools/import_legacy.py --verify

Frozen entries stay byte-identical to the legacy blob. Derived entries start from a legacy
blob, receive the recorded transform, and are expected to change in later tasks.
--source rewrites the whole manifest from the legacy commits; --archive only appends the
2026-11-21 handoff package on top of the existing manifest.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "IMPORT_MANIFEST.json"
BASE = "59cb5a966179660b4243c0b34df8e80e7af15f31"
R41 = "ce25367286b2257558478101b850ae077456744f"
FW = "firmware/stm32/Transport_car/"
KM = FW + "K230/k230_transport_mvp/"
LEGACY = "firmware/legacy/Transport_car/"
CUBE = "firmware/port/stm32/cube/"

MISSING_INPUTS = [
    {"name": "TopFace board model directory (topface.kmodel, identity.json, output_contract.json)",
     "target": "k230/models/topface/",
     "sha256": {"topface.kmodel": "f9bb4021ec0ca812e2dca333953ba72ca775b1c8a18fccf0f9ac0ec87f241f88"},
     "status": "IMPORTED", "needed_by": ["M4-4"]},
    {"name": "R37 float ONNX field_heatmap.onnx", "target": "assets/models/field_heatmap.onnx",
     "sha256": {"field_heatmap.onnx": "adc397fb5e96472a6750c9dbf2928c0a455bcb4d27a01559383d9794ae7a73c2"},
     "status": "IMPORTED", "needed_by": ["M2-4", "M5-2"]},
    {"name": "Radar peer headers radar_v6.h, radar_startup.h, path_plan.h or a wire capture",
     "target": "docs/hardware/radar/", "sha256": {}, "status": "PARTIAL", "needed_by": ["M3-1"],
     "note": "original client sources radar_v6.c, radar_startup.c and path_plan.c are in "
             "docs/hardware/radar/original/; they take LINK_PROTOCOL_VERSION, LINK_CMD_* and "
             "LINK_EVT_* from the missing radar_v6.h, so the numeric protocol constants are still unknown"},
]

# Legacy K230 modules that the frozen firmware regression imports.
LEGACY_K230 = ("k230/__init__.py k230/f407_bridge.py k230/config.py k230/camera_roles.py k230/main.py "
               "k230/uart_adapter.py k230/field_keypoints.py k230/keypoint_pose.py k230/field_pose.py "
               "ports/__init__.py ports/protocol.py core/__init__.py core/task_parser.py core/types.py "
               "vision/__init__.py vision/common.py").split()

# (commit, legacy tree prefix, new prefix, excluded sub-prefixes)
FROZEN_TREES = [
    (BASE, FW + "Application/", LEGACY + "Application/", ()),
    (BASE, FW + "Bsp/", LEGACY + "Bsp/", ()),
    (BASE, FW + "Link/", LEGACY + "Link/", ()),
    (BASE, FW + "Math/", LEGACY + "Math/", ()),
    (BASE, FW + "tests/", LEGACY + "tests/", ()),
    (BASE, FW + "Core/", CUBE + "Core/", ()),
    (BASE, FW + "Drivers/", CUBE + "Drivers/", ()),
    (BASE, FW + "Middlewares/", CUBE + "Middlewares/", ()),
    (BASE, FW + "cmake/", CUBE + "cmake/", ()),
    (BASE, FW + "MDK-ARM/", CUBE + "MDK-ARM/", ()),
    (BASE, "assets/r2/rules/", "assets/rules/", ()),
    (BASE, "assets/r2/field/", "assets/field/", ()),
    (BASE, "assets/r2/material/", "assets/material/", ()),
    (BASE, "assets/r2/models/", "assets/models/", ()),
    (BASE, "research/car_sim/", "host/sim/blender/car_sim/", ("research/car_sim/evidence/",)),
    (BASE, "k230_transport_mvp/", "host/sim/blender/k230_transport_mvp/", ()),
]
FROZEN_FILES = [
    *[(BASE, FW + name, LEGACY + name) for name in
      ("CMakeLists.txt", "README.md", "COMMUNICATION_PROTOCOL.md", "VISION_IMU_R36.md", "VALIDATION.json")],
    *[(BASE, KM + name, LEGACY + "K230/k230_transport_mvp/" + name) for name in LEGACY_K230],
    *[(BASE, FW + name, CUBE + name) for name in
      ("Transport_car.ioc", "STM32F407xx_FLASH.ld", "startup_stm32f407xx.s", "CMakePresets.json", ".mxproject")],
    (BASE, "assets/r2/SHA256.json", "assets/R2_SHA256.json"),
    (BASE, KM + "models/field_heatmap.kmodel", "k230/models/field_heatmap.kmodel"),
    *[(BASE, "research/field_keypoints/" + name, "research/field_keypoints/" + name) for name in
      ("data.py", "export_onnx.py", "compile_kmodel.py", "README.md", "YAHBOOM_IMU.md", "contract.json",
       "evidence/r37-results.json", "evidence/r37-delivery.json")],
]


def lf(data):
    return data.replace(b"\r\n", b"\n")


def patch(pairs):
    def apply(data):
        text = lf(data).decode("utf-8")
        for old, new, count in pairs:
            if text.count(old) != count:
                raise ValueError("expected %d of %r, found %d" % (count, old, text.count(old)))
            text = text.replace(old, new)
        return text.encode("utf-8")
    return apply


def regex(pairs):
    def apply(data):
        text = lf(data).decode("utf-8")
        for pattern, new, count in pairs:
            text, done = re.subn(pattern, new, text, flags=re.S)
            if done != count:
                raise ValueError("expected %d of %r, found %d" % (count, pattern, done))
        return text.encode("utf-8")
    return apply


MODULES = {  # legacy absolute module -> new module
    "ports.protocol": "app.link.protocol", "ports.event_logger": "app.link.event_logger",
    "ports.display_port": "app.display.display_port",
    "k230.uart_adapter_optimized": "app.link.uart_adapter_optimized", "k230.uart_adapter": "app.link.uart_adapter",
    "k230.camera_manager": "app.cameras.camera_manager", "k230.camera_roles": "app.cameras.camera_roles",
    "k230.uvc_field": "app.cameras.uvc_field", "k230.vision_adapter": "app.perception.vision_adapter",
    "k230.topface_adapter": "app.perception.topface", "k230.topface_service": "bench.topface_service",
    "k230.main": "app.runtime", "k230.config": "app.config",
    "core.task_parser": "app.task.task_parser", "core.types": "app.task.types",
    "core.mission_state": "support.mission_engine.mission_state", "core.stats": "support.mission_engine.stats",
    "core.task_planner": "support.mission_engine.task_planner",
    "sim.camera_sim": "support.mission_engine.camera_sim", "sim.field_sim": "support.mission_engine.field_sim",
    "sim.motion_sim": "support.mission_engine.motion_sim",
}
K230_RELATIVE = {"camera_manager", "camera_roles", "uvc_field", "vision_adapter", "topface_adapter",
                 "uart_adapter", "main"}


def imports(relative_from=None, extra=()):
    """Rewrite import statements for the new package layout; then apply literal patches."""
    def apply(data):
        out = []
        for line in lf(data).decode("utf-8").split("\n"):
            match = re.match(r"(\s*)(from|import)\s+(.*)$", line)
            if match:
                indent, word, rest = match.groups()
                if word == "from":
                    module, _, names = rest.partition(" import ")
                    if module in MODULES:
                        module = MODULES[module]
                    elif module == "vision" or module.startswith("vision."):
                        module = "app.perception" + module[6:]
                    elif module == "k230":
                        module = "app"
                    elif relative_from == "k230" and module == ".":
                        module = "app"
                    elif relative_from == "k230" and module.startswith(".") and module[1:] in K230_RELATIVE:
                        module = MODULES["k230." + module[1:]]
                    line = "%sfrom %s import %s" % (indent, module, names)
                elif rest.split()[0] in MODULES:
                    raise ValueError("plain import of a legacy module: " + line)
            out.append(line)
        text = "\n".join(out)
        for old, new, count in extra:
            if text.count(old) != count:
                raise ValueError("expected %d of %r, found %d" % (count, old, text.count(old)))
            text = text.replace(old, new)
        return text.encode("utf-8")
    return apply


NEEDS_CV = [("import unittest\n", "import unittest\n\ntry:\n    import cv2  # noqa: F401\n    import numpy  # noqa: F401\n"
             "except ImportError:\n    raise unittest.SkipTest(\"needs numpy and OpenCV\")\n", 1)]
C_VECTORS = [('str(root/"stm32/protocol.c"), str(root/"stm32/host_vectors.c"),',
              '"-I", str(root.parent/"firmware/core/link"), str(root.parent/"firmware/core/link/protocol.c"),\n'
              '                                     str(root/"tests/c/host_vectors.c"),', 1)]

# (commit, legacy path, new path, transform, note)
DERIVED = [
    *[(BASE, FW + "Link/" + n, "firmware/core/link/" + n, lf, "") for n in
      ("protocol.c", "protocol.h", "vision_link.c", "vision_link.h")],
    (BASE, FW + "Application/src/TransportMission.c", "firmware/core/mission/TransportMission.c",
     patch([("(TransportMission){.scan = {VISION_IDLE}}",
             "(TransportMission){.scan = {VISION_IDLE, VISION_ANY_STATION, 0u}}", 1)]),
     "explicit initializer so clang -Wextra passes"),
    (BASE, FW + "Application/inc/TransportMission.h", "firmware/core/mission/TransportMission.h", lf, ""),
    (BASE, FW + "Application/src/Gripper.c", "firmware/core/manip/Gripper.c", lf, ""),
    (BASE, FW + "Application/inc/Gripper.h", "firmware/core/manip/Gripper.h", lf, ""),
    (BASE, FW + "Application/src/Navigation.c", "firmware/core/nav/Navigation.c", lf, ""),
    (BASE, FW + "Application/inc/Navigation.h", "firmware/core/nav/Navigation.h", lf, ""),
    (BASE, FW + "Application/src/path_plan.c", "firmware/core/nav/path_plan.c", lf, ""),
    (BASE, FW + "Application/inc/path_plan.h", "firmware/core/nav/path_plan.h", lf, ""),
    (BASE, FW + "Application/src/Radar.c", "firmware/core/radar/Radar.c", lf, ""),
    (BASE, FW + "Application/inc/Radar.h", "firmware/core/radar/Radar.h", lf, ""),
    (BASE, FW + "Application/src/IMU.c", "firmware/core/est/imu_convert.c",
     regex([(r'#include "IMU\.h"', '#include "imu_convert.h"', 1), (r"INS_t INS;\n+", "", 1)]),
     "legacy INS_t global dropped"),
    (BASE, FW + "Application/inc/IMU.h", "firmware/core/est/imu_convert.h",
     regex([(r'#include "PoseFusion\.h"', '#include "imu_sample.h"', 1),
            (r"typedef struct\s*\{\s*float q\[4\];.*?extern INS_t INS;\n+", "", 1),
            (r"__IMU_H", "TRANSPORT_IMU_CONVERT_H", 2)]),
     "sample type moved to imu_sample.h; legacy INS_t dropped"),
    (BASE, "research/field_keypoints/yahboom_imu.c", "firmware/core/drivers/yahboom_imu.c", lf, ""),
    (BASE, "research/field_keypoints/yahboom_imu.h", "firmware/core/drivers/yahboom_imu.h",
     patch([('#include "IMU.h"', '#include "imu_convert.h"', 1)]), ""),
    (BASE, "research/field_keypoints/test_yahboom.c", "firmware/tests/c/test_yahboom.c", lf, ""),
    (BASE, FW + "tests/link_host.c", "firmware/tests/c/link_host.c", lf, ""),
    # K230 application
    (BASE, KM + "ports/protocol.py", "k230/app/link/protocol.py", imports(), ""),
    (BASE, KM + "ports/event_logger.py", "k230/app/link/event_logger.py", imports(), ""),
    (BASE, KM + "k230/uart_adapter.py", "k230/app/link/uart_adapter.py", imports("k230"), ""),
    (BASE, KM + "k230/uart_adapter_optimized.py", "k230/app/link/uart_adapter_optimized.py", imports("k230"), ""),
    (BASE, KM + "k230/camera_manager.py", "k230/app/cameras/camera_manager.py", imports("k230"), ""),
    (BASE, KM + "k230/uvc_field.py", "k230/app/cameras/uvc_field.py", imports("k230"), ""),
    (BASE, KM + "k230/camera_roles.py", "k230/app/cameras/camera_roles.py", imports("k230"), ""),
    (BASE, KM + "k230/config.py", "k230/app/config.py", imports("k230"), ""),
    (BASE, KM + "k230/main.py", "k230/app/runtime.py", imports("k230"), "restructured in M0-5 and M2-1"),
    (BASE, KM + "k230/vision_adapter.py", "k230/app/perception/vision_adapter.py", imports("k230"), ""),
    (BASE, KM + "k230/topface_adapter.py", "k230/app/perception/topface.py", imports("k230"), ""),
    *[(BASE, KM + "vision/" + n + ".py", "k230/app/perception/" + n + ".py", imports(), "") for n in
      ("topface_decode", "qr", "ring", "ring_native", "color", "common", "tracker", "block_detector", "lane",
       "mapping", "top", "ellipse", "ellipse_native")],
    (BASE, KM + "core/task_parser.py", "k230/app/task/task_parser.py", imports(), ""),
    (BASE, KM + "core/types.py", "k230/app/task/types.py", imports(), ""),
    (R41, "k230_transport_mvp/ports/display_port.py", "k230/app/display/display_port.py", imports(),
     "MissionLCD from the R41 branch"),
    (R41, "k230_transport_mvp/run_mission_display.py", "k230/bench/run_mission_display.py", imports(), ""),
    (BASE, KM + "k230/topface_service.py", "k230/bench/topface_service.py", imports("k230"), ""),
    (BASE, "docs/r40-board-integration/native_bench.py", "k230/bench/native_bench_r40.py", lf,
     "R40 board bench kept for reference; replaced by the v2 bench in M2-1"),
    # K230 tests
    *[(BASE, KM + "tests/" + n + ".py", "k230/tests/" + n + ".py", imports(), "") for n in
      ("test_runtime_wire", "test_runtime", "test_camera_manager", "test_task_parser", "test_vision",
       "test_topface_integration")],
    (BASE, KM + "tests/test_protocol.py", "k230/tests/test_protocol.py", imports(extra=C_VECTORS),
     "C vector test now compiles firmware/core/link/protocol.c"),
    (BASE, KM + "stm32/host_vectors.c", "k230/tests/c/host_vectors.c", lf, ""),
    (BASE, KM + "tests/test_ring_native.py", "k230/tests/test_ring_native.py", imports(extra=NEEDS_CV),
     "skips without numpy and OpenCV"),
    (BASE, KM + "tests/test_ellipse_native.py", "k230/tests/test_ellipse_native.py", imports(extra=NEEDS_CV),
     "skips without numpy and OpenCV"),
    (BASE, KM + "tests/test_uart_optimized.py", "k230/tests/test_uart_optimized.py",
     lambda data: regex([(r"\n    def test_optimized_entry_rejects_host_before_hardware_import.*?"
                          r"(?=\n\nif __name__|\Z)", "\n", 1)])(imports()(data)),
     "three tests of legacy entry scripts removed"),
    (R41, "k230_transport_mvp/tests/test_mission_display.py", "k230/tests/test_mission_display.py", imports(), ""),
    *[(R41, "k230_transport_mvp/core/" + n + ".py", "k230/tests/support/mission_engine/" + n + ".py", imports(),
       "host workflow engine used only by the display tests") for n in ("mission_state", "stats", "task_planner")],
    *[(R41, "k230_transport_mvp/sim/" + n + ".py", "k230/tests/support/mission_engine/" + n + ".py", imports(),
       "host workflow engine used only by the display tests") for n in ("camera_sim", "field_sim", "motion_sim")],
    # Host references and tools
    (BASE, KM + "k230/keypoint_pose.py", "host/ref/keypoint_pose.py", lf, "oracle for the C associator"),
    (BASE, "research/field_keypoints/match.py", "host/ref/floor_match.py", lf, "oracle; needs numpy"),
    *[(BASE, KM + "tools/" + n + ".py", "host/tools/" + n + ".py", lf, "") for n in
      ("calibrate_homography", "check_canmv_connection", "deploy_native_trial")],
]


# 2026-11-21 handoff package inside the archive commit's project-archive/ tree.
ARCHIVE = "3b7c1dc58eb81b2dec5e6089a17c3ef54dff9655"
ARCHIVE_PREFIX = "project-archive/"
HANDOFF = "handoff/Devin_K230_F407_Handoff_20261121/"
LFS_POINTER = b"version https://git-lfs.github.com/spec/v1"

# (path relative to project-archive/, target path); trees below cover whole directories.
H = HANDOFF
ARCHIVE_FILES = [
    (H + "00_START_HERE.md", "docs/hardware/handoff-20261121/00_START_HERE.md"),
    (H + "01_MESSAGE_TO_DEVIN.md", "docs/hardware/handoff-20261121/01_MESSAGE_TO_DEVIN.md"),
    (H + "02_VEHICLE_GEOMETRY.md", "docs/hardware/handoff-20261121/02_VEHICLE_GEOMETRY.md"),
    (H + "04_HARDWARE_FACTS.md", "docs/hardware/handoff-20261121/04_HARDWARE_FACTS.md"),
    (H + "05_INPUTS_AND_BASELINE.md", "docs/hardware/handoff-20261121/05_INPUTS_AND_BASELINE.md"),
    (H + "MANIFEST.json", "docs/hardware/handoff-20261121/MANIFEST.json"),
    (H + "03_vehicle/R2_HISTORICAL_NOTES.md", "docs/hardware/handoff-20261121/R2_HISTORICAL_NOTES.md"),
    (H + "03_vehicle/vehicle.blend", "assets/vehicle/vehicle.blend"),
    (H + "03_vehicle/competition_round.blend", "assets/vehicle/competition_round.blend"),
    (H + "03_vehicle/rig_check.json", "assets/vehicle/rig_check.json"),
    (H + "08_inputs/r37/models/field_heatmap.onnx", "assets/models/field_heatmap.onnx"),
    (H + "08_inputs/r37/models/field_heatmap_uint8.onnx", "assets/models/field_heatmap_uint8.onnx"),
    (H + "08_inputs/r37/models/onnx-export.json", "research/field_keypoints/evidence/onnx-export.json"),
    (H + "08_inputs/r37/models/kmodel-evaluation.json",
     "research/field_keypoints/evidence/kmodel-evaluation.json"),
    (H + "08_inputs/r37/models/training-evaluation.json",
     "research/field_keypoints/evidence/training-evaluation.json"),
    (H + "08_inputs/r37/START_HERE.md", "research/field_keypoints/R37_START_HERE.md"),
    (H + "08_inputs/r37/assets/field_keypoints/field_preview.png", "research/field_keypoints/field_preview.png"),
    (H + "08_inputs/radar/rador.zip", "docs/hardware/radar/rador.zip"),
    (H + "08_inputs/radar/original_source/fzq/radar_v6.c", "docs/hardware/radar/original/radar_v6.c"),
    (H + "08_inputs/radar/original_source/fzq/radar_startup.c", "docs/hardware/radar/original/radar_startup.c"),
    (H + "08_inputs/radar/original_source/fzq/path_plan.c", "docs/hardware/radar/original/path_plan.c"),
    (H + "08_inputs/topface/tfp1116/model/topface.kmodel", "k230/models/topface/topface.kmodel"),
    (H + "08_inputs/topface/tfp1116/model/identity.json", "k230/models/topface/identity.json"),
    (H + "08_inputs/topface/tfp1116/model/output_contract.json", "k230/models/topface/output_contract.json"),
    ("competition/2027-attachment-2-2-scoring-and-rules.pdf", "assets/rules/2027-attachment-2-2-scoring-and-rules.pdf"),
    ("competition/2027-competition-briefing-slides.pdf", "assets/rules/2027-competition-briefing-slides.pdf"),
    ("competition/local-competition-reference-20261031.png", "assets/rules/local-competition-reference-20261031.png"),
]
# (directory relative to project-archive/, target prefix, excluded first-level names)
ARCHIVE_TREES = [
    (H + "08_inputs/topface/tfp1116/", "research/topface_board/tfp1116/", ("model",)),
    (H + "08_inputs/topface/historical_evidence/", "research/topface_board/historical_evidence/", ()),
    (H + "03_vehicle/drawings/", "docs/hardware/drawings/", ()),
    (H + "03_vehicle/car_photos/", "docs/hardware/photos/", ()),
]
# Handoff files with no byte-identical copy in this repository, kept as reference (<50 KB text).
ARCHIVE_REFERENCE = [
    "07_legacy_reference/R40_original_receipt.json",
    "07_legacy_reference/r41_display/.ops/handoffs/r41-canmv-display/20261120T133533-ed550eeb.json",
    "07_legacy_reference/r41_display/.ops/handoffs/r41-canmv-display/20261120T133533-ed550eeb.md",
    "07_legacy_reference/r41_display/k230_transport_mvp/ports/display_port.py",
    "07_legacy_reference/r41_display/k230_transport_mvp/run_mission_display.py",
    "07_legacy_reference/r41_display/k230_transport_mvp/tests/test_mission_display.py",
    "08_inputs/board_reference/imu/yahboom_imu.h",
    "08_inputs/board_reference/r40_evidence/native-witness.json",
    "08_inputs/board_reference/r40_evidence/verification.json",
]
# Leftover archive files verified byte-identical to a file already in this repository.
ARCHIVE_IDENTICAL = {
    H + "03_vehicle/gripper_dimensions.json": "host/sim/blender/car_sim/gripper_dimensions.json",
    H + "03_vehicle/vehicle_dimensions.json": "host/sim/blender/car_sim/vehicle_dimensions.json",
    H + "06_field/field_gray_v1.blend": "assets/field/field_gray_v1.blend",
    H + "06_field/field_mask.png": "assets/field/field_mask.png",
    H + "06_field/material_block.glb": "assets/material/material_block.glb",
    H + "06_field/official-2027-task.pdf": "assets/rules/official-2027-task.pdf",
    H + "08_inputs/board_reference/COMMUNICATION_PROTOCOL.md": "firmware/legacy/Transport_car/COMMUNICATION_PROTOCOL.md",
    H + "08_inputs/board_reference/Transport_car.ioc": "firmware/port/stm32/cube/Transport_car.ioc",
    H + "08_inputs/board_reference/imu/YAHBOOM_IMU.md": "research/field_keypoints/YAHBOOM_IMU.md",
    H + "08_inputs/board_reference/imu/yahboom_imu.c": "firmware/core/drivers/yahboom_imu.c",
    H + "08_inputs/r37/R37_original_receipt.json": "research/field_keypoints/evidence/r37-delivery.json",
    H + "08_inputs/r37/r37-delivery.json": "research/field_keypoints/evidence/r37-delivery.json",
    H + "08_inputs/r37/research/field_keypoints/data.py": "research/field_keypoints/data.py",
    H + "08_inputs/r37/models/field_heatmap.kmodel": "k230/models/field_heatmap.kmodel",
    H + "08_inputs/radar/r40_f407_side/Radar.c": "firmware/core/radar/Radar.c",
    H + "08_inputs/radar/r40_f407_side/Radar.h": "firmware/core/radar/Radar.h",
    "competition/2027-attachment-2-1-competition-task-and-operation.pdf": "assets/rules/official-2027-task.pdf",
}


def sha(data):
    return hashlib.sha256(data).hexdigest()


class Source:
    def __init__(self, path):
        self.path = Path(path)

    def git(self, *args):
        return subprocess.run(["git", "-C", str(self.path), *args], check=True, capture_output=True).stdout

    def blob(self, commit, name):
        return self.git("show", "%s:%s" % (commit, name))

    def tree(self, commit, prefix):
        names = self.git("ls-tree", "-r", "--name-only", "-z", commit, "--", prefix).decode("utf-8").split("\0")
        return [n for n in names if n]


def run_import(source):
    src = Source(source)
    for commit in (BASE, R41):
        src.git("cat-file", "-e", commit + "^{commit}")
    entries = {}

    def put(commit, old, new, data, kind, note=""):
        if new in entries:
            raise ValueError("duplicate target " + new)
        original = src.blob(commit, old)
        target = ROOT / new
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data(original))
        row = {"source_commit": commit, "source_path": old, "source_sha256": sha(original),
               "kind": kind, "imported_sha256": sha(target.read_bytes())}
        if note:
            row["note"] = note
        entries[new] = row

    for commit, prefix, new_prefix, excluded in FROZEN_TREES:
        for name in src.tree(commit, prefix):
            if not name.startswith(excluded or ("\0",)):
                put(commit, name, new_prefix + name[len(prefix):], lambda b: b, "frozen")
    for commit, old, new in FROZEN_FILES:
        put(commit, old, new, lambda b: b, "frozen")
    for commit, old, new, transform, note in DERIVED:
        put(commit, old, new, transform, "derived", note)
    manifest = {"schema_version": 1, "legacy_repository": "smartlotus/k230-continuous-sim",
                "commits": {"base": BASE, "display": R41}, "missing_inputs": MISSING_INPUTS,
                "files": dict(sorted(entries.items()))}
    MANIFEST.write_text(json.dumps(manifest, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    return manifest


def archive_imports(root):
    """Yield (project-archive-relative source, target) for every archive import."""
    for rel, target in ARCHIVE_FILES:
        yield rel, target
    for prefix, target_prefix, excluded in ARCHIVE_TREES:
        base = root / prefix
        for path in sorted(base.rglob("*")):
            if not path.is_file():
                continue
            sub = path.relative_to(base).as_posix()
            if sub.split("/", 1)[0] in excluded:
                continue
            yield prefix + sub, target_prefix + sub
    for rel in ARCHIVE_REFERENCE:
        yield HANDOFF + rel, "docs/hardware/handoff-20261121/reference/" + rel


def run_archive(source):
    src = Path(source)
    head = subprocess.run(["git", "-C", str(src), "rev-parse", "HEAD"], check=True,
                          capture_output=True, text=True).stdout.strip()
    if head != ARCHIVE:
        raise SystemExit("archive clone HEAD is %s, expected %s" % (head, ARCHIVE))
    root = src / ARCHIVE_PREFIX
    if not root.is_dir():
        raise SystemExit("no %s in the archive clone" % ARCHIVE_PREFIX)
    handoff = root / HANDOFF
    h_files = {f["path"]: f for f in
               json.loads((handoff / "MANIFEST.json").read_text(encoding="utf-8"))["files"]}
    a_files = {f["path"]: f for f in
               json.loads((root / "MANIFEST.json").read_text(encoding="utf-8"))["files"]}

    def manifest_entry(rel):
        if rel.startswith(HANDOFF) and rel[len(HANDOFF):] in h_files:
            return h_files[rel[len(HANDOFF):]]
        return a_files.get(rel)

    imports = {}
    for rel, target in archive_imports(root):
        if target in imports:
            raise ValueError("duplicate archive target " + target)
        imports[target] = rel
    planned = []
    for target in sorted(imports):
        rel = imports[target]
        if not rel.startswith((HANDOFF, "competition/")):
            raise ValueError("archive source outside the handoff package: " + rel)
        data = (root / rel).read_bytes()
        entry = manifest_entry(rel)
        if entry is None or len(data) != entry["bytes"] or sha(data) != entry["sha256"]:
            raise ValueError("archive source does not match its manifest: " + rel)
        planned.append((target, rel, data))

    universe = {HANDOFF + rel for rel in h_files}
    universe.add(HANDOFF + "MANIFEST.json")
    for path in (root / HANDOFF).rglob("*"):
        if path.is_file():
            universe.add(HANDOFF + path.relative_to(handoff).as_posix())
    universe.update(rel for rel in a_files if rel.startswith("competition/"))
    imported = {rel for _, rel, _ in planned}
    not_imported = []
    for rel in sorted(universe - imported):
        data = (root / rel).read_bytes()
        entry = manifest_entry(rel)
        if data.startswith(LFS_POINTER):
            oid = data.split(b"oid sha256:", 1)[1].split()[0].decode("ascii")
            if entry is None or oid != entry["sha256"]:
                raise ValueError("LFS pointer does not match its manifest: " + rel)
            reason = "lfs pointer, not fetched"
        else:
            if entry is None or len(data) != entry["bytes"] or sha(data) != entry["sha256"]:
                raise ValueError("archive leftover does not match its manifest: " + rel)
            if rel in ARCHIVE_IDENTICAL:
                target = ARCHIVE_IDENTICAL[rel]
                if not (ROOT / target).is_file() or (ROOT / target).read_bytes() != data:
                    raise ValueError("expected byte-identical copy: " + rel)
                reason = "identical to " + target
            elif "/previews/" in rel:
                reason = "external: too large for Git"
            else:
                raise ValueError("unclassified archive file: " + rel)
        not_imported.append({"path": ARCHIVE_PREFIX + rel, "sha256": entry["sha256"], "reason": reason})

    entries = {}
    for target, rel, data in planned:
        out = ROOT / target
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(data)
        entries[target] = {"source_commit": ARCHIVE, "source_path": ARCHIVE_PREFIX + rel,
                           "source_sha256": sha(data), "kind": "frozen", "imported_sha256": sha(data)}
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    for target, row in entries.items():
        if target in manifest["files"]:
            raise ValueError("target already in the manifest: " + target)
        manifest["files"][target] = row
    manifest["files"] = dict(sorted(manifest["files"].items()))
    manifest["commits"]["archive"] = ARCHIVE
    manifest["missing_inputs"] = MISSING_INPUTS
    manifest["archive"] = {"root": ARCHIVE_PREFIX, "handoff": ARCHIVE_PREFIX + HANDOFF,
                           "not_imported": not_imported}
    MANIFEST.write_text(json.dumps(manifest, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    return manifest, len(entries)


def verify():
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    report = {"frozen": 0, "derived_unchanged": 0, "derived_changed": [], "derived_removed": [], "errors": []}
    for name, row in manifest["files"].items():
        path = ROOT / name
        current = sha(path.read_bytes()) if path.is_file() else None
        if row["kind"] == "frozen":
            if current != row["source_sha256"]:
                report["errors"].append(name)
            else:
                report["frozen"] += 1
        elif current is None:
            report["derived_removed"].append(name)
        elif current == row["imported_sha256"]:
            report["derived_unchanged"] += 1
        else:
            report["derived_changed"].append(name)
    report["missing_inputs"] = [{"name": m["name"], "status": m["status"]}
                                for m in manifest["missing_inputs"] if m["status"] != "IMPORTED"]
    return report


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--source")
    cli.add_argument("--archive")
    cli.add_argument("--verify", action="store_true")
    args = cli.parse_args(argv)
    if sum(bool(x) for x in (args.verify, args.source, args.archive)) != 1:
        cli.error("give exactly one of --source, --archive or --verify")
    if args.source:
        manifest = run_import(args.source)
        kinds = [row["kind"] for row in manifest["files"].values()]
        print("imported %d files (%d frozen, %d derived)" % (len(kinds), kinds.count("frozen"), kinds.count("derived")))
        return 0
    if args.archive:
        manifest, added = run_archive(args.archive)
        kinds = [row["kind"] for row in manifest["files"].values()]
        print("archive import added %d files; manifest now has %d (%d frozen, %d derived), "
              "%d not_imported" % (added, len(kinds), kinds.count("frozen"),
                                   kinds.count("derived"), len(manifest["archive"]["not_imported"])))
        return 0
    report = verify()
    print(json.dumps({k: (v if not isinstance(v, list) or k in ("errors", "missing_inputs") else len(v))
                      for k, v in report.items()}, indent=1, ensure_ascii=False))
    return 1 if report["errors"] else 0


if __name__ == "__main__":
    sys.exit(main())
