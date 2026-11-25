"""Measure which gripper poses leave printed placement rings observable."""

import argparse
from itertools import product
import json
import math
from pathlib import Path
import subprocess
import sys

import bpy

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))
from build_scene import prepare_round, shoot, target_slot, write_json
from gripper_rig import JointPose, ToolDimensions, set_joint_pose, tool_contract
from workcell.geometry import Calibration


def run(args):
    tool = ToolDimensions(**tool_contract()["nominal"])
    scene, rig, _, _, blocks, _, _, _, _ = prepare_round(args.hub, gripper=tool)
    scene.frame_set(1)
    for item in (rig["root"], rig["turret"], rig["lift"], *blocks.values()):
        item.animation_data_clear()
    for item in blocks.values():
        item.hide_render = item.hide_viewport = True
    calibration = Calibration.from_vehicle()
    scan = []
    command = [str(args.python), "-B", "-u", str(SIM / "servo_trial.py"), "--worker", "--hub", str(args.hub)]
    with (args.out / "vision.log").open("wb") as log:
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=log, text=True, encoding="utf-8") as proc:
            try:
                for station, slide in product(("PROCESS", "BUFFER"), (tool.slide_min_mm, 0, tool.slide_max_mm)):
                    center = target_slot(station, 2)
                    root = rig["root"]
                    yaw = -math.pi / 2 if station == "PROCESS" else math.pi
                    root.rotation_euler.z = yaw
                    root.location = (center.x - .289 * math.cos(yaw), center.y - .289 * math.sin(yaw), 0.)
                    pose = JointPose(-90, 400, slide, tool.open_gap_mm)
                    set_joint_pose(rig, pose)
                    path = args.out / f"ring-{station.lower()}-{slide:g}.png"
                    shoot(scene, rig["camera"], path)
                    u, v = calibration.project(pose, (289, 0, 3))
                    window = [max(0, round(u - 52)), max(0, round(v - 52)),
                              min(640, round(u + 52)), min(360, round(v + 52))]
                    message = {"image": str(path), "description": [station, "empty_rings", None],
                               "slot": 2, "window": window}
                    proc.stdin.write(json.dumps(message) + "\n")
                    proc.stdin.flush()
                    got = proc.stdout.readline()
                    if not got:
                        raise RuntimeError("Frozen perception subprocess stopped")
                    scan.append({"station": station, "slide_mm": slide, "rgb": path.name,
                                 "expected_uv": [u, v], "observation": json.loads(got)})
            finally:
                proc.stdin.close()
            if proc.wait(timeout=15) != 0:
                raise RuntimeError("Frozen perception subprocess failed")
    write_json(args.out / "ring_view.json", scan)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--python", type=Path, required=True)
    run(parser.parse_args(sys.argv[sys.argv.index("--") + 1:]))
