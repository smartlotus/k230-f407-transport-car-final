"""Is the TopFace centre bias tied to the place on the panel or to the camera pose?"""
import json, math
from pathlib import Path
import numpy as np
from PIL import Image
from host.sim.blender.closed_loop import BlenderCamera
from host.sim.blender.process_closed_loop import TopFaceONNX, ProcessFrame, PANEL_MM
REQ = "/Users/zhuyouqian/Desktop/other/k230-f407-transport-car-final/build/det/req-a/requests.jsonl"
rows = {r["i"]: r for r in map(json.loads, open(REQ))}
glb = rows[402]["request"]["blocks"][0]["glb"]; fx = rows[402]["request"]["focal_px"]
slots = {1: (1050.0, 2324.5), 2: (1200.0, 2325.0), 3: (1349.5, 2325.0)}
poses = {"pose-of-slot3-view(402)": (402, 3), "pose-of-slot2-view(465)": (465, 2), "pose-of-slot1-view(438)": (438, 1)}
backend = TopFaceONNX(); png = Path("build/replay/bias2.png").resolve(); TOP = 63.0
for name, (idx, own) in poses.items():
    q = rows[idx]["request"]
    print(name, "optical", [round(v) for v in q["optical_mm"]], "heading", round(q["heading_deg"], 1), "mount", [round(v, 3) for v in q["mount"]])
print("camera pose                 block at  lift colour  bias_x_mm bias_y_mm  (du, dv px)   image uv")
with BlenderCamera("/Applications/Blender.app/Contents/MacOS/Blender", png, 4, -2.6) as cam:
    for name, (idx, own) in poses.items():
        for at in (1, 2, 3):
            for colour in (1, 2):
                req = json.loads(json.dumps(rows[idx]["request"])); req["optical_mm"][2] = 185.0
                req["optical_mm"][0] += slots[at][0] - slots[own][0]; req["optical_mm"][1] += slots[at][1] - slots[own][1]
                req["blocks"] = [{"glb": glb, "color": colour, "bottom_mm": [*slots[at], 3.0]}]
                req["probe_mm"] = [[*slots[at], TOP]]
                u0, v0 = cam.render(req)["probe_uv"][0]
                dec = backend.infer(ProcessFrame(np.asarray(Image.open(png).convert("RGB")), fx * 47.0 / (185.0 - PANEL_MM)))
                c = [t for t in dec["detections"] if t["color_id"] == colour]
                if not c: print("%-26s slot %d   185   %d      no detection" % (name, at, colour)); continue
                t = min(c, key=lambda t: math.hypot(t["center_xy_projected_3d"][0] - u0, t["center_xy_projected_3d"][1] - v0))
                du, dv = t["center_xy_projected_3d"][0] - u0, t["center_xy_projected_3d"][1] - v0
                s = (185.0 - TOP) / fx
                print("%-26s slot %d   185   %d      %+6.2f    %+6.2f    (%+.1f, %+.1f)   (%.0f, %.0f)" % (name, at, colour, du * s, dv * s, du, dv, u0, v0))
