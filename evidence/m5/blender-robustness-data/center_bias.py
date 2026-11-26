"""Bias of the TopFace centre estimate at the close views, per colour: detected centre minus true top-face centre."""
import json, math
from pathlib import Path
import numpy as np
from PIL import Image
from host.sim.blender.closed_loop import BlenderCamera
from host.sim.blender.process_closed_loop import TopFaceONNX, ProcessFrame, PANEL_MM
REQ = "/Users/zhuyouqian/Desktop/other/k230-f407-transport-car-final/build/det/req-a/requests.jsonl"
rows = {r["i"]: r for r in map(json.loads, open(REQ))}
base = rows[465]["request"]                      # clamp view above slot 2
glb = base["blocks"][0]["glb"]; fx = base["focal_px"]
slot = (1200.0, 2325.0)
backend = TopFaceONNX()
png = Path("build/replay/bias.png").resolve()
TOP = 63.0
print("lift colour   n  mean_dx_mm mean_dy_mm  |bias|_mm  max_mm   (pixel bias u,v)")
with BlenderCamera("/Applications/Blender.app/Contents/MacOS/Blender", png, 4, -2.6) as cam:
    for lift in (185.0, 210.0, 235.0, 260.0, 400.0):
        for colour in (1, 2, 5):
            errs = []
            for ox, oy in ((0, 0), (3, 0), (-3, 0), (0, 3), (0, -3), (2, 2), (-2, -2), (4, -3)):
                req = json.loads(json.dumps(base)); req["optical_mm"][2] = lift
                bx, by = slot[0] + ox, slot[1] + oy
                req["blocks"] = [{"glb": glb, "color": colour, "bottom_mm": [bx, by, 3.0]}]
                req["probe_mm"] = [[bx, by, TOP]]
                u0, v0 = cam.render(req)["probe_uv"][0]
                rgb = np.asarray(Image.open(png).convert("RGB"))
                dec = backend.infer(ProcessFrame(rgb, fx * 47.0 / (lift - PANEL_MM)))
                cands = [t for t in dec["detections"] if t["color_id"] == colour]
                if not cands: continue
                t = min(cands, key=lambda t: math.hypot(t["center_xy_projected_3d"][0] - u0, t["center_xy_projected_3d"][1] - v0))
                du, dv = t["center_xy_projected_3d"][0] - u0, t["center_xy_projected_3d"][1] - v0
                errs.append((du, dv))
            if not errs:
                print("%4d   %d      0  (no detection)" % (lift, colour)); continue
            scale = (lift - TOP) / fx
            a = np.array(errs); mm = a * scale
            print("%4d   %d     %2d   %+6.2f     %+6.2f     %5.2f    %5.2f    (%+.1f, %+.1f px)" % (
                lift, colour, len(errs), mm[:, 0].mean(), mm[:, 1].mean(), float(np.hypot(*mm.mean(axis=0))),
                float(np.hypot(mm[:, 0], mm[:, 1]).max()), a[:, 0].mean(), a[:, 1].mean()))
