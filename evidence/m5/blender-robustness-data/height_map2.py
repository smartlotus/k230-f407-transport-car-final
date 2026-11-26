"""TopFace detection of a target at each process slot versus view height, for every colour and neighbour set."""
import json, math, itertools
from pathlib import Path
import numpy as np
from PIL import Image
from host.sim.blender.closed_loop import BlenderCamera
from host.sim.blender.process_closed_loop import TopFaceONNX, ProcessFrame, PANEL_MM
REQ = "/Users/zhuyouqian/Desktop/other/k230-f407-transport-car-final/build/det/req-a/requests.jsonl"
rows = {r["i"]: r for r in map(json.loads, open(REQ))}
survey = {3: 400, 1: 436, 2: 463}            # travel-height survey request of each slot (run C, batch 1)
slot_xy = {1: (1050.0, 2324.5), 2: (1200.0, 2325.0), 3: (1349.5, 2325.0)}
heights = [400, 350, 290, 260, 235, 215, 185]
colors = (1, 2, 5)
backend = TopFaceONNX()
png = Path("build/replay/hmap2.png").resolve()
fx = rows[400]["request"]["focal_px"]
glb = rows[400]["request"]["blocks"][0]["glb"]
def eligible(t, target):
    if t["color_id"] != target or t["boundary_candidate"]: return False
    if t["center_valid_probability"] < .5 or t["center_visible_probability"] < .5: return False
    if t["ellipse"] is None or t["ellipse"]["geometry_confidence"] < .5: return False
    x1, y1, x2, y2 = t["bbox_xyxy_visible"]
    return 0 < x1 < x2 < 640 and 0 < y1 < y2 < 360
table = {}
with BlenderCamera("/Applications/Blender.app/Contents/MacOS/Blender", png, 4, -2.6) as cam:
    for slot, idx in survey.items():
        base = rows[idx]["request"]
        others = [s for s in (1, 2, 3) if s != slot]
        for target in colors:
            rest = [c for c in colors if c != target]
            layouts = {"lone": {}, "full-a": {others[0]: rest[0], others[1]: rest[1]}, "full-b": {others[0]: rest[1], others[1]: rest[0]}}
            for lname, neighbours in layouts.items():
                for h in heights:
                    req = json.loads(json.dumps(base)); req["optical_mm"][2] = float(h)
                    req["blocks"] = [{"glb": glb, "color": target, "bottom_mm": [*slot_xy[slot], 3.0]}] + \
                                    [{"glb": glb, "color": c, "bottom_mm": [*slot_xy[s], 3.0]} for s, c in neighbours.items()]
                    req["probe_mm"] = [[*slot_xy[slot], 73.0]]
                    uv = cam.render(req)["probe_uv"][0]
                    rgb = np.asarray(Image.open(png).convert("RGB"))
                    dec = backend.infer(ProcessFrame(rgb, fx * 47.0 / (h - PANEL_MM)))
                    el = [t for t in dec["detections"] if eligible(t, target)]
                    hit = [t for t in el if math.hypot(t["center_xy_projected_3d"][0] - uv[0], t["center_xy_projected_3d"][1] - uv[1]) < 25]
                    false = len(el) - len(hit)
                    inview = 20 < uv[0] < 620 and 20 < uv[1] < 340
                    table[(slot, target, lname, h)] = ("F" if hit else ("m" if inview else "-")) + ("!" if false else "")
                    score = max((t["score"] for t in hit), default=0.0)
                    table[(slot, target, lname, h, "score")] = score
print("legend: F found, m missed (target in view), - target outside the image, ! an eligible false detection of the target colour elsewhere")
print("%-22s" % "slot colour layout", " ".join("%7d" % h for h in heights))
for slot in (1, 2, 3):
    for target in colors:
        for lname in ("lone", "full-a", "full-b"):
            print("%-22s" % ("s%d c%d %s" % (slot, target, lname)),
                  " ".join("%2s %.2f" % (table[(slot, target, lname, h)], table[(slot, target, lname, h, "score")]) for h in heights))
json.dump({"%d/%d/%s/%d" % k[:4]: v for k, v in table.items() if len(k) == 4}, open("build/replay/hmap2.json", "w"))
