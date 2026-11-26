"""Replay a recorded list of render requests in a fresh Blender process; log a pixel hash per render."""
import hashlib, json, sys, time
from pathlib import Path
import cv2
from host.sim.blender.closed_loop import BlenderCamera
log_path, out_log, tag = sys.argv[1], sys.argv[2], sys.argv[3]
keep = set(int(v) for v in sys.argv[4].split(",")) if len(sys.argv) > 4 and sys.argv[4] else set()
rows = [json.loads(l) for l in open(log_path)]
png = Path("build/replay/%s.png" % tag).resolve()
t0 = time.time()
with open(out_log, "w") as out, BlenderCamera("/Applications/Blender.app/Contents/MacOS/Blender", png, 4, -2.6) as cam:
    for r in rows:
        cam.render(r["request"])
        img = cv2.imread(str(png))
        out.write("%d %s %s\n" % (r["i"], r["kind"], hashlib.sha256(img.tobytes()).hexdigest()[:16])); out.flush()
        if r["i"] in keep:
            cv2.imwrite("build/replay/%s-%04d.png" % (tag, r["i"]), img)
print("done", tag, len(rows), "renders in", round(time.time() - t0, 1), "s")
