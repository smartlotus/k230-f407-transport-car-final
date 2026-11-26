"""Run a list of full Blender rounds, N at a time; one summary line per run."""
import json, os, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
PY = "/Users/zhuyouqian/Desktop/other/k230-f407-transport-car-final/.venv/bin/python"
BL = "/Applications/Blender.app/Contents/MacOS/Blender"
TASKS = {"t1": "152+312+215+123", "t2": "521+231+125+312"}
def run(spec):
    zone, tkey, seed, scan, tag = spec
    out = "build/m52/%s-z%d-%s-s%d%s" % (tag, zone, tkey, seed, "-scan%d" % scan if scan else "")
    if os.path.exists(out + "/result.json"):
        return out
    subprocess.run(["rm", "-rf", out])
    env = dict(os.environ, PYTHONPATH=".:k230:host/sim/blender/k230_transport_mvp", K230_RENDER_PERSISTENT="0",
               K230_RENDER_SEED=str(seed), K230_RADAR_SCAN_MS=str(scan))
    t0 = time.time()
    with open(out + ".log", "w") as log:
        code = subprocess.run([PY, "-B", "-m", "host.sim.blender.process_batch", "--blender", BL, "--zone", str(zone),
                               "--task", TASKS[tkey], "--render-drive", "--render-buffer", "--render-qr", "--out", out],
                              stdout=log, stderr=subprocess.STDOUT, env=env).returncode
    with open(out + ".log", "a") as log:
        log.write("EXIT %d wall %.0f s\n" % (code, time.time() - t0))
    return out
specs = []
for item in sys.argv[2:]:
    zone, tkey, seed, scan = item.split(":")
    specs.append((int(zone), tkey, int(seed), int(scan), sys.argv[1]))
with ThreadPoolExecutor(max_workers=int(os.environ.get("JOBS", "2"))) as pool:
    for out in pool.map(run, specs):
        print("finished", out, flush=True)
