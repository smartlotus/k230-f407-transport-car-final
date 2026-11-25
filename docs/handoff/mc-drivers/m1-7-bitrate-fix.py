#!/usr/bin/env python3
"""Re-measure L1/L2 per-step telemetry bytes with the full 600 ms terminal
settle (stop_when left None so _done matches run_scenario's tick count),
then patch evidence/m1/m1-7/evidence-partial.json."""
import json
import os
import sys
from pathlib import Path

ROOT = Path(".")
os.chdir(ROOT)
sys.path[:0] = [str(ROOT), str(ROOT / "k230")]

from host.sim.kin.rig import Rig  # noqa: E402

PART = ROOT / "evidence" / "m1" / "m1-7" / "evidence-partial.json"


def _phase(st):
    state = st.get("state")
    mission = st.get("mission")
    if state in ("BOOT", "READY"):
        return "wait"
    if state == "RUN" and mission in ("QR", "TARGET", "GRIP"):
        return "grip"
    if state == "RUN" and mission == "DRIVE":
        return "drive"
    return "other"


def measure_level(level):
    rig = Rig(zone=1, grids=[3], configure={"telemetry_level": level})
    sizes, phases = [], []
    rig.telemetry_sink = lambda b: sizes.append(len(b))

    def on_tick(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
        phases.append(_phase(st))

    rig.on_tick = on_tick
    rig.run(max_iterations=20000)
    assert len(sizes) == len(phases), (len(sizes), len(phases))
    return sizes, phases


def _stats(vals):
    if not vals:
        return {"n": 0}
    s = sorted(vals)
    n = len(s)
    return {"n": n, "mean": round(sum(s) / n, 2),
            "p99": s[min(n - 1, int(0.99 * (n - 1)))], "max": s[-1]}


out = json.loads(PART.read_text())
for level in (1, 2):
    sizes, phases = measure_level(level)
    per_phase = {}
    for ph in ("wait", "drive", "grip", "other"):
        vals = [b for b, p in zip(sizes, phases) if p == ph]
        st = _stats(vals)
        st["steps"] = len(vals)
        per_phase[ph] = st
    allst = _stats(sizes)
    baud = {}
    for b in (460800, 921600):
        baud[str(b)] = {
            "mean_pct": round(allst["mean"] * 100.0 * 10.0 / b * 100.0, 3),
            "p99_pct": round(allst["p99"] * 100.0 * 10.0 / b * 100.0, 3),
            "max_pct": round(allst["max"] * 100.0 * 10.0 / b * 100.0, 3)}
    out["bitrate"]["level%d" % level] = {
        "steps": len(sizes), "all": allst, "per_phase": per_phase,
        "baud_utilization": baud}
    print("L%d steps=%d mean=%.2f p99=%d max=%d" %
          (level, len(sizes), allst["mean"], allst["p99"], allst["max"]))
PART.write_text(json.dumps(out, indent=2, sort_keys=True) + "\n")
print("patched", PART)
