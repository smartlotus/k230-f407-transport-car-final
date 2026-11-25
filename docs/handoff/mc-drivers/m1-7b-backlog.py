#!/usr/bin/env python3
"""M1-7b R6: re-record z1-g3 at telemetry level 1 and 2, compute per-step byte
stats and serial-queue backlog at 460800/921600 baud. Run from repo root."""
import json
import sys
from pathlib import Path

ROOT = Path(".")
sys.path[:0] = [str(ROOT), str(ROOT / "k230"), str(ROOT / "firmware" / "tests")]

from host.sim.kin.rig import Rig                                # noqa: E402
from host.sim.kin.scenario import run_scenario, DEFAULT         # noqa: E402
from host.tools import telemetry as tlm                         # noqa: E402
from host.tools.telemetry_recorder import TelemetryRecorder     # noqa: E402

WORK = ROOT / "build" / "m1-7b"
WORK.mkdir(parents=True, exist_ok=True)

Z1G3 = {"zone": 1, "grids": [3]}


def record_l1(path):
    """z1-g3 at level 1. run_scenario forces level 2 when recording, so drive
    the same Rig directly: zone=1 grids=[3] fault='' task=TASK(=scenario
    default) plant radius_scale=(1,1,1,1)=Plant default imu=None
    start_offset=(0,0,0) -> identical to the scenario rig. The sink runs once
    per Car_Step (empty blocks included), so its call count is the step total
    even though L1 emits frames only on change."""
    rec = TelemetryRecorder(str(path), meta={
        "source": "host",
        "configure": {"telemetry_level": 1},
        "scenario": dict(DEFAULT, **Z1G3, configure={}),
    })
    rig = Rig(zone=1, grids=[3], configure={"telemetry_level": 1})
    calls = [0]
    sizes = []

    def sink(block):
        calls[0] += 1
        sizes.append(len(block))   # true per-step block bytes (H has no
        rec.feed(block)            # step field; parse grouping would misplace it)
    rig.telemetry_sink = sink

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
    rig.on_tick = press
    st = rig.run()
    side = rec.finish()
    return st, side, calls[0], sizes


def step_sizes(path, total_steps):
    """Per-step telemetry byte counts for steps 1..total_steps; steps that
    emitted no frame count 0 (they still drain the serial budget)."""
    data = Path(path).read_bytes()
    frames, errors = tlm.parse_stream(data)
    by_step = tlm.frames_by_step(frames)
    sizes = [0] * total_steps
    for s, fs in by_step.items():
        if s and s <= total_steps:
            sizes[s - 1] = sum(len(f.raw.encode("ascii")) for f in fs)
    return sizes, len(errors), len(data)


def stats(vals):
    s = sorted(vals)
    n = len(s)
    return {"n": n, "mean": round(sum(s) / n, 2),
            "p99": s[min(n - 1, int(0.99 * (n - 1)))], "max": s[-1]}


out = {}

# L2 record: the same call the nine-scenario evidence pass makes for z1-g3.
l2_path = WORK / "z1-g3-l2.tlm"
if not l2_path.exists():
    full = dict(DEFAULT)
    full.update(Z1G3)
    run_scenario(full, record=str(l2_path))
l1_path = WORK / "z1-g3-l1.tlm"
l1_steps = None
l1_sizes = None
st_l1, side_l1, l1_steps, l1_sizes = record_l1(l1_path)
print("L1 record state:", st_l1["state"], "sink calls:", l1_steps,
      "bytes:", side_l1["bytes"], flush=True)
assert l1_steps == len(l1_sizes)

# L2 step total: every L2 step emits at least the I frame, so the parsed
# step count is the cycle count.
_l2_frames, _ = tlm.parse_stream(l2_path.read_bytes())
l2_total = max(f.step for f in _l2_frames if f.step)

for label, path, sizes in (("level1", l1_path, l1_sizes),
                           ("level2", l2_path, None)):
    if sizes is None:
        sizes, nerr, _nbytes = step_sizes(path, l2_total)
    else:
        nerr = len(tlm.parse_stream(path.read_bytes())[1])
    st = stats(sizes)
    row = {"steps": len(sizes), "bytes": path.stat().st_size,
           "parse_errors": nerr, "all": st, "backlog": {}}
    for baud in (460800, 921600):
        row["backlog"][str(baud)] = tlm.queue_backlog(sizes, baud)
    out[label] = row
    print(label, json.dumps({k: row[k] for k in ("steps", "bytes", "all")}),
          flush=True)
    for baud, b in row["backlog"].items():
        print("   @%s budget=%.1f max_backlog=%d over=%d final=%d" %
              (baud, b["budget_bytes_per_step"], b["max_backlog_bytes"],
               b["over_budget_steps"], b["final_backlog_bytes"]), flush=True)

(WORK / "backlog.json").write_text(json.dumps(out, indent=1) + "\n")
print("wrote", WORK / "backlog.json")
