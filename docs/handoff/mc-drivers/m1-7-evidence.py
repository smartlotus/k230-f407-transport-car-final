#!/usr/bin/env python3
"""M1-7 evidence generation: nine records + replays, bitrate, wall-clock,
mutations d-g. Run from repo root with Python 3.11."""
import hashlib
import json
import os
import random
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(".")
os.chdir(ROOT)
sys.path[:0] = [str(ROOT), str(ROOT / "k230"), str(ROOT / "firmware" / "tests")]

EVID = ROOT / "evidence" / "m1" / "m1-7"
WORK = ROOT / "build" / "m1-7"
EVID.mkdir(parents=True, exist_ok=True)
WORK.mkdir(parents=True, exist_ok=True)

import test_telemetry as TT                                   # noqa: E402
from host.sim.kin.rig import Rig                              # noqa: E402
from host.sim.kin.scenario import run_scenario, DEFAULT       # noqa: E402
from host.tools import telemetry as tlm                       # noqa: E402
from host.tools import replay as replay_mod                   # noqa: E402

out = {"records": {}, "bitrate": {}, "wallclock": {}, "mutations": {}}

# ---------------------------------------------------------------- records --
print("== recording nine scenarios ==", flush=True)
for name, spec, kind in TT.RECORD_SPECS:
    tlm_path = WORK / (name + ".tlm")
    t0 = time.perf_counter()
    result = {}
    if tlm_path.exists() and (EVID / (name + ".json")).exists():
        result = {"reused": True}          # recorded by an earlier run
    elif kind == "run_scenario":
        full = dict(DEFAULT)
        full.update(spec or {})
        result = run_scenario(full, record=str(tlm_path))
    elif kind == "odometry":
        result = run_scenario(TT._odometry_spec(), record=str(tlm_path))
    else:
        st, sidecar = TT._record_drill6(tlm_path)
        result = {"outcome": st["state"], "sidecar": sidecar}
    wall = time.perf_counter() - t0
    data = tlm_path.read_bytes()
    frames, errors = tlm.parse_stream(data)
    steps = sorted({f.step for f in frames if f.step})
    side = json.loads(Path(str(tlm_path) + ".json").read_text())
    # replay -> evidence
    rp = replay_mod.replay(str(tlm_path),
                           json_path=str(EVID / (name + "-replay.json")))
    # keep sidecar (rename to <name>.json)
    (EVID / (name + ".json")).write_text(
        Path(str(tlm_path) + ".json").read_text())
    out["records"][name] = {
        "bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "steps": len(steps),
        "first_step": steps[0] if steps else None,
        "last_step": steps[-1] if steps else None,
        "frames": len(frames),
        "parse_errors": len(errors),
        "outcome": result.get("outcome"),
        "cycles": result.get("cycles", len(steps)),
        "record_wall_s": round(wall, 3) if not result.get("reused") else None,
        "replay_consistent": rp["consistent"],
        "replay_steps": rp.get("steps_completed"),
    }
    print("  %-10s %8d B  %5d steps  replay=%s" %
          (name, len(data), len(steps), rp["consistent"]), flush=True)

# decode sample: first 200 steps of z1-g3
print("== decode sample ==", flush=True)
data = (WORK / "z1-g3.tlm").read_bytes()
frames, _ = tlm.parse_stream(data)
lines = []
for fr in frames:
    if fr.step is not None and fr.step > 200:
        break
    lines.append(tlm.decode_line(fr))
(EVID / "z1-g3-decode-200.txt").write_text("\n".join(lines) + "\n")
out["decode_sample"] = {"file": "z1-g3-decode-200.txt",
                        "lines": len(lines)}

# ------------------------------------------------------------- bitrate -----
print("== bitrate measurement (z1-g3 nominal, L1 vs L2) ==", flush=True)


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
    sizes = []
    phases = []

    def sink(block):
        sizes.append(len(block))

    def on_tick(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
        phases.append(_phase(st))

    rig.telemetry_sink = sink
    rig.on_tick = on_tick
    # No stop_when: _done fires only after DONE/FAULT holds for 600 ms, which
    # matches run_scenario's tick count (the terminal settle tail is included).
    rig.run(max_iterations=20000)
    assert len(sizes) == len(phases), (len(sizes), len(phases))
    return sizes, phases


def _stats(vals):
    if not vals:
        return {"n": 0}
    s = sorted(vals)
    n = len(s)
    return {"n": n, "mean": round(sum(s) / n, 2),
            "p99": s[min(n - 1, int(0.99 * (n - 1)))],
            "max": s[-1]}


for level in (1, 2):
    sizes, phases = measure_level(level)
    per_phase = {}
    for ph in ("wait", "drive", "grip", "other"):
        vals = [b for b, p in zip(sizes, phases) if p == ph]
        st = _stats(vals)
        st["steps"] = len(vals)
        per_phase[ph] = st
    allst = _stats(sizes)
    # baud utilization: 10 ms steps -> 100 steps/s, 10 bits/byte
    hz = 100.0
    baud = {}
    for b in (460800, 921600):
        baud[str(b)] = {
            "mean_pct": round(allst["mean"] * hz * 10.0 / b * 100.0, 3),
            "p99_pct": round(allst["p99"] * hz * 10.0 / b * 100.0, 3),
            "max_pct": round(allst["max"] * hz * 10.0 / b * 100.0, 3),
        }
    out["bitrate"]["level%d" % level] = {
        "steps": len(sizes), "all": allst, "per_phase": per_phase,
        "baud_utilization": baud,
    }
    print("  L%d: mean %.1f B/step p99 %d max %d" %
          (level, allst["mean"], allst["p99"], allst["max"]), flush=True)

# ----------------------------------------------------------- wall-clock ----
print("== wall-clock (z1-g3 nominal) ==", flush=True)
for label, cfg in (("level0", {"telemetry_level": 0}),
                   ("level2", {"telemetry_level": 2}),
                   ("level2_record", None)):
    spec = dict(DEFAULT)
    spec["configure"] = dict(cfg or {})
    rec = str(WORK / "wallclock-l2.tlm") if label == "level2_record" else None
    if rec and Path(rec).exists():
        Path(rec).unlink()
    t0 = time.perf_counter()
    result = run_scenario(spec, record=rec)
    wall = time.perf_counter() - t0
    out["wallclock"][label] = {"wall_s": round(wall, 3),
                               "outcome": result["outcome"],
                               "cycles": result.get("cycles")}
    print("  %-14s %.2f s (%s)" % (label, wall, result["outcome"]),
          flush=True)

# ------------------------------------------------------------ mutations ----
print("== mutations ==", flush=True)

# (d) status_crc covers only the first half of the S fields.
TELEM = ROOT / "firmware" / "core" / "app" / "telemetry.c"
orig = TELEM.read_text()


def _diff_count(cases):
    c_out = TT._run_harness(cases)
    py_out = TT._py_encode_all(cases, capacity=16384)
    return sum(1 for a, b in zip(c_out, py_out) if a != b), c_out, py_out


cases_d = TT._gen_cases(120, seed=4242)
try:
    # MUTATION (d): status_crc covers only the first ~half of the S fields.
    patched = orig.replace(
        "    uint32_t crc;       /* CRC-32 state, fed only while crc_on */\n"
        "    bool crc_on;\n"
        "} Sink;",
        "    uint32_t crc;       /* CRC-32 state, fed only while crc_on */\n"
        "    bool crc_on;\n"
        "    unsigned crc_budget;\n"
        "} Sink;")
    patched = patched.replace(
        "    if (!*first) sk_putc(s, ',');\n"
        "    *first = false;\n"
        "}",
        "    if (!*first) sk_putc(s, ',');\n"
        "    *first = false;\n"
        "    if (s->crc_budget && --s->crc_budget == 0u) s->crc_on = false;\n"
        "}", 1)
    patched = patched.replace(
        "    s.crc_on = false;\n",
        "    s.crc_on = false;\n    s.crc_budget = 0u;\n", 1)
    patched = patched.replace(
        "        Sink crc_sink = {NULL, 0, 0, 0xFFFFFFFFu, true};",
        "        Sink crc_sink = {NULL, 0, 0, 0xFFFFFFFFu, true, 33u};")
    assert patched != orig and "crc_budget" in patched
    TELEM.write_text(patched)
    n, _, _ = _diff_count(cases_d)
    out["mutations"]["d_status_crc_half"] = {"diff_cases": n, "cases": len(cases_d)}
    print("  d status_crc half-fields: %d/%d cases differ" % (n, len(cases_d)),
          flush=True)
finally:
    TELEM.write_text(orig)

# (f) drop the 'S field changed -> emit' trigger (keep s_triggers_same
# referenced so -Werror does not fail the build).
try:
    patched = orig.replace(
        "        const PrevS cur = s_triggers(status);\n"
        "        const bool s_due = step->step == 1u || step->step % 5u == 0u ||\n"
        "                           !have_prev_s || !s_triggers_same(&prev_s, &cur);",
        "        const PrevS cur = s_triggers(status);\n"
        "        (void)s_triggers_same(&prev_s, &cur); /* MUTATION (f) */\n"
        "        const bool s_due = step->step == 1u || step->step % 5u == 0u ||\n"
        "                           !have_prev_s;")
    assert patched != orig
    TELEM.write_text(patched)
    n, _, _ = _diff_count(cases_d)
    out["mutations"]["f_s_trigger_removed"] = {"diff_cases": n,
                                             "cases": len(cases_d)}
    print("  f S-change trigger removed: %d/%d cases differ" % (n, len(cases_d)),
          flush=True)
finally:
    TELEM.write_text(orig)

# verify restore: differential is clean again
n0, _, _ = _diff_count(cases_d[:40])
out["mutations"]["restore_check_diff_cases"] = n0
print("  restore check: %d diffs (expect 0)" % n0, flush=True)

# (e) extra wheels_read at level 2 -> must be unobservable on the host.
CARC = ROOT / "firmware" / "core" / "app" / "car.c"
car_orig = CARC.read_text()


def _mut_e_run(tag):
    """Subprocess: short nominal run at L2; print trace sha + tlm sha."""
    code = (
        "import sys,hashlib\n"
        "sys.path[:0]=[%r,%r]\n"
        "from host.sim.kin.rig import Rig\n"
        "rig=Rig(zone=1,grids=[3],configure={'telemetry_level':2})\n"
        "tlm=bytearray()\n"
        "def sink(b): tlm.extend(b)\n"
        "def tick(r,st):\n"
        "    if st['state']=='READY': r.buttons['start']=1\n"
        "rig.telemetry_sink=sink\n"
        "rig.on_tick=tick\n"
        "rig.stop_when=lambda st: st['state'] in ('DONE','FAULT')\n"
        "rig.run(max_iterations=20000)\n"
        "print(hashlib.sha256(bytes(tlm)).hexdigest())\n" % (str(ROOT), str(ROOT / "k230")))
    proc = subprocess.run([sys.executable, "-B", "-c", code],
                          capture_output=True, text=True, cwd=str(ROOT),
                          timeout=300)
    if proc.returncode != 0:
        raise RuntimeError("mut-e run failed: " + proc.stderr[-500:])
    return proc.stdout.strip()


base_sha = _mut_e_run("base")
anchor = "    const bool wheel_ok = ports.wheels_read && ports.wheels_read(&wheel);\n"
idx = car_orig.find(anchor)
assert idx > 0, "wheel read site not found"
patched_car = car_orig[:idx + len(anchor)] + (
    "    if (config.telemetry_level >= 2u && ports.wheels_read) {\n"
    "        WheelSample extra;\n"
    "        (void)ports.wheels_read(&extra);   /* MUTATION (e) */\n"
    "    }\n") + car_orig[idx + len(anchor):]
CARC.write_text(patched_car)
try:
    mut_sha = _mut_e_run("mut")
finally:
    CARC.write_text(car_orig)
mut_sha_after = _mut_e_run("restored")
out["mutations"]["e_extra_wheels_read_l2"] = {
    "telemetry_sha_unpatched": base_sha,
    "telemetry_sha_mutated": mut_sha,
    "telemetry_sha_restored": mut_sha_after,
    "observable": base_sha != mut_sha,
    "note": "extra read returns the same host sample with no side effects; "
            "on real hardware a FIFO-consuming read could differ"}
print("  e extra wheels_read: unpatched==mutated==restored -> %s" %
      (base_sha == mut_sha == mut_sha_after), flush=True)

# (g] Python reference encoder float rounding differs from C on one field.
cases_g = TT._gen_cases(80, seed=777)
c_out_g = TT._run_harness(cases_g)
orig_f32 = tlm._f32
state = {"n": 0}


def _f32_mut(v):
    state["n"] += 1
    r = orig_f32(v)
    if state["n"] % 7 == 0:
        return "%08X" % ((int(r, 16) ^ 1) & 0xFFFFFFFF)
    return r


tlm._f32 = _f32_mut
try:
    py_out_g = TT._py_encode_all(cases_g, capacity=16384)
finally:
    tlm._f32 = orig_f32
n_g = sum(1 for a, b in zip(c_out_g, py_out_g) if a != b)
out["mutations"]["g_python_float_rounding"] = {
    "diff_cases": n_g, "cases": len(cases_g),
    "note": "every 7th float field's low bit flipped in the reference encoder"}
print("  g python float rounding: %d/%d cases differ" % (n_g, len(cases_g)),
      flush=True)

# ------------------------------------------------------------- write out ---
(EVID / "evidence-partial.json").write_text(
    json.dumps(out, indent=2, sort_keys=True) + "\n")
print("wrote", EVID / "evidence-partial.json")
