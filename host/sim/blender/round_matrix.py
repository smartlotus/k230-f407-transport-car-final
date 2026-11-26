"""Run a zone/task/seed matrix of full Blender rounds and summarise each run.

    python -B -m host.sim.blender.round_matrix --blender BLENDER --out DIR
        [--zones 1,2] [--tasks 152+312+215+123,521+231+125+312] [--seeds 0,1,2]
        [--radar-scan-ms 0] [--jobs 2] [--set key=value ...] [--json summary.json]
    python -B -m host.sim.blender.round_matrix --summarise DIR [--json summary.json]

Each combination runs process_batch with --render-drive --render-buffer
--render-qr (skipped when result.json already exists), --jobs at a time.  The
summary rows carry the fields of evidence/m5/blender-robustness-data/
matrix-lead.json.  Exit code 0 when every run passed, 1 otherwise.
"""
import argparse
import json
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

DEFAULT_TASKS = ("152+312+215+123", "521+231+125+312")
WORKCELL_PYTHONPATH = ".:k230:host/sim/blender/k230_transport_mvp"


def run_dir_name(zone, task, seed):
    return "z%d-s%d-%s" % (zone, seed, task)


def expand(zones, tasks, seeds, out):
    return [dict(zone=z, task=t, seed=s, out=Path(out) / run_dir_name(z, t, s))
            for z in zones for t in tasks for s in seeds]


def classify_failure(result):
    """One-line failure reason, as in matrix-lead.json."""
    if result.get("passed"):
        return None
    status = result.get("status") or {}
    fixture_error = result.get("fixture_error")
    if fixture_error:
        prefix = "carrier bay offset over 4 mm: " if fixture_error.startswith("Carrier load") else "fixture error: "
        return prefix + fixture_error
    fault = status.get("mission_fault")
    if fault:
        return "mission fault %s at stage %s" % (fault, status.get("stage"))
    if status.get("picks") == 12 and status.get("places") == 12:
        return "all 12 picks and places done but the round ran past 180 s"
    return "state %s: %d/%d transfers in %d ms" % (
        status.get("state"), status.get("picks") or 0, status.get("places") or 0,
        status.get("elapsed_ms") or 0)


def summarize(result, zone=None, task=None, seed=None):
    status = result.get("status") or {}
    retrievals = [v["contact_error_mm"] for v in (result.get("retrievals") or {}).values()
                  if isinstance(v, dict) and "contact_error_mm" in v]
    loads = [v["error_mm"] for v in ((result.get("carrier") or {}).get("loads") or {}).values()
             if isinstance(v, dict) and "error_mm" in v]
    heights = sorted({f["lift_mm"] for f in (result.get("camera_frames") or [])
                      if str(f.get("grip", "")).endswith("PICK-DONE")})
    judge = (result.get("drive") or {}).get("judge") or {}
    return {
        "zone": zone if zone is not None else result.get("zone"),
        "task": task if task is not None else result.get("task"),
        "render_seed": seed,
        "passed": result.get("passed"),
        "state": status.get("state"),
        "elapsed_ms": status.get("elapsed_ms"),
        "picks": status.get("picks"),
        "places": status.get("places"),
        "exact_replay": result.get("exact_replay"),
        "telemetry_sha256": result.get("telemetry_sha256"),
        "max_retrieval_contact_error_mm": round(max(retrievals), 2) if retrievals else None,
        "max_carrier_bay_error_mm": round(max(loads), 2) if loads else None,
        "lane_min_clearance_mm": judge.get("lane_min_clearance_mm"),
        "park_margin_mm": judge.get("park_margin_mm"),
        "acquisition_heights_mm": heights,
        "failure": classify_failure(result),
    }


def row_from_result(path):
    """Summarise an existing result.json; the seed comes from the -s<N> dir tag."""
    result = json.loads(Path(path).read_text())
    match = re.search(r"-s(\d+)", Path(path).parent.name)
    return summarize(result, seed=int(match.group(1)) if match else result.get("render_seed"))


def run_round(spec, blender, radar_scan_ms, overrides, log_path=None):
    """Subprocess runner: one process_batch round for spec -> spec['out']."""
    env = dict(os.environ, PYTHONPATH=WORKCELL_PYTHONPATH)
    cmd = [sys.executable, "-B", "-m", "host.sim.blender.process_batch",
           "--blender", blender, "--zone", str(spec["zone"]), "--task", spec["task"],
           "--seed", str(spec["seed"]), "--radar-scan-ms", str(radar_scan_ms),
           "--render-drive", "--render-buffer", "--render-qr", "--out", str(spec["out"])]
    for item in overrides:
        cmd += ["--set", item]
    log = log_path or Path(str(spec["out"]) + ".log")
    started = __import__("time").time()
    with open(log, "w") as stream:
        code = subprocess.run(cmd, stdout=stream, stderr=subprocess.STDOUT, env=env).returncode
        stream.write("EXIT %d wall %.0f s\n" % (code, __import__("time").time() - started))
    return code


def run_matrix(specs, runner, jobs=2):
    """Run specs concurrently; skip those whose result.json exists.

    runner(spec) is called for each pending spec.  Returns one summary row per
    spec, in spec order, reading result.json afterwards.
    """
    def work(spec):
        result_path = Path(spec["out"]) / "result.json"
        if not result_path.exists():
            runner(spec)
        if result_path.exists():
            return row_from_result(result_path)
        return summarize({"passed": False, "status": {"state": "NO-RESULT"}},
                         zone=spec["zone"], task=spec["task"], seed=spec["seed"])

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        return list(pool.map(work, specs))


def parse_list(text, cast):
    return [cast(item) for item in text.split(",") if item]


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--blender")
    cli.add_argument("--out", type=Path)
    cli.add_argument("--zones", default="1,2")
    cli.add_argument("--tasks", default=",".join(DEFAULT_TASKS))
    cli.add_argument("--seeds", default="0,1,2")
    cli.add_argument("--radar-scan-ms", type=int, default=0)
    cli.add_argument("--jobs", type=int, default=2)
    cli.add_argument("--set", dest="overrides", action="append", default=[], metavar="KEY=VALUE")
    cli.add_argument("--json", dest="json_path", type=Path)
    cli.add_argument("--summarise", type=Path, metavar="DIR")
    args = cli.parse_args(argv)

    if args.summarise is not None:
        rows = [row_from_result(p) for p in sorted(args.summarise.glob("*/result.json"))]
        rows.sort(key=lambda r: (r["zone"], r["task"] or "", r["render_seed"] or 0))
    else:
        if not args.blender or not args.out:
            cli.error("--blender and --out are required unless --summarise is used")
        specs = expand(parse_list(args.zones, int), parse_list(args.tasks, str),
                       parse_list(args.seeds, int), args.out)
        runner = lambda spec: run_round(spec, args.blender, args.radar_scan_ms, args.overrides)
        rows = run_matrix(specs, runner, jobs=args.jobs)

    for row in rows:
        print("%-24s pass=%-5s %-6s %8d %2s/%-2s seed=%s heights=%s %s" % (
            "%s z%d s%s" % (row["task"], row["zone"], row["render_seed"]),
            row["passed"], row["state"], row["elapsed_ms"] or 0,
            row["picks"], row["places"], row["render_seed"],
            row["acquisition_heights_mm"], row["failure"] or ""))
    if args.json_path:
        args.json_path.write_text(json.dumps(rows, indent=1) + "\n")
    return 0 if rows and all(row["passed"] for row in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
