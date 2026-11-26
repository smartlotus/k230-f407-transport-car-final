"""`tools/run.py sim ...` entry points: kin / audit / sweep / mc."""
import argparse
import json
import sys
from pathlib import Path

from .montecarlo import PROFILES_DIR, run_mc, set_path, sweep
from .scenario import run_scenario

_AUDIT_COMBOS = [(1, []), (1, [3]), (1, [3, 7]),
                 (2, []), (2, [3]), (2, [3, 7])]


def _parse_value(raw):
    if raw == "":
        return []
    try:
        return int(raw)
    except ValueError:
        pass
    try:
        return float(raw)
    except ValueError:
        pass
    if raw in ("true", "True"):
        return True
    if raw in ("false", "False"):
        return False
    return raw


def _apply_sets(spec, sets):
    for item in sets or []:
        path, _, raw = item.partition("=")
        if not path or not _:
            raise ValueError("--set expects path=value, got " + item)
        if path == "grids":
            value = [] if raw == "" else [int(g) for g in raw.split(",") if g != ""]
        else:
            value = _parse_value(raw)
        set_path(spec, path, value)
    return spec


def _write_json(path, obj):
    if path:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(obj, indent=2, sort_keys=True) + "\n")


def _fmt(v, nd=1):
    return "-" if v is None else ("%." + str(nd) + "f") % v


def _print_kin(result):
    j = result["judge"]
    lane = j.get("lane_min_clearance_mm")
    at = j.get("lane_min_at") or {}
    print("outcome=%s state=%s mission_fault=%s clean=%s" %
          (result["outcome"], result["state"], result["mission_fault"],
           result["clean"]))
    print("elapsed_ms=%d picks=%d places=%d waypoints=%d within_time_limit=%s" %
          (result["elapsed_ms"], result["picks"], result["places"],
           result["waypoints"], result["within_time_limit"]))
    print("violation=%s out_ticks=%d out_px_max=%d" %
          (j["violation"], j["out_ticks"], j["out_px_max"]))
    if j.get("first_out"):
        fo = j["first_out"]
        print("first_out ms=%d stage=%d group=%s px=%d clearance_mm=%s pose=%s" %
              (fo["ms"], fo["stage"], fo["group"], fo["px"],
               fo["clearance_mm"], fo["pose"]))
    print("lane_min_clearance_mm=%s at stage=%s group=%s ms=%s pose=%s" %
          (_fmt(lane, 3), at.get("stage"), at.get("group"), at.get("ms"),
           at.get("pose")))
    print("zone_min_clearance_mm=%s other_zone_px_max=%d park_margin_mm=%s" %
          (_fmt(j.get("zone_min_clearance_mm"), 3), j["other_zone_px_max"],
           _fmt(j.get("park_margin_mm"), 3)))
    print("stage_min_clearance_mm=%s" %
          [None if v is None else round(v, 1) for v in j["stage_min_clearance_mm"]])
    e = result["error"]
    print("error max_mm=%s max_deg=%s final_mm=%s final_deg=%s" %
          (_fmt(e["max_mm"], 3), _fmt(e["max_deg"], 3), _fmt(e["final_mm"], 3),
           _fmt(e["final_deg"], 3)))
    t = result["timing"]
    print("timing drive_ms=%d stage_ms=%s follow_ms=%s" %
          (t["drive_ms"], t["stage_ms"], t["follow_ms"]))
    print("loc_ms=%s first_lost=%s loc_at_first_out=%s relative_moves=%d" %
          (result["loc_ms"], result["first_lost"], result["loc_at_first_out"],
           result["relative_moves"]))


def kin(argv):
    parser = argparse.ArgumentParser(prog="sim kin")
    parser.add_argument("--zone", type=int, default=1, choices=(1, 2))
    parser.add_argument("--grids", default="3")
    parser.add_argument("--task", default=None)
    parser.add_argument("--drill", type=int, default=None, choices=range(1, 8),
                        metavar="N", help="run RB-3 chassis drill path N "
                        "(equivalent to --set configure.drill=N)")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--fault", default="")
    parser.add_argument("--set", dest="sets", action="append", default=[])
    parser.add_argument("--json", dest="json_path", default=None)
    parser.add_argument("--record", dest="record", default=None,
                        help="record telemetry level 2 to this .tlm path")
    parser.add_argument("--vision", action="store_true",
                        help="enable the synthetic landmark feature stream")
    args = parser.parse_args(argv)
    spec = {"zone": args.zone, "seed": args.seed, "fault": args.fault}
    if args.vision:
        spec["vision"] = {"enabled": True}
    if args.grids != "":
        spec["grids"] = [int(g) for g in args.grids.split(",") if g != ""]
    else:
        spec["grids"] = []
    if args.task is not None:
        spec["task"] = args.task
    if args.drill is not None:
        spec.setdefault("configure", {})["drill"] = args.drill
    spec = _apply_sets(spec, args.sets)
    result = run_scenario(spec, record=args.record)
    _print_kin(result)
    _write_json(args.json_path, result)
    if args.fault:
        return 0 if result["outcome"] == "FAULT" else 1
    return 0 if result["clean"] else 1


def audit(argv):
    parser = argparse.ArgumentParser(prog="sim audit")
    parser.add_argument("--json", dest="json_path", default=None)
    parser.add_argument("--wheel-bus", action="store_true",
                        help="measurement: rerun each combo through the ZDT "
                             "wheel bus and report both (no acceptance gate)")
    args = parser.parse_args(argv)
    results = []
    all_clean = True
    for zone, grids in _AUDIT_COMBOS:
        spec = {"zone": zone, "grids": list(grids)}
        result = run_scenario(spec)
        j = result["judge"]
        lane = j.get("lane_min_clearance_mm")
        line = ("zone=%d grids=%s outcome=%s clean=%s elapsed_ms=%d "
                "lane_min=%s stage_min=%s" %
                (zone, grids, result["outcome"], result["clean"],
                 result["elapsed_ms"], _fmt(lane, 2),
                 [None if v is None else round(v, 1)
                  for v in j["stage_min_clearance_mm"]]))
        entry = {"direct": result}
        if args.wheel_bus:
            bused = run_scenario(dict(spec, wheel_bus={}))
            bj = bused["judge"]
            stats = bused["bus"] or {}
            line += (" | bus: outcome=%s clean=%s elapsed_ms=%d lane_min=%s "
                     "overruns=%d timeouts=%d stray=%d" %
                     (bused["outcome"], bused["clean"], bused["elapsed_ms"],
                      _fmt(bj.get("lane_min_clearance_mm"), 2),
                      stats.get("overruns", 0), stats.get("timeouts", 0),
                      stats.get("stray", 0)))
            entry["wheel_bus"] = bused
        results.append(entry if args.wheel_bus else result)
        print(line)
    for r in results:
        all_clean &= (r["direct"] if args.wheel_bus else r)["clean"]
    _write_json(args.json_path, results)
    return 0 if all_clean else 1


def sweep_cmd(argv):
    parser = argparse.ArgumentParser(prog="sim sweep")
    parser.add_argument("--key", required=True)
    parser.add_argument("--values", required=True)
    parser.add_argument("--set", dest="sets", action="append", default=[])
    parser.add_argument("--json", dest="json_path", default=None)
    args = parser.parse_args(argv)
    values = [_parse_value(v) for v in args.values.split(",")]
    spec = _apply_sets({}, args.sets)
    results = sweep(spec, args.key, values)
    for value, result in zip(values, results):
        j = result["judge"]
        fo = j.get("first_out")
        print("%s=%s outcome=%s clean=%s elapsed_ms=%d lane_min=%s "
              "first_out=%s" %
              (args.key, value, result["outcome"], result["clean"],
               result["elapsed_ms"], _fmt(j.get("lane_min_clearance_mm"), 2),
               None if fo is None else (fo["stage"], fo["group"], fo["ms"])))
    _write_json(args.json_path, results)
    return 0


def mc(argv):
    parser = argparse.ArgumentParser(prog="sim mc")
    parser.add_argument("--profile", required=True)
    parser.add_argument("--runs", type=int, required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--set", dest="sets", action="append", default=[])
    parser.add_argument("--json", dest="json_path", default=None)
    args = parser.parse_args(argv)
    profile_path = Path(args.profile)
    if not profile_path.exists():
        candidate = PROFILES_DIR / (args.profile + ".json")
        profile_path = candidate if candidate.exists() else profile_path
    import json as _json
    profile = _json.loads(profile_path.read_text())
    if args.sets:
        base = dict(profile.get("base") or {})
        profile["base"] = _apply_sets(base, args.sets)
    result = run_mc(profile, args.runs, args.seed, jobs=args.jobs)
    agg = result["aggregate"]
    print("profile=%s runs=%d seed=%d jobs=%d digest=%s" %
          (result["profile"], result["runs"], result["seed"], result["jobs"],
           result["digest"]))
    print("counts=%s violation_split=%s faults=%s" %
          (agg["counts"], agg["violation_split"], agg["mission_faults"]))
    print("lane_min=%s error_max_mm=%s elapsed_ms=%s" %
          (agg["lane_min_clearance_mm"], agg["error_max_mm"], agg["elapsed_ms"]))
    print("first_out_stage=%s group=%s" %
          (agg["first_out_stage_hist"], agg["first_out_group_hist"]))
    _write_json(args.json_path, result)
    return 0


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in ("kin", "audit", "sweep", "mc", "blender"):
        print("usage: sim {kin|audit|sweep|mc|blender} ...", file=sys.stderr)
        return 2
    cmd, rest = argv[0], argv[1:]
    if cmd == "kin":
        return kin(rest)
    if cmd == "audit":
        return audit(rest)
    if cmd == "sweep":
        return sweep_cmd(rest)
    if cmd == "blender":
        from host.sim.blender.closed_loop import main as blender
        return blender(rest)
    return mc(rest)


if __name__ == "__main__":
    raise SystemExit(main())
