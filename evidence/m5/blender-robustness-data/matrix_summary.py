import json, glob, os, sys
rows = []
for path in sorted(glob.glob("/tmp/tc-main/build/m52/%s-*/result.json" % sys.argv[1])):
    d = json.load(open(path)); st = d["status"]; name = os.path.basename(os.path.dirname(path))
    ret = {k: v["contact_error_mm"] for k, v in d["retrievals"].items()}
    car = {k: v["error_mm"] for k, v in ((d.get("carrier") or {}).get("loads") or {}).items() if isinstance(v, dict) and "error_mm" in v}
    heights = sorted({f["lift_mm"] for f in d["camera_frames"] if f["grip"].endswith("PICK-DONE")})
    drive = (d.get("drive") or {}).get("judge") or {}
    rows.append((name, d["passed"], st["state"], st["elapsed_ms"], st["picks"], st["places"], st.get("mission_fault"), (d.get("fixture_error") or "")[:60],
                 round(max(ret.values()), 2) if ret else None, round(max(car.values()), 2) if car else None,
                 drive.get("lane_min_clearance_mm"), heights))
print("%-18s %-5s %-6s %8s %5s %-8s %-8s %-8s %-7s %s | %s" % ("run", "pass", "state", "elapsed", "p/p", "fault", "grasp_mx", "bay_mx", "lane_mn", "survey heights", "fixture error"))
for r in rows:
    print("%-18s %-5s %-6s %8d %2d/%2d %-8s %-8s %-8s %-7s %s | %s" % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[8], r[9], r[10], r[11], r[7]))
