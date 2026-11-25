import sys
ROOT = '.'
sys.path[:0] = [ROOT, ROOT + '/k230']
from host.sim.kin.rig import Rig
rig = Rig(zone=1, grids=[3], configure={"ignore_lane_clearance": 0, "start_sigma_mm": 3, "start_sigma_deg": 0.5})
rows = []
def tick(r, st):
    if st["state"] == "READY": r.buttons["start"] = 1
    rows.append((r.clock[0], st["state"], st["stop"], st["round_id"], st["loc"], round(st["sigma_major_mm"], 2), round(st["sigma_yaw_rad"], 4),
                 st["lane_clearance_mm"], st["motion_allowed"], st["speed_limit_mm_s"], st["follow_state"], st["mission"], st["radar"], st["route_ready"]))
rig.on_tick = tick
rig.stop_when = lambda st: st["now_ms"] > 7000
st = rig.run()
prev = None
for r in rows:
    key = r[1:5] + r[7:]
    if key != prev: print(r)
    prev = key
