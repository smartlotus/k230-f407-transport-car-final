import sys, math
ROOT = '.'
sys.path[:0] = [ROOT, ROOT + '/k230']
from host.sim.kin.rig import Rig
delay = float(sys.argv[1]); extra = dict(a.split('=') for a in sys.argv[2:])
rig = Rig(zone=1, grids=[3], plant_kwargs={"command_delay_ms": delay}, configure={k: float(v) for k, v in extra.items()})
log = []; prev = [None]
def tick(r, st):
    if st["state"] == "READY": r.buttons["start"] = 1
    key = (st["stage"], st["waypoint"], st["follow_state"], st["mission"], st["follow_reached"])
    x, y, yaw = r.truth()
    if key != prev[0]:
        log.append((r.clock[0], key, round(x, 1), round(y, 1), round(yaw, 2), [round(v, 1) for v in r.rpm]))
        prev[0] = key
    r._last = (r.clock[0], x, y, yaw, list(r.rpm), st["twist"], st["pose"])
    hist.append((r.clock[0], round(yaw, 3), round(st["twist"][2], 4) if isinstance(st["twist"], list) else st["twist"], [round(v, 1) for v in r.rpm]))
hist = []
rig.on_tick = tick
st = rig.run()
print('final', st["state"], st["mission_fault"], st["elapsed_ms"], st["stage"], st["waypoint"], st["follow_state"])
for row in log[:40]: print(row)
print('... last 30 ticks before end:')
for h in hist[-600::40]: print(h)
