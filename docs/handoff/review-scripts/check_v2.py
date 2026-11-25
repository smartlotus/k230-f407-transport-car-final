import sys, math
ROOT = '.'
sys.path[:0] = [ROOT, ROOT + '/k230', 'docs/handoff/briefs']
import v2geom as g          # independent geometry (prints its own tables on import; ignore)
from host.sim.kin.rig import Rig
zone = int(sys.argv[1]); grids = [int(x) for x in sys.argv[2].split(',') if x]
rig = Rig(zone=zone, grids=grids)
mn = [1e9, None]; rows = []; last = [None]; net = [0.0, 0.0, None]; ready = [None]
def tick(r, st):
    if st["state"] == "READY":
        if ready[0] is None: ready[0] = r.clock[0]
        r.buttons["start"] = 1
    x, y, yaw = r.truth()
    if st["round_id"]:
        if net[2] is not None:
            d = (yaw - net[2] + 180) % 360 - 180; net[0] += d; net[1] = max(net[1], abs(net[0]))
        net[2] = yaw
        inzone = (x < 300 + 147.5 and (y < 300 + 147.5 or y > 2100 - 147.5))
        if last[0] is None or abs(x-last[0][0]) > 1 or abs(y-last[0][1]) > 1 or abs(yaw-last[0][2]) > 0.3:
            last[0] = (x, y, yaw); c = g.clr(x, y, yaw)
            # lane ticks only: body not overlapping either blue zone
            bx = [p[0] for p in g.corners(x, y, yaw)]; by = [p[1] for p in g.corners(x, y, yaw)]
            overlap = min(bx) < 300 and (min(by) < 300 or max(by) > 2100)
            if not overlap and c[0] < mn[0]: mn[0] = c[0]; mn[1] = (c[1], st["stage"], round(x), round(y), round(yaw, 1), r.clock[0])
rig.on_tick = tick
st = rig.run()
print("\n==== zone", zone, "grids", grids, st["state"], "elapsed", st["elapsed_ms"], "counts", rig.counts(), "waypoints", rig.waypoints, "ready_at", ready[0])
print("independent lane min clearance: %.2f %s" % (mn[0], mn[1]), "| net peak %.1f deg" % net[1])
route = rig.car.route_dump().strip(';').split(';')
cur = None
for p in route:
    s, i, x, y, yaw = p.split(',')
    if s != cur: print(); print("stage", s, end=": "); cur = s
    print("(%s,%s,%s)" % (x, y, yaw), end=" ")
print()
