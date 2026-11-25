import sys
sys.argv = ['x']; sys.path.insert(0, '/tmp/k230v2-scratch')
import measure as m
from host.sim.kin.rig import Rig
def run(cfg):
    rig = Rig(zone=1, grids=[3], configure=cfg)
    fs = {}; mn = [1e9, None]; last = [None]
    def tick(r, st):
        if st["state"] == "READY": r.buttons["start"] = 1
        if st["state"] == "RUN" or st["mission"] not in (None, "IDLE"):
            k = st.get("follow_state"); fs[k] = fs.get(k, 0) + 10
        x, y, yaw = r.truth()
        if st["stage"] in (1,2,3,4,5,6) or (st["stage"] in (0,7) and m.cls(x, y) != 3 and (x > 450 or y > 450)):
            if last[0] is None or abs(x-last[0][0]) > 2 or abs(y-last[0][1]) > 2 or abs(yaw-last[0][2]) > 0.5:
                last[0] = (x, y, yaw); body = m.corners(x, y, yaw)
                for rc in m.RECTS:
                    if abs(x - min(max(x, rc[0]), rc[2])) > 420 or abs(y - min(max(y, rc[1]), rc[3])) > 420: continue
                    c = m.clearance(body, rc)
                    if c < mn[0]: mn[0] = c; mn[1] = (rc[4], st["stage"], round(x), round(y), round(yaw))
    rig.on_tick = tick
    st = rig.run()
    return st["state"], st["mission_fault"], st["elapsed_ms"], fs, mn, rig.counts()
for cruise, accel, turn, tacc in [(250,500,60,180),(400,500,60,180),(400,800,90,270),(500,1000,120,360),(600,1000,120,360),(800,1500,180,540)]:
    cfg = {"cruise_mm_s": cruise, "follower.cruise_mm_s": cruise, "follower.accel_mm_s2": accel,
           "follower.turn_deg_s": turn, "follower.turn_accel_deg_s2": tacc}
    s, mf, el, fs, mn, cnt = run(cfg)
    drive = sum(v for k, v in fs.items() if k in ("TURN", "MOVE", "SETTLE", "FINE"))
    print(cruise, accel, turn, tacc, '->', s, mf, 'elapsed', el, 'TURN', fs.get("TURN"), 'MOVE', fs.get("MOVE"), 'SETTLE', fs.get("SETTLE"), 'drive', drive, 'min %.1f %s' % (mn[0], mn[1]), cnt)
