# Independent closed-loop check of the aligner reference, using my own camera and arm forward models.
import math, sys
sys.path.insert(0, 'docs/handoff/review-scripts')
import camcheck_lib as cc
from host.ref import aligner as al
m = dict(fx=328, fy=328, cx=319.5, cy=179.5, k1=0, k2=0, mount=[1, 0, 0, 0, -1, 0, 0, 0, -1])
armc = dict(px=79.05, py=33, r=180, e=0); cam_arm = dict(pivot_x_mm=79.05, pivot_y_mm=33, radius_mm=180, lateral_mm=0)
geom = dict(pivot_x_mm=79.05, pivot_y_mm=33, r_cam_mm=180, tcp_out_mm=15, tcp_lat_mm=0.0, tcp_below_mm=80)
reach = dict(yaw_min_rad=math.radians(-90), yaw_max_rad=math.radians(145), slide_min_mm=-25, slide_max_mm=35)
cfg = dict(tol_px=2.5, frames=3, max_age_ms=175, max_step_px=40)
task = dict(transfer_id=7, mode='COLOR', station='RAW', target_id=2, plane_z_mm=70.0, grip_lift_mm=227.0, gap_mm=60.0)
def my_tcp(th, s): r = 195 + s; return (79.05 - r * math.sin(th), 33 + r * math.cos(th))
def obs(frame, target, th, h, now):
    uv = cc.b2p(m, armc, th, h, target[0], target[1], 70.0)
    return dict(valid=True, has_pixels=True, simulated=False, is_simulated=False, camera_id='ARM', received_ms=now - 40, frame_id=frame, mode='COLOR', station='RAW',
                target_id=2, u_px=uv[0], v_px=uv[1], stable=True, frame_present=True, ok=True)
import inspect
src = inspect.getsource(al._obs_usable); print(src[:700])

ARMCAM = al.VISION_CAMERA_ARM
def run(name, target, th0_deg, s0, h=250.0):
    a = al.reset(); th, s = math.radians(th0_deg), s0; now = 1000; frame = 10; hist = []
    for cycle in range(8):
        o = obs(frame, target, th, h, now); o['camera_id'] = ARMCAM
        fb = dict(valid=True, moving=False, actual=dict(yaw_deg=math.degrees(th), lift_mm=h, slide_mm=s, gap_mm=60.0))
        ok, r = al.step(a, cfg, task, o, fb, now, m, cam_arm, geom, reach)
        if not ok: hist.append('none'); break
        tgt = r['target']
        landing = my_tcp(math.radians(tgt['yaw_deg']), tgt['slide_mm'])
        hist.append((r['reach'], round(math.hypot(r['error_px'][0], r['error_px'][1]), 3), r['streak'], r['aligned'], round(math.hypot(landing[0] - target[0], landing[1] - target[1]), 4)))
        if cycle == 0 and r['reach'] in ('OK', 0): th, s = math.radians(tgt['yaw_deg']), tgt['slide_mm']      # move the arm once to the solved target
        frame += 1; now += 100
    print('%-30s (reach, |err| px, streak, aligned, landing miss mm) per cycle:' % name); [print('    ', x) for x in hist[:6]]
    return r
run('reachable target', my_tcp(math.radians(-40), 12.0), -70, 0.0)
r = run('too far (slide long)', my_tcp(math.radians(-40), 90.0), -70, 0.0)
print('    base move suggestion', [round(x, 2) for x in r['base_move_mm']], '-> after moving the base the target sits at slide', round(math.hypot(my_tcp(math.radians(-40), 90.0)[0] - r['base_move_mm'][0] - 79.05, my_tcp(math.radians(-40), 90.0)[1] - r['base_move_mm'][1] - 33) - 195, 3), '(mid travel is 5)')
# stale observation and duplicate frame id
a = al.reset(); th, s = math.radians(-40), 12.0; tgt = my_tcp(th, s); fb = dict(valid=True, moving=False, actual=dict(yaw_deg=-40.0, lift_mm=250.0, slide_mm=12.0, gap_mm=60.0))
seq = []
for frame, now, age in ((1, 1000, 40), (1, 1010, 50), (2, 1100, 40), (3, 1200, 300), (4, 1300, 40), (5, 1400, 40), (6, 1500, 40)):
    o = obs(frame, tgt, th, 250.0, now); o['camera_id'] = ARMCAM; o['received_ms'] = now - age
    ok, r = al.step(a, cfg, task, o, fb, now, m, cam_arm, geom, reach); seq.append((frame, age, ok, r['streak'] if ok else None, r['aligned'] if ok else None))
print('frame, age, returned, streak, aligned:', seq)
