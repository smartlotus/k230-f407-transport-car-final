# Independent check of a level-2 .tlm record. Does not import host.tools.telemetry.
import json, re, struct, sys, zlib
from functools import reduce

path = sys.argv[1]
data = open(path, 'rb').read()
lines = data.split(b'\n')
assert lines[-1] == b'', 'record must end with newline'
lines = lines[:-1]

bad = 0
frames = []          # (type, fields, rawlen)
for n, ln in enumerate(lines, 1):
    m = re.fullmatch(rb'\$T,([A-Z]),([^*]*)\*([0-9A-F]{2})', ln)
    if not m: bad += 1; print('malformed line', n, ln[:60]); continue
    body = ln[1:ln.index(b'*')]
    x = reduce(lambda a, b: a ^ b, body, 0)
    if x != int(m.group(3), 16): bad += 1; print('bad checksum line', n); continue
    assert len(ln) + 1 <= 512, ('frame too long', n, len(ln) + 1)
    frames.append((m.group(1).decode(), m.group(2).decode().split(','), len(ln) + 1))
print('lines', len(lines), 'frames', len(frames), 'bad', bad)

# group into steps: H has no step field and belongs to the step of the next frame
steps = {}; order = []; pend_h = []
for t, f, sz in frames:
    if t == 'H': pend_h.append((t, f, sz)); continue
    s = int(f[0])
    if s not in steps: steps[s] = []; order.append(s)
    steps[s].extend(pend_h); pend_h = []
    steps[s].append((t, f, sz))
assert not pend_h
assert order == list(range(1, len(order) + 1)), 'steps not contiguous from 1'
N = len(order)
print('steps', N)

f32 = lambda h: struct.unpack('<f', struct.pack('<I', int(h, 16)))[0]
TRIG = None
pat = re.compile(r'H?IA?G*V*R*E?OC?S?X?')
counts = {}
sizes2, sizes1 = [], []
prev_now = None; last_s_trig = None; s_fields_n = set()
h_steps = []; viol = []
S_IDX = None
for s in order:
    fr = steps[s]
    seq = ''.join(t for t, _, _ in fr)
    if not pat.fullmatch(seq): viol.append(('order', s, seq))
    for t, _, _ in fr: counts[t] = counts.get(t, 0) + 1
    sizes2.append(sum(sz for _, _, sz in fr))
    sizes1.append(sum(sz for t, _, sz in fr if t in 'HSX'))
    by = {}
    for t, f, _ in fr: by.setdefault(t, []).append(f)
    if 'H' in by:
        h_steps.append(s)
        ver, cid, lvl, drill, pmask = by['H'][0]
        if (ver, lvl) != ('1', '2'): viol.append(('H', s, by['H'][0]))
    I = by['I'][0]
    assert len(I) == 13, len(I)
    now = int(I[1])
    if prev_now is not None and now - prev_now != 10: viol.append(('now', s, prev_now, now))
    prev_now = now
    O = by['O'][0]
    assert len(O) == 13, len(O)
    if 'S' in by:
        S = by['S'][0]; s_fields_n.add(len(S))
        text = ','.join(S[1:])
        if '%08X' % zlib.crc32(text.encode()) != O[12]: viol.append(('status_crc', s))
        # contract order after step: state,stop,zone,round_id,elapsed,idle,flags,loc,x,y,yaw,sigma_major,sigma_yaw,gyro_bias,speed_limit,vx,vy,wz,lane_clearance,
        # radar,failed_stage,grid_count,turn_fallbacks,scan_mode,scan_station,scan_target,vacc,vrej,feature_frames,mission,mission_fault,stage,waypoint,operation,
        # transfer x8, base_x,base_y,base_yaw, grip_stage,grip_fault, cargo3,process3,buffer3,layers3, task, drill, follow_state, follow_reached, now_ms
        v = S[1:]
        idx = dict(state=0, stop=1, flags=6, loc=7, mission=29, mission_fault=30, stage=31, waypoint=32, operation=33,
                   grip_stage=45, grip_fault=46, follow_state=61, now_ms=63)
        assert len(v) == 64, len(v)
        if int(v[idx['now_ms']]) != now: viol.append(('S.now_ms', s))
        trig = tuple(v[idx[k]] for k in ('state', 'stop', 'flags', 'loc', 'mission', 'mission_fault', 'stage', 'waypoint', 'operation', 'follow_state', 'grip_stage', 'grip_fault'))
        if s != 1 and s % 5 != 0 and trig == last_s_trig: viol.append(('S-not-due', s))
        last_s_trig = trig
        last_S = v
    else:
        if s == 1 or s % 5 == 0: viol.append(('S-missing', s))
exp_h = [s for s in order if s % 500 == 1]
print('H steps ok:', h_steps == exp_h, len(h_steps))
print('frame counts', dict(sorted(counts.items())))
print('S field counts', s_fields_n)
print('violations', len(viol), viol[:8])

def stats(v):
    w = sorted(v); n = len(w)
    # nearest-rank p99
    import math
    return round(sum(w) / n, 2), w[max(0, math.ceil(0.99 * n) - 1)], w[-1]
for name, v in (('L2', sizes2), ('L1(H+S+X subset)', sizes1)):
    mean, p99, mx = stats(v)
    print(name, 'bytes/step mean', mean, 'p99', p99, 'max', mx,
          '| 460800: mean %.2f%% p99 %.2f%% max %.2f%%' % tuple(x * 100 * 10 / 460800 * 100 for x in (mean, p99, mx)),
          '| 921600: mean %.2f%% p99 %.2f%% max %.2f%%' % tuple(x * 100 * 10 / 921600 * 100 for x in (mean, p99, mx)))
print('total bytes', sum(sizes2), 'file', len(data))
v = last_S
print('final S: state', v[0], 'stop', v[1], 'elapsed_ms', v[4], 'x', round(f32(v[8]), 3), 'y', round(f32(v[9]), 3), 'yaw_rad', round(f32(v[10]), 5),
      'mission', v[29], 'cargo/process/buffer/layers', v[47:59], 'task', v[59], 'follow_reached', v[62], 'now_ms', v[63])
# longest run of consecutive steps above the 460800 per-step budget (46080 B/s -> 460.8 B/step)
run = best = 0; over = 0
for b in sizes2:
    if b > 460.8: run += 1; over += 1; best = max(best, run)
    else: run = 0
print('steps over 460.8 B: %d (%.1f%%), longest consecutive run %d steps' % (over, over * 100 / N, best))
# worst backlog if the UART drains 460.8 B/step
backlog = worst = 0.0
for b in sizes2:
    backlog = max(0.0, backlog + b - 460.8); worst = max(worst, backlog)
print('worst queue backlog at 460800 baud: %.0f B' % worst)
backlog = worst = 0.0
for b in sizes1:
    backlog = max(0.0, backlog + b - 460.8); worst = max(worst, backlog)
print('worst queue backlog at 460800 baud, L1: %.0f B' % worst)
