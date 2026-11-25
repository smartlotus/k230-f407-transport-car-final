import re, subprocess, sys, json, shutil
from functools import reduce
PY = sys.executable
src = open('/tmp/m17review/z1g3.tlm', 'rb').read().split(b'\n')[:-1]
side = open('/tmp/m17review/z1g3.tlm.json', 'rb').read()

def seal(body):  # body = b'T,X,...'
    return b'$' + body + b'*' + b'%02X' % reduce(lambda a, b: a ^ b, body, 0)

def find(t, pred):
    for i, ln in enumerate(src):
        if ln.startswith(b'$T,' + t + b','):
            f = ln[1:ln.index(b'*')].split(b',')
            if pred(f): return i, f
    raise SystemExit('not found ' + t.decode())

def run(name, lines):
    p = '/tmp/m17review/t_%s.tlm' % name
    open(p, 'wb').write(b'\n'.join(lines) + b'\n'); open(p + '.json', 'wb').write(side)
    r = subprocess.run([PY, '-B', '-m', 'host.tools.replay', p, '--json', p + '.replay.json'], capture_output=True, text=True)
    j = json.load(open(p + '.replay.json'))
    print('%-22s exit=%d consistent=%s steps_completed=%s div=%s err=%s parse_errors=%s' % (
        name, r.returncode, j['consistent'], j.get('steps_completed'), j.get('first_divergence'), j.get('error'), j.get('parse_errors')))

# 1 wheel pulse edit at step 3000
i, f = find(b'I', lambda f: f[2] == b'3000'); f[7] = b'%d' % (int(f[7]) + 40)
l = list(src); l[i] = seal(b','.join(f)); run('wheel_p0+40@3000', l)
# 2 delete I frame of step 1234
i, f = find(b'I', lambda f: f[2] == b'1234'); l = list(src); del l[i]; run('del_I@1234', l)
# 3 corrupt checksum
l = list(src); l[5000] = l[5000][:-2] + (b'00' if l[5000][-2:] != b'00' else b'01'); print('corrupt line', 5001, l[5000][:20]); run('bad_checksum', l)
# 4 flip one byte of a V frame after step 2000
i, f = find(b'V', lambda f: int(f[2]) > 2000); h = bytearray(f[3]); h[10] = ord('F') if h[10] != ord('F') else ord('E'); f[3] = bytes(h)
print('V edit at step', f[2].decode()); l = list(src); l[i] = seal(b','.join(f)); run('V_byte_flip', l)
# 5 E frame ok 1 -> 0
i, f = find(b'E', lambda f: f[3] == b'1' and int(f[2]) > 1000); print('E edit at step', f[2].decode())
g = f[:3] + [b'0', b'0', b'0', b'0', b'0', b'0', b'00000000', b'00000000', b'00000000', b'00000000', b'0', b'0']
l = list(src); l[i] = seal(b','.join(g)); run('E_ok->0', l)
# 6 O.calls: vision_write returned false (clear bit 128) on a step that wrote vision
i, f = find(b'O', lambda f: int(f[3]) & 128 and int(f[2]) > 500); print('O edit at step', f[2].decode(), 'calls', f[3].decode())
f[3] = b'%d' % (int(f[3]) & ~128); l = list(src); l[i] = seal(b','.join(f)); run('O_vision_write_false', l)
# 7 G yaw_rate bit flip at step 4000
i, f = find(b'G', lambda f: f[2] == b'4000'); f[6] = b'%08X' % (int(f[6], 16) ^ 0x00400000); l = list(src); l[i] = seal(b','.join(f)); run('G_yawrate@4000', l)
# 8 truncated tail (record cut mid-run at a frame boundary, last step incomplete: drop its O and S)
i, f = find(b'I', lambda f: f[2] == b'6000'); run('truncated@6000', list(src[:i + 1]))
