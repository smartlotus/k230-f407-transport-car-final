import subprocess, sys, json
from functools import reduce
PY = sys.executable
raw = open('/tmp/m17review/z1g3.tlm', 'rb').read()
src = raw.split(b'\n')[:-1]
side = open('/tmp/m17review/z1g3.tlm.json', 'rb').read()
seal = lambda body: b'$' + body + b'*' + b'%02X' % reduce(lambda a, b: a ^ b, body, 0)
def find(t, pred):
    for i, ln in enumerate(src):
        if ln.startswith(b'$T,' + t + b','):
            f = ln[1:ln.index(b'*')].split(b',')
            if pred(f): return i, f
def run(name, blob):
    p = '/tmp/m17review/t_%s.tlm' % name
    open(p, 'wb').write(blob); open(p + '.json', 'wb').write(side)
    r = subprocess.run([PY, '-B', '-m', 'host.tools.replay', p, '--json', p + '.replay.json'], capture_output=True, text=True)
    j = json.load(open(p + '.replay.json'))
    print('%-24s exit=%d consistent=%s steps=%s completed=%s div=%s err=%s parse_errors=%s' % (
        name, r.returncode, j['consistent'], j.get('steps'), j.get('steps_completed'), j.get('first_divergence'), j.get('error'), j.get('parse_errors')))
i, f = find(b'G', lambda f: f[2] == b'4000'); print('G@4000 fields', f)
# first G with a non-zero yaw rate after step 1000
i, f = find(b'G', lambda f: int(f[2]) > 1000 and f[6] not in (b'00000000', b'80000000')); print('nonzero G', f)
f[6] = b'%08X' % (int(f[6], 16) ^ 0x00400000); l = list(src); l[i] = seal(b','.join(f)); run('G_yawrate_nonzero', b'\n'.join(l) + b'\n')
# G at 4000 replaced with 0.1 rad/s
i, f = find(b'G', lambda f: f[2] == b'4000'); f[6] = b'3DCCCCCD'; l = list(src); l[i] = seal(b','.join(f)); run('G_yawrate=0.1@4000', b'\n'.join(l) + b'\n')
# clean cut at a block boundary: keep steps 1..5000 complete
i, f = find(b'I', lambda f: f[2] == b'5001'); run('clean_cut@5000', b'\n'.join(src[:i]) + b'\n')
# cut mid-line inside step 5001
cut = b'\n'.join(src[:i + 2]) + b'\n' + src[i + 2][:17]; run('midline_cut@5001', cut)
# cut after a complete O frame of step 5001 but before its S (if S was due) -> find a step with S
j, g = find(b'S', lambda g: int(g[2]) >= 5001); k, o = find(b'O', lambda o: o[2] == g[2]); print('S-due step', g[2].decode())
run('cut_before_S', b'\n'.join(src[:k + 1]) + b'\n')
