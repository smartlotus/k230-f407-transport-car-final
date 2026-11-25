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
def run(name, blob, tol=False):
    p = '/tmp/m17review/t_%s.tlm' % name
    open(p, 'wb').write(blob); open(p + '.json', 'wb').write(side)
    cmd = [PY, '-B', '-m', 'host.tools.replay', p, '--json', p + '.replay.json'] + (['--tolerance'] if tol else [])
    r = subprocess.run(cmd, capture_output=True, text=True)
    j = json.load(open(p + '.replay.json'))
    print('%-30s tol=%-5s exit=%d consistent=%s completed=%s trunc=%s div=%s err=%s perr=%d' % (
        name, tol, r.returncode, j['consistent'], j.get('steps_completed'), j.get('truncated_tail'), j.get('first_divergence'), j.get('error'), len(j.get('parse_errors') or [])))
i5001, _ = find(b'I', lambda f: f[2] == b'5001')
for tol in (False, True):
    run('clean', raw, tol)
    run('midline@5001', b'\n'.join(src[:i5001 + 2]) + b'\n' + src[i5001 + 2][:17], tol)
    j, g = find(b'S', lambda g: int(g[2]) >= 5001); k, o = find(b'O', lambda o: o[2] == g[2])
    run('cut_before_S@%s' % g[2].decode(), b'\n'.join(src[:k + 1]) + b'\n', tol)
    run('partial_next_I', b'\n'.join(src[:i5001]) + b'\n' + src[i5001][:9], tol)
    # earlier tamper + midline cut
    i, f = find(b'I', lambda f: f[2] == b'3000'); f[7] = b'%d' % (int(f[7]) + 40); l = list(src[:i5001 + 2]); l[i] = seal(b','.join(f))
    run('tamper3000+midline', b'\n'.join(l) + b'\n' + src[i5001 + 2][:17], tol)
    # last step O altered, nothing after
    l = list(src[:k + 1]); f = l[k][1:l[k].index(b'*')].split(b','); f[3] = b'%d' % (int(f[3]) ^ 1); l[k] = seal(b','.join(f))
    run('last_O_altered', b'\n'.join(l) + b'\n', tol)
# board-like: last step's O differs within tolerance (1 ulp in w0 while kind=1), then cut before S -> should be truncated tail in tolerance mode
j, g = find(b'S', lambda g: int(g[2]) >= 5001)
k, o = find(b'O', lambda o: int(o[2]) >= int(g[2]) and o[4] == b'1' and o[5] not in (b'00000000', b'80000000') and any(x.startswith(b'$T,S,' + o[2] + b',') for x in src))
o2 = list(o); o2[5] = b'%08X' % (int(o[5], 16) + 1); l = list(src[:k + 1]); l[k] = seal(b','.join(o2))
print('ulp edit at step', o[2].decode(), o[5], '->', o2[5])
run('ulp_O_then_cut_before_S', b'\n'.join(l) + b'\n', True)
# same ulp edit, record continues (complete) -> tolerant consistent, exact diverges
l = list(src); l[k] = seal(b','.join(o2))
run('ulp_O_full_record', b'\n'.join(l) + b'\n', True)
run('ulp_O_full_record', b'\n'.join(l) + b'\n', False)
