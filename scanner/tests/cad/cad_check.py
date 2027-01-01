#!/usr/bin/python3
"""cad_check.py SCANNER_CAD SCANNER_SOLID: parts of known size -> solid -> a mesh of its visible sides -> CAD: the sizes must come back."""
import json, os, struct, subprocess, sys, tempfile
import numpy as np

cad, solid = sys.argv[1:]
rng = np.random.default_rng(1)
env = dict(os.environ, SCANNER_SOLID=solid)


def mesh_file(tri, file, tilt=1.5):
    """small triangles all over the surface, without the underside, a little noisy and tilted, as SCMESH1"""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    a = np.linalg.norm(n, axis=1)
    n /= np.maximum(a, 1e-12)[:, None]
    i = rng.choice(len(tri), int(a.sum() / 2 * 9), p=a / a.sum())
    i = i[n[i, 2] > -.5]
    u, w = np.sqrt(rng.random(len(i))), rng.random(len(i))
    c = (1 - u)[:, None] * tri[i, 0] + (u * (1 - w))[:, None] * tri[i, 1] + (u * w)[:, None] * tri[i, 2]
    c += n[i] * rng.normal(0, .02, len(i))[:, None]
    x = np.cross(n[i], [.3, .5, .8])
    x /= np.linalg.norm(x, axis=1)[:, None]
    y = np.cross(n[i], x)
    v = np.stack([c + .05 * x, c - .025 * x + .04 * y, c - .025 * x - .04 * y], 1).reshape(-1, 3)
    s, k = np.sin(np.radians(tilt)), np.cos(np.radians(tilt))
    v = v @ np.array([[1, 0, 0], [0, k, s], [0, -s, k]]) + [4, -7, 3]
    with open(file, 'wb') as f:
        f.write(b'SCMESH1\n' + struct.pack('<6I', 0, 0, len(v), len(v) // 3, 0, 0))
        f.write(v.astype('<f4').tobytes() + np.arange(len(v), dtype='<u4').tobytes())


def view(file):
    b = open(file, 'rb').read()
    assert b[:8] == b'SCCAD01\n'
    nv, nt = struct.unpack_from('<2I', b, 8)
    assert len(b) == 16 + nv * 24 + nt * 12
    v, n = (np.frombuffer(b, '<f4', nv * 3, 16 + k * nv * 12).reshape(-1, 3).astype(float) for k in (0, 1))
    t = np.frombuffer(b, '<u4', nt * 3, 16 + nv * 24).reshape(-1, 3)
    out = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
    assert ((out * n[t[:, 0]]).sum(1) > -1e-6).mean() > .99, 'normals and triangles disagree'
    return v[t]


def run(sizes, d):
    """-> (exit code, output, sizes found)"""
    with open(d + '/in.json', 'w') as f:
        json.dump(sizes, f)
    r = subprocess.run([solid, d + '/in.json', d + '/in.step', d + '/in.bin'], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    tri = view(d + '/in.bin')
    volume = np.einsum('ij,ij->i', tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6
    assert abs(volume / float(r.stdout.split()[-1]) - 1) < .01, 'the view is not the solid'
    mesh_file(tri, d + '/mesh.bin')
    return measure(d)


def measure(d):
    r = subprocess.run([sys.executable, cad, d + '/mesh.bin', d], capture_output=True, text=True, env=env)
    found = json.load(open(d + '/cad.json')) if r.returncode == 0 else None
    assert all(os.path.exists(d + '/' + f) == (r.returncode == 0) for f in ('cad.step', 'cad.bin', 'cad.json'))
    return r.returncode, r.stdout + r.stderr, found


def near(a, b, tol, what):
    assert abs(a - b) <= tol, '%s: %.3f, should be %.3f' % (what, a, b)


around = lambda k, r, rad: [[r * np.cos(2 * np.pi * i / k), r * np.sin(2 * np.pi * i / k), rad] for i in range(k)]
half = [.105, .1, .09, .075, .055, .03]
parts = {
    'flange': dict(bottom=0, edges=[0, 12, 30], tops=[15, 5], holes=[[0, 0, 4]] + around(6, 21, 2.5), gear=None),
    'gear, twisted': dict(bottom=0, edges=[0, 11, 12.5, 25.5, 27], tops=[18, 8, 5, 8], holes=[[0, 0, 3]] + around(5, 20, 2), gear=dict(teeth=20, twist=-.036, phase=.1, tip=11, root=8.8, half=half)),
    'gear, straight': dict(bottom=0, edges=[0, 11, 25], tops=[16, 6], holes=[], gear=dict(teeth=20, twist=0, phase=0, tip=11, root=8.8, half=half)),
}
with tempfile.TemporaryDirectory() as d:
    for name, s in parts.items():
        code, text, f = run(s, d)
        assert code == 0, name + ': ' + text
        assert len(f['edges']) == len(s['edges']), (name, f['edges'])
        for a, b in zip(f['edges'][1:], s['edges'][1:]):
            near(a, b, .1, name + ', radius')
        for a, b in zip(f['tops'], s['tops']):
            near(a, b, .25, name + ', height')
        assert len(f['holes']) == len(s['holes']), (name, f['holes'])
        for a, b in zip(sorted(h[2] for h in f['holes']), sorted(h[2] for h in s['holes'])):
            near(a, b, .15, name + ', hole')
        if s['gear']:
            assert f['gear']['teeth'] == s['gear']['teeth']
            near(f['gear']['twist'], s['gear']['twist'], .001, name + ', twist')
            near(f['gear']['tip'], s['gear']['tip'], .1, name + ', tip')
            near(f['gear']['root'], s['gear']['root'], .25, name + ', root')
        else:
            assert f['gear'] is None
        assert open(d + '/cad.step').read(13) == 'ISO-10303-21;'
        print('ok', name, '%.1f s' % f['seconds'])
    # what it cannot do is refused with a sentence, and no old CAD stays
    x, y, z = 40., 25., 12.
    c = np.array([[i & 1, i >> 1 & 1, i >> 2] for i in range(8)], float) * [x, y, z]
    box = np.array([[4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [1, 3, 7], [1, 7, 5], [3, 2, 6], [3, 6, 7], [2, 0, 4], [2, 4, 6]])
    mesh_file(c[box], d + '/mesh.bin')
    code, text, f = measure(d)
    assert code == 1 and 'not round' in text.strip().split('\n')[-1], text
    open(d + '/mesh.bin', 'wb').write(b'SCMESH1\n' + struct.pack('<6I', *[0] * 6))
    code, text, f = measure(d)
    assert code == 1 and 'too little surface' in text, text
    print('ok refused')
