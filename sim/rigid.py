"""Does a robot hold together, and is what should turn really driven? Every joint found by lcheck (LDraw snap data) becomes
constraints on the two parts' small motions: studs, plugs and axles in cross holes hold everything, a pin leaves its own rotation, an
axle in a round hole leaves rotation and sliding. Free motions left over = loose or turning parts. Not modelled: friction, play,
strength. usage: python3 rigid.py builder|tug|placer|lifter [-v]"""
import sys, os, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
import asm2, periph, worker2, lowmods, shoulder, lcheck
from asm2 import P
LOCK = {'axle-lock', 'stud', 'plug', 'clip'}
def robot(cfg):
    P.clear(); M = np.eye(4); worker2.build(M0=M, tag='rob', body='r', P=P, modules={'core', 'trackL', 'trackR'})
    periph.kit('A', 'motor', M @ periph.M0REF_INV, 'r')
    periph.kit('B', 'sensor', M @ periph.M0REF_INV, 'r')
    shoulder.tool(M, 0.0, {'builder': 'grip', 'tug': 'hook', 'placer': 'place', 'lifter': 'fork'}[cfg], body='r')
    return [dict(p) for p in P if p['part'] not in ('3873', '23816a') and not p['part'].startswith('~')]
def solve(Q, joints, ground):
    D = {q['name']: k for k, q in enumerate(Q)}; rows = []; S = 100.0
    for a, b, kind, c, u in joints:
        c = np.array(c)/S; u = np.array(u)/np.linalg.norm(u); n1 = np.cross(u, [1, 0, 0]) if abs(u[0]) < .9 else np.cross(u, [0, 1, 0])
        n1 /= np.linalg.norm(n1); n2 = np.cross(u, n1); v = lambda d: np.r_[d, np.cross(c, d)]; r = lambda d: np.r_[0, 0, 0, d]
        R = [v(n1), v(n2), r(n1), r(n2)] + ([v(u)] if kind != 'axle-free' else []) + ([r(u)] if kind in LOCK else [])
        for x in R:
            z = np.zeros(6*len(Q)); z[6*D[a]:6*D[a] + 6] = x; z[6*D[b]:6*D[b] + 6] = -x; rows.append(z)
    keep = [i for i in range(6*len(Q)) if i//6 != D[ground]]; A = np.array(rows)[:, keep]
    U, s, Vt = np.linalg.svd(A); N = Vt[(s > 1e-6).sum():]; names = [q['name'] for q in Q if q['name'] != ground]
    return N, names
def spin_only(N, names, Q, joints):
    """a part whose free motion is only a turn (and slide) about its own long axis: pins and axles spinning in place"""
    D = {q['name']: q for q in Q}; out = {}
    for k, n in enumerate(names):
        B = N[:, 6*k:6*k + 6]; q = D[n]
        if np.abs(B).max() < 1e-6: continue
        c = q['M'][:3, 3]/100; vals = []
        W = B[:, 3:]; V = B[:, :3] + np.cross(W, c)
        u = q['M'][:3, 0] if q['part'] in ROD else q['M'][:3, 2] if q['part'] in ('3648b', '32123a') else None
        ok = u is not None and np.abs(np.cross(W, u)).max() < 1e-6 and np.abs(np.cross(V, u)).max() < 1e-6
        out[n] = 'spins/slides in place' if ok else 'MOVES'
    return out
ROD = ('2780', '6558', '3749', '43093', '3704', '32062', '4519', '3705', '3706', '3707', '44294', '32073', '32002', '32556', '99008', '3708', '3673')
if __name__ == '__main__':
    cfg = sys.argv[1]; Q = robot(cfg); r = lcheck.run(Q, verbose=False); hub = next(q['name'] for q in Q if q['part'] == '26910')
    J = r['joints'] + [(a, b, k, D, np.array([1., 0, 0])) for a, b, k, D in []]
    N, names = solve(Q, J, hub); st = spin_only(N, names, Q, J); mv = [n for n, k in st.items() if k == 'MOVES']
    print(cfg, len(Q), 'parts, joints', len(J), 'free motions', len(N), 'clashes', r['clashes'], r['bad_fits']); print('MOVES:', mv)
    if '-v' in sys.argv: print('spin:', [n for n, k in st.items() if k != 'MOVES'])
