"""Does a robot tip over? Weight and centre of gravity against the flat part of its tracks (|z| <= 80, |x| <= 156), worst arm angle, with load.
Plain parts: mesh volume x ABS density. Electric parts: assumed weights (hub with 6 AAA batteries, motor, sensor, weight brick), not weighed.
usage: python3 balance.py"""
import sys, os, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
import ldr, asm2, variants, arms, tools
from asm2 import P, T
W = {'26910': 145.0, '26913': 50.0, '26912': 20.0, '23816a': 1.0, '73090b': 50.0}          # g
_m = {}
def mass(pt):
    """g and centre (part frame)"""
    if pt not in _m:
        t = ldr.part(pt)['tris'].reshape(-1, 3, 3).astype(float); v = np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2]))/6; V = v.sum()
        c = (t.sum(1)*v[:, None]).sum(0)/4/V if abs(V) > 1 else t.reshape(-1, 3).mean(0); bb = np.ptp(t.reshape(-1, 3), 0).prod()
        if not 0.05*bb < abs(V) < bb: V = .3*bb; c = t.reshape(-1, 3).mean(0)             # open mesh: guess
        if pt in W: c = (t.reshape(-1, 3).min(0) + t.reshape(-1, 3).max(0))/2
        _m[pt] = (W.get(pt, abs(V)*0.04**3*1.05), c)
    return _m[pt]
for kind, load, rng in (('builder', 2.3, (0, 125)), ('tug', 0, (0, 125)), ('placer', 6.4, arms.RANGE), ('lifter', 11.0, arms.RANGE)):
    out = []
    for a in np.linspace(*rng, 8):
        P.clear(); variants.robot(kind, np.eye(4), max(a, .01)); m = []; c = []
        for p in P:
            if p['part'].startswith('~'): continue
            q = mass(p['part']); m.append(q[0]); c.append((p['M'] @ np.r_[q[1], 1])[:3])
        if load:
            g = [p for p in P if p['name'].split('_', 1)[1].startswith(('ut_t_grip', 't_grip', 'ut_t_peg', 't_peg', 't_foot0', 'ut_t_foot0'))] or [P[-1]]
            m.append(load); c.append(np.mean([p['M'][:3, 3] for p in g], 0) + [0, 20, -50 if kind == 'lifter' else 0])
        m = np.array(m); c = np.array(c); cg = (m[:, None]*c).sum(0)/m.sum(); out.append((a, m.sum(), cg))
    f = min(out, key=lambda o: o[2][2] + 80); s = max(out, key=lambda o: abs(o[2][0])); h = 30 - f[2][1]
    print(f'{kind:8s} {f[1]:.0f} g; centre of gravity {h*.4:.0f} mm up; front margin {(f[2][2] + 80)*.4:.0f} mm at arm {f[0]:.0f} deg; back margin {(80 - max(o[2][2] for o in out))*.4:.0f} mm; '
          f'side margin {(156 - abs(s[2][0]))*.4:.0f} mm; tips when braking harder than {(f[2][2] + 80)/h*9.81:.1f} m/s2')
