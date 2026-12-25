"""Gates of the factory: every construction part comes in through one of these, on rails or on a belt, and empty trains, empty pallets and finished robots leave through them.
Behind a gate lies the parts store: there a train gets its next single parts. In the model that happens at one moment, while the whole train is out of sight (`hidden`);
nothing may appear or vanish in front of a gate (checked by flow.py).
A gate: two brick pillars and a beam of overlapping bricks on top."""
import numpy as np
import asm2
from asm2 import T, R, add, P, LBG, DBG, ORG, YEL, BLU
XR = -2760.0
#        name    wall across  plane     opening from .. to   height (LDU)
GATES = {'P': ('x', 2600.0, -210.0, 210.0, 480), 'R': ('z', -1010.0, XR - 300, XR + 340, 672),
         'SA': ('z', 7690.0, -2120.0, -1140.0, 408), 'SB': ('z', -7710.0, -2120.0, -1140.0, 408),
         'NA': ('z', 4210.0, 2660.0, 3300.0, 408),    'NB': ('z', -4230.0, 2660.0, 3300.0, 408),
         'G':  ('z', -4390.0, -6860.0, -6140.0, 744),
         'H':  ('z', -4390.0, -3980.0, -3260.0, 744),
         'E':  ('x', -6200.0, -330.0, 290.0, 744)}
def hidden(x, z, m=0.0):
    """is a wagon with its middle here wholly behind a gate? m: half its length"""
    return abs(z) > 7710 + m or (abs(z) > 4230 + m and x > 2500) or (x < -6200 - m and abs(z) < 700) or (x < -3100 and z < -4390 - m) or (x > 2600 + m and abs(z) < 260) or (z < -1000 - m and -3400 < x < -2300)
BR = {8: '3007', 6: '2456', 4: '3001', 3: '3002', 2: '3003'}
OUTWARD = {'SA': 1, 'SB': -1, 'NA': 1, 'NB': -1, 'G': -1, 'H': -1, 'E': -1, 'P': 1, 'R': -1, 'W': 1, 'V': -1, 'Y': -1}
def hall(name, depth=5200.0):
    """box of the parts store behind a gate (film only, a stand-in for the building): (lo, hi) in LDU"""
    ax, pl, a, b, H = GATES[name]; s = OUTWARD[name]; u = sorted((pl + 24*s, pl + depth*s)); lo, hi = np.array([a, -H, u[0]]), np.array([b, 0.0, u[1]])
    return (lo, hi) if ax == 'z' else (lo[[2, 1, 0]], hi[[2, 1, 0]])
WORKS = {'W': ('x', 1700.0, -480.0, 480.0, 408), 'V': ('x', -3500.0, 200.0, 420.0, 408)}          # the wagon works (works.py), in its own frame
WORKS['Y'] = ('x', -1500.0, -1450.0, -930.0, 408)                       # brick press (site_wagon.py)
GATES.update(WORKS)
def _run(n, first):
    """n studs in pieces of up to 8, the first one `first` long"""
    out = [first] if first < n else [n]; n -= out[0]
    while n > 0: k = 8 if n >= 8 and n != 9 and n != 10 - 1 else (6 if n >= 6 and n - 6 != 1 else 4 if n >= 4 and n - 4 != 1 else min(n, 3) if n != 4 else 4); k = min(k, n); k = k if k in BR else 2; out.append(k); n -= k
    return out
def gate(name):
    ax, plane, a, b, H = GATES[name]; Q = R('y', 90) if ax == 'x' else np.eye(4); n0 = len(P)
    def put(nm, part, col, u, y, turn=False): add(f'gt{name}_{nm}', part, col, (T(plane, y, u) @ R('y', 90)) if ax == 'x' else T(u, y, plane), 'frame')
    n = int(H//24)
    for s, u in ((0, a - 40), (1, b + 40)):
        for k in range(n): put(f'p{s}_{k}', '3001', DBG if k % 4 < 2 else LBG, u, -24*(k + 1))
    L = int(round((b - a + 160)/20))
    for j in range(4):
        u = a - 80
        for i, w in enumerate(_run(L, (8, 4, 6, 2)[j])): put(f'l{j}_{i}', BR[w], (ORG, YEL)[j % 2], u + 10*w, -24*(n + j + 1)); u += 20*w
def build(names):
    for n in names: gate(n)
