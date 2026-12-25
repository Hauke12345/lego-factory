"""The finished robot leaves the line on its own tracks: back from the tool station, a quarter turn on the spot on a tiled floor, out through the gate on the -z side."""
import numpy as np
import asm2, worker2, periph, shoulder, lcheck
from asm2 import T, R, add, P, LBG, DBG, BLK
XC = -2760.0; TOP = -120.0                      # middle of the turning floor; tile tops, level with the exit rails
HALF_T = 140.0                                  # track gauge / 2
BACK, OUT = 0.0, 1300.0
def _wall(n, along, u0, u1, v):
    """tiled wall two studs wide from u0 to u1 (centre line v), same courses as the exit rails"""
    Q = np.eye(4) if along == 'x' else R('y', 90); put = lambda nm, p, c, u, y: add(f'xf_{n}_{nm}', p, c, (T(u, y, v) if along == 'x' else T(v, y, u)) @ Q, 'frame')
    L = int(round((u1 - u0)/20))
    def run(first, sizes):
        out = []; n_ = L; k = first
        while n_ > 0:
            w = min(k, n_); w = max(s for s in sizes if s <= w); out.append(w); n_ -= w; k = max(sizes)
        return out
    for k in range(4):
        u = u0
        for i, w in enumerate(run(8 if k % 2 == 0 else 4, (8, 6, 4, 2))): put(f'{k}_{i}', {8: '3007', 6: '2456', 4: '3001', 2: '3003'}[w], DBG if k % 2 else LBG, u + 10*w, -24*(k + 1)); u += 20*w
    for k in range(2):
        u = u0
        for i, w in enumerate(run(8 if k == 0 else 4, (8, 6, 4, 2))): put(f'p{k}_{i}', {8: '3034', 6: '3795', 4: '3020', 2: '3022'}[w], LBG, u + 10*w, -104 - 8*k); u += 20*w
    u = u0
    for i, w in enumerate(run(4, (4, 2))): put(f't_{i}', {4: '87079', 2: '3068b'}[w], BLK, u + 10*w, TOP); u += 20*w
def floor():
    for v in (-210, -170, -90, -50, 50, 90, 170, 210): _wall(f'f{v}', 'x', XC - 220, XC + 220, v)
    for v in (-140, 140): _wall(f'c{v}', 'z', -1430.0, -230.0, XC + v)
_REF = {}
def pose(M_end, f):
    """M_end: robot frame at the tool station; f: 0 .. 1. Returns (M, extra phase of the left track, of the right one)"""
    x0 = shoulder.RX - 0.5; E = lambda a, b: 0.5 - 0.5*np.cos(np.pi*np.clip((f - a)/(b - a), 0, 1))
    xb = (XC - x0)*E(0.0, 0.22); th = 90.0*E(0.24, 0.50); out = OUT*E(0.52, 1.0); s = np.radians(th)*HALF_T
    C = T(XC, 0, -out) @ R('y', -th) @ T(-XC, 0, 0) @ T(xb, 0, 0)                                  # heading -x turns to -z
    return C @ M_end, -xb + out + s, -xb + out - s
def lift(M, phL, phR):
    """robot stands on the lowest edges of its links"""
    Q = []; worker2.build(M0=M, tag='t', body='t', P=Q, modules={'trackL'}, track_phase=phL); worker2.build(M0=M, tag='t', body='t', P=Q, modules={'trackR'}, track_phase=phR)
    C = np.array([[x, -8, z, 1] for x in (-26, 26) for z in (-1, 11)], float).T
    low = max(float((q['M'] @ C)[1].max()) for q in Q if q['part'] == '3873'); return T(0, TOP - low, 0) @ M
def robot(M_end, f, drive, cfg, kcfg, ta, body='robotx'):
    M, a, b = pose(M_end, f); M = lift(M, drive + a, drive + b)
    worker2.build(M0=M, tag='old', body=body, P=P, modules={'core'})
    for side, kind in kcfg.items():
        if kind: periph.kit(side, kind, M @ periph.M0REF_INV, body, pre='oldk') if True else None
    shoulder.tool(M, 0.0, cfg['tool'], body=body, a=ta)
    worker2.build(M0=M, tag='old', body=body, P=P, modules={'trackL'}, track_phase=drive + a); worker2.build(M0=M, tag='old', body=body, P=P, modules={'trackR'}, track_phase=drive + b)
    lcheck.RESTING[body] = 'stands on its tracks'
