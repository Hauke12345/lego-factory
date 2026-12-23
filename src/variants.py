"""The robot family on the common chassis, and two small working scenes that prove the parallel-link arms (arms.py) can do their job.
All robots share hub, track units, motor kit and sensor kit; only the tool differs: builder (grip), tug (hook), placer, lifter
(no counterweight; the lifter's load is limited to 11 g instead).
  build('placer', t) : picks bricks one by one and lays a small wall on the baseplate          (0 .. DUR['placer'] s)
  build('lifter', t) : lifts a crate off the ground, drives on, sets it on a table             (0 .. DUR['lifter'] s)
The robot drives along -z; while the arm swings the tracks correct the reach, so the tool goes straight up and down over a joint.
usage: python3 variants.py placer|lifter [N]   clash check over the scene"""
import numpy as np
import asm2, worker2, periph, shoulder, arms, lcheck
from asm2 import T, R, add, P, LBG, DBG, BLK, RED, YEL, ORG, BLU
KINDS = {'builder': 'grip', 'tug': 'hook', 'placer': 'place', 'lifter': 'fork'}
WEIGHT = set()                                      # no counterweight: the line cannot fit one. The lifter keeps 8 mm of tipping margin with a load of 11 g (the crate), its limit (sim/balance.py)
_e = lambda x: 0.5 - 0.5*np.cos(np.pi*np.clip(x, 0, 1))
def robot(kind, M, a=0.0, phase=0.0, body='robot', tag='rob'):
    worker2.build(M0=M, tag=tag, body=body, P=P, modules={'core', 'trackL', 'trackR'}, track_phase=phase)
    n0 = len(P)
    for s, k in (('A', 'motor'), ('B', 'sensor')): periph.kit(s, k, M @ periph.M0REF_INV, body)
    shoulder.tool(M, 0.0, KINDS[kind], body=body, a=a)
    if kind in WEIGHT: add('ut_weight', '73090b', BLK, M @ T(0, -71, 30) @ asm2.col3((1, 0, 0), (0, 0, 1), (0, -1, 0)), body)       # counterweight, studs in the hub's back
    for p in P[n0:]: p['name'] = tag + '_' + p['name'] if tag != 'rob' else p['name']
_LOW = {}
def ground(phase):
    """robot y so that the tracks stand on the studs (y -4)"""
    k = round(phase, 2)
    if k not in _LOW: _LOW[k] = shoulder.lowest(phase)
    return -4.0 - _LOW[k]

# ---- a scene = key points of the tool: (duration, tool z, tool underside y, action at the end)
XR = 0.0                                            # robot centre line; placer's grip then stands over studs x -210, -190
WALL = [(-600.0, -24.0), (-520.0, -24.0), (-560.0, -48.0)]                              # brick centre z, top y
PILE = [(-120.0, -24.0), (-220.0, -24.0), (-320.0, -24.0)]
UPY = -110.0
def _placer_keys():
    K = [(0.0, PILE[-1][0] + 60, UPY, None)]
    for i, (w, p) in enumerate(zip(WALL, PILE[::-1])):
        K += [(1.4 if i else 0.6, p[0], UPY, None), (0.8, p[0], p[1], ('take', i)), (0.7, p[0], UPY, None),
              (1.4, w[0], UPY, None), (0.8, w[0], w[1], ('put', i)), (0.7, w[0], UPY, None)]
    return K + [(1.0, WALL[0][0] + 200, UPY, None)]
TABLE = (-640.0, -136.0)                            # table centre z, top y
CR0 = (-240.0, -8.0)                                # the crate stands on tiles at first
def _lifter_keys():
    z0, z1 = CR0[0], TABLE[0]; g = 52.0; y0 = CR0[1] - 5.0
    return [(0.0, z0 + 170, y0, None), (1.6, z0 + g, y0, None), (0.15, z0 + g, y0 - .5, ('take', 0)), (1.6, z0 + g, -200.0, None), (2.2, z1 + g, -200.0, None),
            (0.9, z1 + g, TABLE[1] - 5.5, ('put', 0)), (0.15, z1 + g, TABLE[1] - 5.0, None), (1.6, z1 + 190, TABLE[1] - 5.0, None), (1.0, z1 + 190, -120.0, None)]
KEYS = {'placer': _placer_keys(), 'lifter': _lifter_keys()}
DUR = {k: sum(q[0] for q in v) for k, v in KEYS.items()}
END = {'placer': 'place', 'lifter': 'fork'}
def tool_at(kind, t):
    """tool (z, underside y) and the actions done"""
    K = KEYS[kind]; done = []; z, y = K[0][1:3]
    for d, z1, y1, act in K[1:]:
        if t >= d:
            t -= d; z, y = z1, y1
            if act: done.append(act)
        else: g = _e(t/d); return z + (z1 - z)*g, y + (y1 - y)*g, done
    return z, y, done
def crate(z, y, body):
    """six studs wide, four deep; two runners leave room for the fork; y = underside of the runners"""
    x = -220.0
    for s in (-1, 1): add(f'crt_run{s}', '3010', BLU, T(x + 50*s, y - 24, z) @ R('y', 90), body)
    add('crt_floor', '3032', DBG, T(x, y - 32, z), body)
    for s in (-1, 1):
        add(f'crt_w{s}', '3666', YEL, T(x, y - 40, z + 30*s), body)
        add(f'crt_e{s}', '3023', YEL, T(x + 50*s, y - 40, z) @ R('y', 90), body)
XL = 10.0                                           # lifter's centre line: the crate's studs line up
def build(kind, t):
    P.clear(); lcheck.RESTING.update({'load': 'on the tool', 'robot': 'stands on its tracks'})
    z, y, done = tool_at(kind, t); x0 = XR if kind == 'placer' else XL
    for zz in ((320, -320, -960) if kind == 'placer' else (320, -320, -960)):
        for xx in (-320, 320): add(f'bp{xx}_{zz}', '3811', 74 if xx < 0 else LBG, T(xx, 0, zz))
    zr = 0.0; ph = 0.0
    for _ in range(3):                              # the arm angle fixes the reach, the reach the robot's place, its place the track phase
        a = arms.angle_for(y - ground(ph), END[kind]); zr = z + (arms.REACH['place'] if kind == 'placer' else 0.0) - arms.wrist(a)[1]; ph = -zr
    M = T(x0, ground(ph), zr); robot(kind, M, a, ph)
    if kind == 'placer':
        for i in range(3):
            zb, yb = PILE[::-1][i]
            if ('put', i) in done: (zb, yb), bd = WALL[i], 'frame'
            elif ('take', i) in done: zb, yb, bd = z, y, 'robot'
            else: bd = 'frame'
            add(f'wb{i}', '3001', (RED, YEL, BLU)[i], T(-200, yb, zb) @ R('y', 90), bd)
    else:
        for xx in (-60, 60):
            for k in range(5): add(f'tb{xx}_{k}', '3001', DBG if k % 2 else LBG, T(-220 + xx*(4/3), -24*(k + 1), TABLE[0]) @ R('y', 90))
        add('tbtop', '3036', LBG, T(-220, -128, TABLE[0]) @ R('y', 0)); 
        for xx in (-60, -20, 20, 60):
            add(f'tbt{xx}', '87079', DBG, T(-220 + xx, -136, TABLE[0]) @ R('y', 90))
        for xx in (-50, 50): add(f'gt{xx}', '2431', DBG, T(-220 + xx, -8, CR0[0]) @ R('y', 90))       # one stud wide: the track passes just beside it
        if ('put', 0) in done: crate(TABLE[0], TABLE[1], 'load')
        elif ('take', 0) in done: crate(z - 52.0, y + 5.5, 'load')
        else: crate(*CR0, 'load')
    return P
if __name__ == '__main__':
    import sys
    kind = sys.argv[1]; N = int(sys.argv[2]) if len(sys.argv) > 2 else 40
    for i in range(N):
        t = DUR[kind]*(i + .5)/N; r = lcheck.run(build(kind, t), verbose=False)
        print(f'{kind} {t:.2f} n {len(P)}', 'C', [c[:3] for c in r['clashes']][:4], 'B', r['bad_fits'][:3], 'U', [u for u in r['unconnected'] if 'frame' not in u and 'bp' not in u][:3], flush=True)
