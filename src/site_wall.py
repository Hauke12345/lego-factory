"""Building site: a placer robot (variants.py) builds a wall in running bond from bricks that a train brings.
Rail lane W crosses in front of the robot; the loco moves the brick wagon on by one nest per brick, so the next brick always stands on the
robot's working line (x -200). The robot takes it from above (a row of four studs at the tool against two on the wagon), backs up, sets it down
(eight studs and more below against four at the tool) and comes back. Studs in world: x = 10, z = 0 (mod 20).
build(t), t = 0 .. DUR.   usage: python3 site_wall.py [N [k0 k1]]   clash check over the scene"""
import numpy as np
import asm2, arms, rails, lcheck, variants
from asm2 import T, R, add, P, LBG, DBG, BLK, RED, YEL, ORG, BLU
from rails import SEG
XW = -200.0; ZR = -1300.0                           # working line of the tool, centre of the rail lane
rails.STRAIGHT['W'] = ((-1800.0, ZR), (1.0, 0.0), 10*SEG); rails.LANE_DEF['W'] = (ZR, 1.0); rails._PATHS.pop('W', None)
Y_NEST = -100.0                                     # brick undersides on the wagon (on its tiles)
# wall: courses of (centre z offset, part); two bricks wide = 40 LDU, 200 long
Z0 = -650.0                                         # wall centre
ODD = [(-80.0, '3001'), (0.0, '3001'), (80.0, '3001')]; EVEN = [(-100.0, '3003'), (-40.0, '3001'), (40.0, '3001'), (100.0, '3003')]
COL = {'3001': (RED, YEL, BLU), '3003': (ORG, LBG, ORG)}
def _plan():
    out = []
    for c in range(4):
        for i, (dz, pt) in enumerate(ODD if c % 2 == 0 else EVEN): out.append((Z0 + dz, -24.0*(c + 1), pt, COL[pt][(i + c) % 3]))
    return out
PLAN = _plan(); NB = len(PLAN)
CAP = 7; OFF = lambda i: (i % CAP - 3)*40.0          # nests 40 apart on a wagon
WP = 300 + 2*rails.ARM + 16
def wagon_x(i): return XW - OFF(i) + (i//CAP)*WP     # centre of the first wagon when brick i stands on the working line (+x = on)
UPY = -150.0                                        # tool underside while driving, over the wall and the wagon's bricks
def _lift(y): return min(UPY, y - 34.0)
def _keys():
    K = [(0.0, -1000.0, UPY, None)]
    for i, (z, y, pt, _) in enumerate(PLAN):
        up = _lift(y)
        K += [(1.1, ZR, UPY, None), (0.6, ZR, Y_NEST - 24.0, ('take', i)), (0.5, ZR, UPY, None),
              (1.3, z, up, None), (0.6, z, y, ('put', i)), (0.5, z, up, None)]
    return K + [(1.5, -420.0, UPY, None)]
KEYS = _keys(); DUR = sum(k[0] for k in KEYS); T_BR = 4.6
_e = variants._e
def tool_at(t):
    done = []; z, y = KEYS[0][1:3]
    for d, z1, y1, act in KEYS[1:]:
        if t >= d:
            t -= d; z, y = z1, y1
            if act: done.append(act)
        else: g = _e(t/d); return z + (z1 - z)*g, y + (y1 - y)*g, done
    return z, y, done
def train_x(t):
    """the train steps on while the robot is at the wall"""
    i = min(int(t//T_BR), NB - 1); f = t - i*T_BR; x = wagon_x(i)
    if i + 1 < NB and f > 2.4: x += (wagon_x(i + 1) - x)*_e((f - 2.4)/1.6)
    return x
def wagon(k, sx, done):
    b = f'Wwag{k}'; a = lambda n, p, c, M: add(f'W{k}_{n}', p, c, M, b)
    a('deck', '3027', LBG, T(sx, -92, ZR))
    # smooth deck with two studs under every nest
    st = {(round(OFF(i)) + dx, dz) for i in range(k*CAP, min(NB, (k + 1)*CAP)) for dx, dz in ((-10, -10), (10, 10))}
    for u in range(16):
        x = -150 + 20*u; v = 0; zs = [-50 + 20*j for j in range(6)]
        while v < 6:
            if (x, zs[v]) in st: a(f'p{u}_{v}', '3024', LBG, T(sx + x, -100, ZR + zs[v])); v += 1; continue
            n = 1
            while v + n < 6 and (x, zs[v + n]) not in st: n += 1
            n = min(n, 4) if n != 5 else 3; pt = {1: '3070b', 2: '3069b', 3: '63864', 4: '2431'}[n]
            a(f't{u}_{v}', pt, DBG, T(sx + x, -100, ZR + zs[v] + 10*(n - 1)) @ R('y', 90)); v += n
    for i in range(k*CAP, min(NB, (k + 1)*CAP)):
        if ('take', i) not in done: a(f'b{i}', PLAN[i][2], PLAN[i][3], T(sx + OFF(i), Y_NEST - 24, ZR) @ R('y', 90))
def build(t):
    P.clear(); rails.TAKEN.clear(); lcheck.RESTING.update({'robot': 'stands on its tracks'})
    z, y, done = tool_at(t)
    rails.track('W'); rails.tiles('W', rails.TAKEN)
    cells = rails.baseplates('W') | {(xx, zz) for xx in (-320, 320) for zz in (330 - 640*k for k in range(4))}
    for cx, cz in sorted(cells): add(f'bp{cx:.0f}_{cz:.0f}', '3811', 74 if cz > -1000 and cx < 0 else LBG, T(cx, 0, cz))
    zr = 0.0; ph = 0.0
    for _ in range(3):
        a = arms.angle_for(y - variants.ground(ph)); zr = z + arms.REACH['place'] - arms.wrist(a)[1]; ph = -zr
    variants.robot('placer', T(0, variants.ground(ph), zr), a, ph)
    for i, (zb, yb, pt, c) in enumerate(PLAN):
        if ('put', i) in done: add(f'wb{i}', pt, c, T(XW, yb, zb) @ R('y', 90), 'frame')
        elif ('take', i) in done: add(f'wb{i}', pt, c, T(XW, y, z) @ R('y', 90), 'robot')
    x0 = train_x(t); s = lambda x: x + 1800.0
    for k in range((NB + CAP - 1)//CAP):
        rails.cart('W', s(x0 - k*WP), lambda sx, k=k: wagon(k, sx, done), 0.0, f'Wwag{k}', f'Ww{k}')
        if k:
            front = (rails.cart_frame('W', s(x0 - k*WP)) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud('W', s(x0 - (k - 1)*WP))
            d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
            rails.coupler_at(front, d, f'Wc{k}f', f'Wwag{k}'); rails.coupler_at(rear, -d, f'Wc{k}r', f'Wwag{k - 1}')
    rails.loco_at('W', s(x0 - k*WP), 'Wloco', 'Wloco', f'Ww{k}', f'Wwag{k}')
    return P
if __name__ == '__main__':
    import sys
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 40; k0, k1 = (int(x) for x in sys.argv[2:4]) if len(sys.argv) > 3 else (0, N)
    for i in range(k0, k1):
        t = DUR*(i + .5)/N; r = lcheck.run([p for p in build(t) if p['part'] not in ('53401',)], verbose=False)
        print(f'{t:.2f} n {len(P)}', 'C', [c[:3] for c in r['clashes']][:5], 'B', r['bad_fits'][:4], 'U', [u for u in r['unconnected'] if 'frame' not in u and '(3811)' not in u and '87079' not in u][:3], flush=True)
