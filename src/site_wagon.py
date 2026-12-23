"""The loop closes: a placer robot builds the brick wall of a supply wagon of the track-unit line (tunit.supply_vbeam: 1x16 bricks, on top a
Technic brick with the bearing holes), the line that builds robots. Like site_wall.py: a train on the crossing lane W brings the bricks, one
nest per step on the robot's working line; the new wagon stands on its own rails (lane V) beside the robot.
build(t), t = 0 .. DUR.   usage: python3 site_wagon.py [N]   clash check over the scene"""
import numpy as np
import asm2, arms, rails, lcheck, variants, tunit
from asm2 import T, R, add, P, LBG, DBG, RED, YEL
from rails import SEG
from variants import _e
XW = -210.0; ZR = -1300.0                           # brick row under the clutch, centre of the crossing lane
ZV = -390.0                                         # centre of the new wagon on lane V
rails.STRAIGHT['W'] = ((-1810.0, ZR), (1.0, 0.0), 10*SEG); rails.LANE_DEF['W'] = (ZR, 1.0)
rails.STRAIGHT['V'] = ((XW - 50.0, 260.0), (0.0, -1.0), 4*SEG); rails.LANE_DEF['V'] = (260.0, 1.0)
for _l in 'WV': rails._PATHS.pop(_l, None)
def _wall():
    """the wall's bricks in the wagon's own frame, bottom first"""
    n0 = len(P); tunit.wall_holes(0.0, 'nw', [(40, -250.0)], 'nwag', zs=(310,)); out = [dict(p) for p in P[n0:]]; del P[n0:]; return out
WALL = _wall(); NB = len(WALL); Y_NEST = -100.0
OFF = lambda i: (i - 3)*40.0
def wagon_x(i): return XW - OFF(i)
UPY = -170.0
def _w(i):
    p = WALL[i]['M'][:3, 3]; return ZV - p[0], p[1]                                         # world z of the brick's centre (lane V heads along -z), top y
def _keys():
    K = [(0.0, -1000.0, UPY, None)]
    for i in range(NB):
        z, y = _w(i); up = min(UPY, y - 40.0)
        K += [(1.2, ZR, UPY, None), (0.6, ZR, Y_NEST - 24.0, ('take', i)), (0.5, ZR, UPY, None), (1.4, z, up, None), (0.6, z, y, ('put', i)), (0.5, z, up, None)]
    return K + [(1.2, -560.0, UPY - 60, None)]
KEYS = _keys(); DUR = sum(k[0] for k in KEYS); T_BR = 4.8
def tool_at(t):
    done = []; z, y = KEYS[0][1:3]
    for d, z1, y1, act in KEYS[1:]:
        if t >= d:
            t -= d; z, y = z1, y1
            if act: done.append(act)
        else: g = _e(t/d); return z + (z1 - z)*g, y + (y1 - y)*g, done
    return z, y, done
def train_x(t):
    i = min(int(t//T_BR), NB - 1); f = t - i*T_BR; x = wagon_x(i)
    if i + 1 < NB and f > 2.5: x += (wagon_x(i + 1) - x)*_e((f - 2.5)/1.6)
    return x
def brick_wagon(sx, done):
    a = lambda n, p, c, M: add(f'W0_{n}', p, c, M, 'Wwag0'); a('deck', '3027', LBG, T(sx, -92, ZR))
    pads = {(round(OFF(i)) + dx, dz) for i in range(NB) for dx, dz in ((-10, -50), (-10, 50))}
    for u in range(16):
        x = -150 + 20*u; hit = (x, -50) in pads
        if hit:
            for z in (-50, 50): a(f'p{u}_{z}', '3024', RED, T(sx + x, -100, ZR + z))
            a(f't{u}', '2431', DBG, T(sx + x, -100, ZR) @ R('y', 90))
        else: a(f't{u}', '6636', DBG, T(sx + x, -100, ZR) @ R('y', 90))
    for i in range(NB):
        if ('take', i) not in done: a(f'b{i}', WALL[i]['part'], WALL[i]['col'], T(sx + OFF(i) - 10, Y_NEST - 24, ZR) @ R('y', 90))
def build(t):
    P.clear(); rails.TAKEN.clear(); lcheck.RESTING.update({'robot': 'stands on its tracks', 'nwag': 'stands on its rails'})
    z, y, done = tool_at(t); cells = set()
    zs = [-10.0 - 40*k for k in range(-9, 28)]
    rails.TAKEN.update((-160.0, z) for z in zs)                                              # the robot's left track runs close by: one-stud tiles at the edge of lane V
    for z in zs[::2]:
        if 260 > z > -1010: add(f'tedge{z:.0f}', '2431', DBG, T(-190, -8, z + 20 - 40) @ R('y', 90))
    for l in 'WV': rails.track(l); rails.tiles(l, rails.TAKEN); cells |= rails.baseplates(l)
    cells |= {(xx, zz) for xx in (-320, 320) for zz in (330 - 640*k for k in range(4))}
    for cx, cz in sorted(cells): add(f'bp{cx:.0f}_{cz:.0f}', '3811', LBG if cz < -900 or cx > 0 else 74, T(cx, 0, cz))
    zr = 0.0; ph = 0.0
    for _ in range(3):
        a = arms.angle_for(y - variants.ground(ph)); zr = z + arms.REACH['place'] - arms.wrist(a)[1]; ph = -zr
    variants.robot('placer', T(0, variants.ground(ph), zr), a, ph)
    def bld(sx0):
        tunit.supply_base(sx0, 'nw', 'nwag')
        for i, p in enumerate(WALL):
            if ('put', i) in done: P.append(dict(p, M=T(sx0, 0, 0) @ p['M']))
    rails.cart('V', 260.0 - ZV, bld, 0.0, 'nwag', 'nw')
    for i, p in enumerate(WALL):
        if ('take', i) in done and ('put', i) not in done: add('held', p['part'], p['col'], T(XW, y, z) @ R('y', 90), 'robot')
    s = train_x(t) + 1810.0 + 10.0; rails.cart('W', s, lambda sx: brick_wagon(sx, done), 0.0, 'Wwag0', 'Ww0')
    rails.loco_at('W', s, 'Wloco', 'Wloco', 'Ww0', 'Wwag0')
    return P
if __name__ == '__main__':
    import sys
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 40
    print(NB, 'bricks', DUR, 's')
    for i in range(N):
        t = DUR*(i + .5)/N; r = lcheck.run([p for p in build(t) if p['part'] not in ('53401',)], verbose=False)
        print(f'{t:.2f} n {len(P)}', 'C', [c[:3] for c in r['clashes']][:5], 'B', r['bad_fits'][:4], 'U', [u for u in r['unconnected'] if 'frame' not in u and '(3811)' not in u and '87079' not in u][:3], flush=True)
