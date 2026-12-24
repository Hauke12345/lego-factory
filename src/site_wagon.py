"""The loop closes: a placer robot builds the brick wall of a supply wagon of the track-unit line (tunit.supply_vbeam: 1x16 Technic bricks), the
line that builds robots. Two rail lanes cross in front of the robot: on W (near) a train brings the bricks, two to a wagon, standing free between
low fences; on V (far) stands the new wagon under a ram, the same machine as the kit press (kitst.py).
  take  : the robot drives its two pegs into two holes of a brick and lifts it: nothing has to be pulled off a stud
  place : it sets the brick on the studs, where it only rests (4 LDU high), and backs out of the holes
  press : the ram pushes the brick home. Its foot meets the studs with the tubes, not between them, so nothing sticks to it when it goes up
Why not simply press with the arm: seating the 16 studs of one brick takes 16 .. 48 N, the arm has 0.4 N (sim/grip.py), the ram about 100 N.
build(t), t = 0 .. DUR.   usage: python3 site_wagon.py [N [k0 k1]]   clash check over the scene"""
import numpy as np
import asm2, arms, rails, lcheck, variants, tunit, kitst, periph
from asm2 import T, R, add, P, LBG, DBG, RED, YEL, ORG
from rails import SEG
from variants import _e
X0 = 10.0; XB = X0 + arms.XG                        # robot's centre line; middle of the pegs = middle of every brick
ZV = -1300.0; ZWALL = ZV + 50.0; ZW = ZWALL + 140.0 # lane of the new wagon, its wall, lane of the brick train
LX = -2100.0
rails.STRAIGHT['W'] = ((LX, ZW), (1.0, 0.0), 11*SEG); rails.LANE_DEF['W'] = (ZW, 1.0)
rails.STRAIGHT['V'] = ((LX, ZV), (1.0, 0.0), 11*SEG); rails.LANE_DEF['V'] = (260.0, 1.0)
for _l in 'WV': rails._PATHS.pop(_l, None)
rails.DRIVE_SIDE['V'] = -1
def _wall():
    """the wall's bricks in the wagon's own frame, bottom first"""
    n0 = len(P); tunit.wall_holes(0.0, 'nw', [(40, -250.0)], 'nwag', zs=(310,)); out = [dict(p) for p in P[n0:]]; del P[n0:]; return out
WALL = _wall(); NB = len(WALL); XV = XB + 20.0      # wagon centre: its wall is centred 20 beside it
Y_NEST = -100.0; ROW = (30.0, -30.0); WP = 300 + 2*rails.ARM + 16; NW = (NB + 1)//2
LOOSE = 4.0; UPY = -176.0; OUT = 36.0               # brick on the stud tops; brick top while driving; the pegs are out of the holes this far back
yb = lambda i: WALL[i]['M'][1, 3]                   # top of brick i in the finished wall
def _keys():
    K = [(0.0, ZW + 260.0, UPY, None)]; ev = []; t = 0.0
    def go(d, z, y, act=None):
        nonlocal t; t += d; K.append((d, z, y, act)); return t
    for i in range(NB):
        zn = ZW + ROW[i % 2]; yn = Y_NEST - 24.0; up = min(UPY, yb(i) - 44.0)
        go(1.0 if i else 0.6, zn + 60, yn - 40, None); go(0.4, zn + 48, yn); go(0.5, zn, yn, ('take', i)); go(0.5, zn, UPY)
        go(1.1, ZWALL, up); go(0.5, ZWALL, yb(i) - LOOSE, ('put', i)); t1 = go(0.5, ZWALL + OUT, yb(i) - LOOSE); go(0.5, ZWALL + 60, min(UPY, yb(i) - 44))
        ev.append(t1 + 0.1)
    go(1.2, ZW + 260.0, UPY)
    return K, ev
KEYS, PRESS = _keys(); T_DN, T_UP = 0.8, 0.7        # PRESS[i]: the ram starts down on brick i
T_OUT = PRESS[-1] + T_DN + T_UP; DUR = T_OUT + 2.5
def tool_at(t):
    done = []; z, y = KEYS[0][1:3]
    for d, z1, y1, act in KEYS[1:]:
        if t >= d:
            t -= d; z, y = z1, y1
            if act: done.append(act)
        else: g = _e(t/d); return z + (z1 - z)*g, y + (y1 - y)*g, done
    return z, y, done
def train_x(t):
    """centre of the first brick wagon; the train moves on by one wagon while the robot places the second brick of a wagon"""
    x = XB
    for k in range(1, NW): x += WP*_e((t - (PRESS[2*k - 1] - 1.4))/1.6)
    return x
# ram: travel r (down +). The foot is five bricks and plates long; its underside is at hp + FOOT
FOOT = 104.0; Y_HP = periph.Y_TRAY - 48.0; R_UP = -24.0
def r_press(i): return yb(i) - 4.0 - FOOT - Y_HP
def ram_r(t):
    r = R_UP
    for i, t0 in enumerate(PRESS):
        if t0 <= t < t0 + T_DN + T_UP:
            g = _e((t - t0)/T_DN) if t < t0 + T_DN else 1 - _e((t - t0 - T_DN)/T_UP); r = R_UP + (r_press(i) - R_UP)*g
    return r
def dropped(i, r, t):
    """height of brick i above its seat: it rests on the studs until the ram's foot reaches it"""
    if t >= PRESS[i] + T_DN: return 0.0
    return float(np.clip((yb(i) - 4.0) - (r + FOOT + Y_HP), 0, LOOSE)) if t >= PRESS[i] else LOOSE
def press(r):
    xg, zg = 140.0, 140.0; n0 = len(P); a = lambda n, p, c, M, b='frame': add('wp_' + n, p, c, M, b)
    kitst.tower(a, xg, zg); kitst.ram(a, xg, zg, r); kitst.drive(a, xg, zg, r)
    P[n0:] = [p for p in P[n0:] if not p['name'].startswith(('wp_rm_ft', 'wp_rm_cp', 'wp_rm_hc', 'wp_sp'))]      # own foot; no stripper posts, nothing sticks to it
    y = Y_HP + r
    for k in range(3): y += 24; a(f'fo{k}', '3001', DBG if k % 2 else LBG, T(xg, y - 24, zg), 'qram')
    a('fop', '3020', DBG, T(xg, y, zg), 'qram'); a('fob', '3007', RED, T(xg, y + 8, zg), 'qram')
    G = T(XB - xg, 0, ZWALL - zg)
    for p in P[n0:]: p['M'] = G @ p['M']
    for b, why in (('qram', 'slides on its two guide axles'), ('qpin', 'turns in the beams'), ('qdrv', 'on the hub output'), ('qmid', 'turns in its columns')): lcheck.RESTING[b] = why
def brick_wagon(sx, k, done):
    b = f'Wwag{k}'; a = lambda n, p, c, x, y, z: add(f'W{k}_{n}', p, c, T(sx + x, y, ZW + z), b); a('deck', '3027', LBG, 0, -92, 0)
    for z in (-50, -10, 10, 50):                    # low fences, open where the pegs and the upright beam come in
        for j in range(2): a(f'fl{z}_{j}', '3623', YEL if j else DBG, -130, -100 - 8*j, z); a(f'fr{z}_{j}', '3666', YEL if j else DBG, 100, -100 - 8*j, z)
        a(f'ft{z}', '2431', DBG, -60, -100, z); a(f'fu{z}', '63864', DBG, 10, -100, z)
    for z in ROW:
        for x in (-120, -40, 40, 120): a(f't{z}_{x}', '2431', DBG, x, -100, z)
    for i in (2*k, 2*k + 1):
        if i < NB and ('take', i) not in done: add(f'W{k}_b{i}', WALL[i]['part'], WALL[i]['col'], T(sx, Y_NEST - 24, ZW + ROW[i % 2]), f'wbr{i}'); lcheck.RESTING[f'wbr{i}'] = 'stands free between the fences'
def build(t):
    P.clear(); rails.TAKEN.clear(); lcheck.RESTING.update({'robot': 'stands on its tracks', 'nwag': 'stands on its rails', 'held': 'hangs on the pegs'})
    z, y, done = tool_at(t); cells = set(); r = ram_r(t)
    rails.TAKEN.update((80.0*k, ZW + 100.0) for k in range(-40, 40))                         # the robot's tracks come up to the sleepers
    for l in 'WV': rails.track(l); rails.tiles(l, rails.TAKEN); cells |= rails.baseplates(l)
    cells |= {(xx, zz) for xx in (-320, 320) for zz in (-310, -950, 330)} | {(xx, -1590) for xx in (-320, 320)}
    for cx, cz in sorted(cells): add(f'bp{cx:.0f}_{cz:.0f}', '3811', 74 if cz > -700 else LBG, T(cx, 0, cz))
    zr = 0.0; ph = 0.0
    for _ in range(3):
        a = arms.angle_for(y + 24 - variants.ground(ph)); zr = z + arms.REACH['place'] - arms.wrist(a)[1]; ph = -zr
    variants.robot('placer', T(X0, variants.ground(ph), zr), a, ph)
    press(r)
    def bld(sx0):
        tunit.supply_base(sx0, 'nw', 'nwag')
        for i, p in enumerate(WALL):
            if ('put', i) in done:
                h = dropped(i, r, t); P.append(dict(p, M=T(sx0, -h, 0) @ p['M'], body='nwag' if h == 0 else f'loose{i}')); lcheck.RESTING[f'loose{i}'] = 'rests on the studs until the ram comes'
    xv = XV + 900.0*_e((t - T_OUT)/2.5); rails.cart('V', xv - LX, bld, 0.0, 'nwag', 'nw'); rails.loco_at('V', xv - LX, 'Vloco', 'Vloco', 'nw', 'nwag')
    for i, p in enumerate(WALL):
        if ('take', i) in done and ('put', i) not in done: add('held', p['part'], p['col'], T(XB, y, z), 'held')
    s = lambda k: train_x(t) - k*WP - LX
    for k in range(NW):
        rails.cart('W', s(k), lambda sx, k=k: brick_wagon(sx, k, done), 0.0, f'Wwag{k}', f'Ww{k}')
        if k:
            front = (rails.cart_frame('W', s(k)) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud('W', s(k - 1))
            d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
            rails.coupler_at(front, d, f'Wc{k}f', f'Wwag{k}'); rails.coupler_at(rear, -d, f'Wc{k}r', f'Wwag{k - 1}')
    rails.loco_at('W', s(NW - 1), 'Wloco', 'Wloco', f'Ww{NW - 1}', f'Wwag{NW - 1}')
    return P
def report(t):
    r = lcheck.run([p for p in build(t) if p['part'] not in ('53401',)], verbose=False)
    print(f'{t:.2f} n {len(P)}', 'C', [c[:3] for c in r['clashes']][:6], 'B', r['bad_fits'][:4], 'U', [u for u in r['unconnected'] if 'frame' not in u and '(3811)' not in u and '87079' not in u][:3], flush=True)
if __name__ == '__main__':
    import sys
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 40; k0, k1 = (int(x) for x in sys.argv[2:4]) if len(sys.argv) > 3 else (0, N)
    print(NB, 'bricks', DUR, 's')
    for i in range(k0, k1): report(DUR*(i + .5)/N)
