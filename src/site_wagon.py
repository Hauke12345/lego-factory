"""The loop closes: a lifter robot builds the brick wall of a supply wagon of the track-unit line (tunit.supply_vbeam: 1x16 Technic bricks), the
line that builds robots. Two rail lanes cross in front of the robot: on W (near) a train brings the bricks, two to a wagon, lying across two raised
supports; on V (far) stands the new wagon in a brick press: a guide slot, and the ram of the kit press (kitst.py) above it.
No step asks the robot for more than a few millimetres (sim/drop_sim.py checks it with random errors):
  take  : the fork goes between the supports, under the brick, and lifts it
  bring : it carries the brick over the front lip of the slot, against the back guide, and lowers it behind the lip
  drop  : the robot backs out; the lip holds the brick back, the fork slides out from under it and the brick falls down the slot onto the wall
  press : the ram comes down with a cap: slanted lips on all sides push the brick into place, then the pads press it home. The pads stand half a
          stud off, so nothing sticks to them on the way up.
The arm could not press: seating the 16 studs of a brick takes 16 .. 48 N, it has less than 1 N (sim/grip.py), the ram about 100 N.
build(t), t = 0 .. DUR.   usage: python3 site_wagon.py [N [k0 k1]]   clash check over the scene"""
import numpy as np
import gate, asm2, arms, rails, lcheck, variants, tunit, kitst, periph
from asm2 import T, R, add, P, LBG, DBG, RED, YEL, ORG
from rails import SEG
from variants import _e
X0 = 0.0; XB = X0 - 220.0                           # robot's centre line; middle of the fork = middle of every brick
ZV = -1300.0; ZWALL = ZV + 50.0; ZW = ZWALL + 170.0 # lane of the new wagon, its wall, lane of the brick train
LX = -3380.0; XG = -1500.0                          # start of both lanes; gate Y: new wagons and bricks come in there, finished wagons leave
rails.STRAIGHT['W'] = ((LX, ZW), (1.0, 0.0), 15*SEG); rails.LANE_DEF['W'] = (ZW, 1.0)
rails.STRAIGHT['V'] = ((LX, ZV), (1.0, 0.0), 15*SEG); rails.LANE_DEF['V'] = (260.0, 1.0)
for _l in 'WV': rails._PATHS.pop(_l, None)
rails.DRIVE_SIDE['V'] = -1
def _wall():
    """the wall's bricks in the wagon's own frame, bottom first"""
    n0 = len(P); tunit.wall_holes(0.0, 'nw', [(40, -250.0)], 'nwag', zs=(310,)); out = [dict(p) for p in P[n0:]]; del P[n0:]; return out
WALL = _wall(); NB = len(WALL); XV = XB + 20.0      # wagon centre: its wall is centred 20 beside it
Y_NEST = -132.0; ROW = (30.0, -30.0); WP = 300 + 2*rails.ARM + 16; NW = (NB + 1)//2
LOOSE = 4.0                                         # a brick on the stud tops
TIP = 38.0; TINE = 18.0; BACK = 62.0; OVER = 8.0                             # the fork's tips are this far beyond the brick's middle; height of the fork; the robot drives OVER too far on purpose: the back guide stops and squares the brick
Y_LIP = -284.0; Y_OVER = -291.0                     # top of the front lip; underside of the brick on its way over it
yb = lambda i: WALL[i]['M'][1, 3]                   # top of brick i in the finished wall
y_in = lambda i: yb(i) - LOOSE                      # the fork lowers the brick until its own underside is 6 above the studs of the course below
def _keys():
    K = [(0.0, ZW + 300.0, -200.0, None)]; ev = []; fall = []; t = 0.0
    def go(d, z, y, act=None):
        nonlocal t; t += d; K.append((d, z, y, act)); return t
    for i in range(NB):
        zn = ZW + ROW[i % 2]
        go(0.9 if i else 0.6, zn + 110, Y_OVER); go(0.5, zn + 110, Y_NEST + 9); go(0.6, zn, Y_NEST + 9); go(0.12, zn, Y_NEST, ('take', i)); go(0.6, zn, Y_OVER)
        go(1.1, ZWALL - OVER, Y_OVER); t0 = go(0.35 + (y_in(i) - Y_OVER)/300, ZWALL - OVER, y_in(i), ('put', i)); go(0.6, ZWALL - OVER + BACK, y_in(i)); t1 = go(0.3 + (y_in(i) - Y_OVER)/400, ZWALL - OVER + BACK, Y_OVER)
        fall.append(t0 + 0.6*_inv((TIP + OVER + 11)/BACK)); ev.append(t1 + 0.35)
    go(1.2, ZW + 300.0, -200.0)
    return K, ev, fall
def _inv(g):
    u = np.linspace(0, 1, 2001); return float(np.interp(g, [_e(x) for x in u], u))
KEYS, PRESS, FALL = _keys(); T_DN, T_UP = 0.8, 0.7  # PRESS[i]: the ram starts down on brick i; FALL[i]: the fork is out from under it
T_OUT = PRESS[-1] + T_DN + T_UP; T_SWAP = T_OUT + 3.4; DUR = T_OUT + 6.8            # the finished wagon is out of sight at T_SWAP, then the next one comes in
T_BR = PRESS[-1] - 0.4                              # the empty brick train leaves
def hidden(x, z, m=0.0): return x < XG - m
def tool_at(t):
    """(z of the brick's middle on the fork, height of the fork's top, what has been done)"""
    done = []; z, y = KEYS[0][1:3]
    for d, z1, y1, act in KEYS[1:]:
        if t >= d:
            t -= d; z, y = z1, y1
            if act: done.append(act)
        else: g = _e(t/d); return z + (z1 - z)*g, y + (y1 - y)*g, done
    return z, y, done
def train_x(t):
    """centre of the first brick wagon; the train moves on by one wagon while the robot is busy at the press"""
    x = XB
    for k in range(1, NW): x += WP*_e((t - (PRESS[2*k - 1] - 0.4))/1.4)
    return x + (XG - 200.0 - x)*_e((t - T_BR)/3.2) + (XB - XG + 200.0)*_e((t - T_BR - 3.6)/2.7)
# ram: travel r (down +). FOOT: from the head plate's underside to the pads. The tower stands on an extra layer of plates (LIFT_)
FOOT = 96.0; LIFT_ = 8.0; Y_HP = periph.Y_TRAY - 48.0 - LIFT_; R_UP = -32.0
def r_press(i): return yb(i) - 4.0 - FOOT - Y_HP
def ram_r(t):
    r = R_UP
    for i, t0 in enumerate(PRESS):
        if t0 <= t < t0 + T_DN + T_UP:
            g = _e((t - t0)/T_DN) if t < t0 + T_DN else 1 - _e((t - t0 - T_DN)/T_UP); r = R_UP + (r_press(i) - R_UP)*g
    return r
def brick_y(i, r, t):
    """top of brick i once it is off the fork: lies on the lowered fork, falls, rests on the studs, is pressed"""
    y1 = yb(i) - LOOSE
    if t < FALL[i]: return y_in(i) - 24.0
    y = min(y_in(i) - 24.0 + 0.5*24525.0*(t - FALL[i])**2, y1)                  # 9.81 m/s2 in LDU
    if t >= PRESS[i] + T_DN: return yb(i)
    return min(max(y, r + FOOT + Y_HP + 4.0), yb(i)) if t >= PRESS[i] else y
def cap(q, y, x, z):
    """centring cap under the head: y = underside of the head plate. Pads on the studs, slanted lips around the brick (x: its middle, z: its row)"""
    Qz = R('y', 90)
    q('cb', '3001', LBG, T(x, y, z))
    for k in range(4): q(f'cj{k}', '3794b', DBG, T(x - 30 + 20*k, y + 24, z + (10 if k % 2 else -10)) @ Qz)               # half a stud over: the brick below is one stud wide
    for s in (-1, 1): q(f'ct{s}', '4477', DBG, T(x + 100*s, y + 32, z))                                                # two 1x10 plates over the seams
    q('cl', '2465', RED, T(x, y + 40, z)); y += 64
    for s in (-1, 1): q(f'cle{s}', '3004', RED, T(x + 180*s, y - 24, z))
    q('cm', '3009', RED, T(x, y, z))
    for s in (-1, 1):
        q(f'cx{s}', '3622', RED, T(x + 70*s, y, z) @ Qz); q(f'ce{s}', '3009', RED, T(x + 140*s, y, z))
        for w in (-1, 1): q(f'lz{s}{w}p', '3023', YEL, T(x + 70*s, y + 24, z + 30*w) @ Qz); q(f'lz{s}{w}', '3665', YEL, T(x + 70*s, y + 32, z + 40*w) @ R('y', LIPZ[w]))
        q(f'lx{s}p', '3023', YEL, T(x + 180*s, y + 24, z)); q(f'lx{s}', '3665', YEL, T(x + 170*s + LX_*s, y + 32, z) @ R('y', LIPX[s]))
    for s in (-120, -60, 0, 60, 120)[1:4]: q(f'pad{s}', '3794b', BLK_, T(x + s + 10, y + 24, z))                       # half a stud off
BLK_ = 0; LIPZ = {-1: 180, 1: 0}; LIPX = {-1: -90, 1: 90}; LX_ = 20.0
def press(r):
    xg, zg = 140.0, 140.0; n0 = len(P); a = lambda n, p, c, M, b='frame': add('wp_' + n, p, c, M, b)
    kitst.tower(a, xg, zg); kitst.ram(a, xg, zg, r); kitst.drive(a, xg, zg, r)
    P[n0:] = [p for p in P[n0:] if not p['name'].startswith(('wp_rm_ft', 'wp_rm_cp', 'wp_rm_hc', 'wp_rm_hp', 'wp_sp', 'wp_rm_gd'))]
    for x in (80.0, 200.0): a(f'rm_gd{x:.0f}', '50450', 0, T(x, periph.Y_TRAY + r - 366, zg) @ kitst.AXV, 'qram')      # 32L guide axles: longer stroke than at the kit press
    a('rm_hp', '3020', DBG, T(xg, Y_HP + LIFT_ - 8 + r, zg), 'qram')                                                    # slimmer than at the kit press: the arm passes close by
    cap(lambda n, p, c, M: a('cap_' + n, p, c, M, 'qram'), Y_HP + LIFT_ + r, xg, zg)
    # back guides: hang from the beams, tile faces 2 behind the brick; one stud wide, x 90 beside the middle, clear of the head
    for s in (-1, 1):
        x = xg + 90*s; y = -480.0; k = 0
        for part in ('B', 'p', 'p', 'S', 'B', 'B', 'B', 'B', 'S', 'p', 'p', 'S', 'B', 'B', 'B', 'B', 'S', 'p', 'p', 'S'):
            c = DBG if k % 2 else LBG
            if part == 'S': a(f'gb{s}_{k}', '87087', c, T(x, y, zg - 30) @ R('y', GSTUD)); a(f'gc{s}_{k}', '3005', c, T(x, y, zg - 50))
            else: a(f'gb{s}_{k}', '3004' if part == 'B' else '3023', c, T(x, y, zg - 40) @ R('y', 90))
            y += 8 if part == 'p' else 24; k += 1
        a(f'gt{s}_2', '3070b', YEL, T(x, -110, zg - 12) @ GTILE)
        for j, yt in enumerate((-440.0, -280.0)): a(f'gt{s}_{j}', '4162', YEL, T(x, yt + 80, zg - 12) @ GTILE)
    G = T(XB - xg, -LIFT_, ZWALL - zg)
    for p in P[n0:]: p['M'] = G @ p['M']
    for zc in (-60.0, -200.0):                                                                                         # the extra layer under the towers
        for x in (80.0, 200.0): add(f'wp_tl{zc:.0f}_{x:.0f}', '3020', LBG, T(XB - xg + x, -8, ZWALL - zg + zc), 'frame')
    for b, why in (('qram', 'slides on its two guide axles'), ('qpin', 'turns in the beams'), ('qdrv', 'on the hub output'), ('qmid', 'turns in its columns')): lcheck.RESTING[b] = why
GSTUD = 180.0; GTILE = asm2.col3((0, 1, 0), (0, 0, -1), (-1, 0, 0))                                                    # tile 1x8 upright, facing +z
FTILE = asm2.col3((0, 1, 0), (0, 0, 1), (1, 0, 0))                                                                     # facing -z
def lips():
    """front lips of the slot: two brick columns between the lanes, leaning over the sleepers; the fork passes between them"""
    for s in (-1, 1):
        x = XB + 120*s; a = lambda n, p, c, M: add(f'lip{s}_{n}', p, c, M, 'frame'); zb = ZWALL + 60; zf = ZWALL + 30; Qz = R('y', 90)
        for k in range(4): a(f'b{k}', '3003', DBG if k % 2 else LBG, T(x, -24*(k + 1), zb))
        a('b4', '3003', LBG, T(x, -120, zb))
        for d in (-10, 10): a(f's_{d}', '87087', LBG, T(x + d, -120, zf)); a(f'tl{d}', '3070b', YEL, T(x + d, -110, ZWALL + 12) @ FTILE)      # down to the wagon's deck
        for k in range(6):
            y = -144 - 24*k; c = DBG if k % 2 else LBG
            if k in (0, 5):
                for d in (-10, 10): a(f's{k}_{d}', '87087', c, T(x + d, y, zf))
                a(f'c{k}', '3003', c, T(x, y, zb))
            elif k % 2: a(f'c{k}', '3002', c, T(x, y, zb - 10) @ Qz)
            else: a(f'd{k}', '3004', c, T(x, y, zf)); a(f'c{k}', '3003', c, T(x, y, zb))
        for d in (-10, 10): a(f't{d}', '4162', YEL, T(x + d, Y_LIP + 80, ZWALL + 12) @ FTILE)
def buffer():
    """the new wagon is pushed against this stop by its loco and always stands in the same place; the arm reaches in over the sleepers"""
    a = lambda n, p, c, M: add(f'buf_{n}', p, c, M, 'frame'); x = XV + 180.0; zb = ZWALL + 60.0
    for k in range(2): a(f'b{k}', '3003', DBG if k else LBG, T(x, -24*(k + 1), zb))
    for k in range(2): a(f'p{k}', '3022', DBG, T(x, -56 - 8*k, zb))
    a('arm', '2456', RED, T(x, -88, ZWALL + 20) @ R('y', 90))
def brick_wagon(sx, k, done, t=0.0):
    """two supports with a gap for the fork; low fences keep the bricks from sliding off sideways, along the lane they are free"""
    b = f'Wwag{k}'; a = lambda n, p, c, x, y, z, M=np.eye(4): add(f'W{k}_{n}', p, c, T(sx + x, y, ZW + z) @ M, b); a('deck', '3027', LBG, 0, -92, 0)
    for s in (-120, 120):
        for z in (-40, 0, 40): a(f's{s}_{z}', '3001', DBG, s, -116, z)
        a(f'p{s}', '3032', LBG, s, -124, 0, R('y', 90))
        for z in ROW: a(f't{s}_{z}', '2431', DBG, s, -132, z)
        for z in (-50, -10, 10, 50): a(f'f{s}_{z}', '3710', YEL, s, -132, z); a(f'g{s}_{z}', '2431', YEL, s, -140, z)
    for i in (2*k, 2*k + 1):
        if i < NB and (('take', i) not in done or t > T_BR + 3.4): add(f'W{k}_b{i}', WALL[i]['part'], WALL[i]['col'], T(sx, Y_NEST - 24, ZW + ROW[i % 2]), f'wbr{i}'); lcheck.RESTING[f'wbr{i}'] = 'lies on the two supports'
def build(t):
    P.clear(); rails.TAKEN.clear(); rails.JUMP.clear(); lcheck.RESTING.update({'robot': 'stands on its tracks', 'nwag': 'stands on its rails', 'held': 'lies on the fork'})
    z, y, done = tool_at(t); cells = set(); r = ram_r(t)
    rails.TAKEN.update((80.0*k, 40.0*j - 10) for k in range(-40, 40) for j in range(-40, 0) if ZWALL + 20 < 40*j - 10 < ZWALL + 100 and abs(80*k - XB) < 260)      # feet of the lips
    for l in 'WV': rails.track(l); rails.tiles(l, rails.TAKEN); cells |= rails.baseplates(l)
    cells |= {(xx, zz) for xx in (-320, 320) for zz in (-310, -950, 330)} | {(xx, -1590) for xx in (-320, 320)}
    for cx, cz in sorted(cells): add(f'bp{cx:.0f}_{cz:.0f}', '3811', 74 if cz > -700 else LBG, T(cx, 0, cz))
    zr = 0.0; ph = 0.0
    for _ in range(3):
        a = arms.angle_for(y + TINE - variants.ground(ph), 'fork'); zr = z + arms.REACH['fork'] - arms.wrist(a)[1]; ph = -zr
    variants.robot('lifter', T(X0, variants.ground(ph), zr), a, ph)
    press(r); lips(); buffer(); gate.build(['Y'])
    def bld(sx0):
        tunit.supply_base(sx0, 'nw', 'nwag')
        for i, p in enumerate(WALL):
            if ('put', i) in done and t < T_SWAP:
                h = yb(i) - brick_y(i, r, t); P.append(dict(p, M=T(sx0, -h, 0) @ p['M'], body='nwag' if h < 1e-6 else f'loose{i}')); lcheck.RESTING[f'loose{i}'] = 'falls down the slot or rests on the studs until the ram comes'
    xv = XV - (XV - XG + 200.0)*(_e((t - T_OUT)/3.2) - _e((t - T_SWAP - .1)/3.2)); rails.cart('V', xv - LX, bld, 0.0, 'nwag', 'nw')
    sv = xv - LX - WP; rails.cart('V', sv, lambda sx: add('Vs_deck', '3027', DBG, T(sx, -92, 260), 'Vspc'), 0.0, 'Vspc', 'Vs'); lcheck.RESTING['Vspc'] = 'stands on its rails'      # empty wagon: keeps the loco out of the press
    front = (rails.cart_frame('V', sv) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud('V', xv - LX); d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
    rails.coupler_at(front, d, 'Vcf', 'Vspc'); rails.coupler_at(rear, -d, 'Vcr', 'nwag'); rails.loco_at('V', sv, 'Vloco', 'Vloco', 'Vs', 'Vspc')
    for i, p in enumerate(WALL):
        if ('take', i) in done and ('put', i) not in done: add('held', p['part'], p['col'], T(XB, y - 24, max(z, ZWALL)), 'held')
    s = lambda k: train_x(t) - k*WP - LX
    for k in range(NW):
        rails.cart('W', s(k), lambda sx, k=k: brick_wagon(sx, k, done, t), 0.0, f'Wwag{k}', f'Ww{k}')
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
