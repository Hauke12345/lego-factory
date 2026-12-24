"""The leg press: makes the wheel legs of all wagons (rails.wagon_wheels: 148 on the line, 740 parts, the most frequent module of the factory).
A leg = Technic brick 1x4 with two pins (from a pin press like pinst.py), L-beam, bogie wheel; all joints lie along one axis, here upright.
A train carries one set per wagon: L-beam and brick in nests, the wheel in the assembly cell, pin up. One ram (the kit press's), two pegs under it:
  pick L     : peg A stands out only 12 LDU below its press face: it holds the beam by its fit, without a click
  press L    : onto the wheel's pin (click); lips over the wheel's rim keep it down, peg A comes off
  pick brick : peg S goes in all the way and clicks
  press brick: its two friction pins click into the L-beam and hold better than peg S; the lips keep the whole leg down again
Nests find their exact place by themselves: the L-beam lies with two of its holes on two studs, the brick stands with its pins' tips in a thin beam. Cell frame: x along the train, h = holes' row, Z across; module (x, y, z) -> (x, YT + z, -(y + 74)).
usage: python3 leg_press.py [N]   clash check at N time points"""
import sys, numpy as np
import asm2, rails, lcheck, ldr, kitst, periph
from asm2 import T, R, col3, add, P, LBG, DBG, RED, YEL, ORG, BLK
Q90 = R('y', 90)
YT = -156.0                                                         # top of a finished leg on its wagon
MOD = np.eye(4); MOD[:3, 0] = (1, 0, 0); MOD[:3, 1] = (0, 0, -1); MOD[:3, 2] = (0, 1, 0); MOD[:3, 3] = (0, 0, -74.0)
def _lathe(pr, n=24):
    a = np.linspace(0, 2*np.pi, n + 1); tr = []
    for (r0, z0), (r1, z1) in zip(pr, pr[1:]):
        for i in range(n):
            f = lambda r, z, t: (r*np.cos(t), r*np.sin(t), z); A, B, C, D = f(r0, z0, a[i]), f(r1, z1, a[i]), f(r1, z1, a[i + 1]), f(r0, z0, a[i + 1]); tr += [(A, B, C), (A, C, D)]
    return np.array([t for t in tr if np.linalg.norm(np.cross(np.subtract(t[1], t[0]), np.subtract(t[2], t[0]))) > 1e-6], np.float32)
def standin():
    """38340 is missing in LDraw 2303: disc r 25 with a pin, as filmS.py draws it"""
    if '38340.dat' not in ldr._DYN and '38340' not in ldr._DYN:
        t = _lathe([(0, -7.7), (17, -7.7), (17, -5), (21, -5), (21, 4), (24.9, 5), (24.9, 7.6), (5.9, 7.6), (5.9, 27), (0, 27.4)])
        ldr._DYN['38340.dat'] = ldr._DYN['38340'] = dict(tris=t, cols=np.full(len(t), 16), snaps=[], title='Wheel, bogie (stand-in)')
def leg():
    """parts of one leg in the module frame: name -> (part, colour, matrix), group"""
    L = np.eye(4); L[:3, 0] = (0, 1, 0); L[:3, 1] = (0, 0, 1); L[:3, 2] = (1, 0, 0)
    W = np.eye(4); W[:3, 1] = (0, 1, 0); W[:3, 2] = (0, 0, -1); W[:3, 0] = np.cross(W[:3, 1], W[:3, 2])
    return {'brick': ('3701', DBG, T(0, -84, 10), 'B'), 'pin0': ('2780', BLK, T(0, -74, 20) @ Q90, 'B'), 'pin1': ('2780', BLK, T(20, -74, 20) @ Q90, 'B'),
            'beam': ('32140', LBG, T(-40, -74, 30) @ L, 'L'), 'wheel': ('38340', BLK, T(20, -54, 48) @ W, 'W')}
LEG = leg()
# ---------------------------------------------------------------- the wagon: three places in one row (row at Z = ZR on the deck, stud centres)
ZR = 10.0; XL, XC, XBK = -110.0, -30.0, 90.0                          # x of the free hole's neighbour (module x 0) in: L nest, cell, brick nest
YL0, YB0 = -128.0, -136.0                                            # tops of the beam and of the brick lying in their nests
WP = 300 + 2*rails.ARM + 16
def wagon(k, sx, zl, has):
    """has: set of what still lies in the nests ('L', 'B') and what is already in the cell"""
    b = f'lw{k}'; a = lambda n, p, x, y, z, c=DBG, M=np.eye(4): add(f'lw{k}_{n}', p, c, T(sx + x, y, zl + z) @ M, b); lcheck.RESTING[b] = 'rolls on the rails'
    a('deck', '3027', 0, -92, 0, LBG); rails.wagon_wheels(sx, zl, b, f'lw{k}')
    Z = ZR
    # nest of the L-beam: on two studs through its holes, tiles under the rest
    for n, (u, v) in enumerate(((0, 0), (20, -20), (-20, 0), (-40, 0), (20, 0))):
        a(f'l{n}', '3024', XL + u, -100, Z + v); a(f'm{n}', '3024' if n < 2 else '3070b', XL + u, -108, Z + v, YEL if n < 2 else DBG)
    # nest of the brick: tips of the pins in a thin beam, resting on the deck's studs; a rest under the free hole takes the push of peg S
    a('b0', '3024', XBK - 20, -100, Z); a('b2', '3024', XBK - 20, -108, Z); a('b3', '3070b', XBK - 20, -116, Z, YEL); a('b1', '32017', XBK + 40, -97, Z, RED, col3((0, 0, 1), (0, 1, 0), (-1, 0, 0)))
    # cell: wheel on tiles between four round posts, lips over its rim, two rests under the beam
    x = XC
    a('c0', '3070b', x + 20, -100, Z - 20)
    for i, (u, v) in enumerate(((0, -50), (40, -50), (40, 10), (0, 10))):
        a(f'cj{i}', '3794b', x + u, -100, Z + v, DBG, Q90); a(f'cp{i}', '6141', x + u, -108, Z + v, YEL); a(f'cq{i}', '98138', x + u, -116, Z + v, YEL)      # as high as the wheel's rim; the L-beam rests on two of them
    a('cs0', '3024', x - 40, -100, Z); a('cs1', '3024', x - 40, -108, Z); a('cs2', '3070b', x - 40, -116, Z, YEL)
    a('e0', '3005', x - 20, -116, Z - 20); a('e1', '3024', x - 20, -124, Z - 20); a('e2', '3069b', x - 10, -132, Z - 20, RED)
    a('s0', '3005', x + 20, -116, Z - 60); a('s1', '3024', x + 20, -124, Z - 60); a('s2', '3069b', x + 20, -132, Z - 50, RED, Q90)
def place(tag, group, x, y, z, body):
    """group of leg parts with the module's x 0 at world x, its holes' row at world z, module z 0 at height y"""
    for n, (pt, c, M, g) in LEG.items():
        if g in group: add(f'{tag}_{n}', pt, c, T(x, y, z) @ MOD @ M, body)
# ---------------------------------------------------------------- the ram's head
XR, ZL = -220.0, -1250.0                                             # ram axis, lane
XA = -70.0; XS = XA + 80.0                                           # pegs A and S off the ram axis; row at Z = +10
P0 = -180.0                                                          # underside of the head plate at r = 0
def press(r):
    n0 = len(P); a = lambda n, p, c, M, b='frame': add('lp_' + n, p, c, M, b); xg = zg = 140.0
    kitst.tower(a, xg, zg); kitst.ram(a, xg, zg, r); kitst.drive(a, xg, zg, r)
    P[n0:] = [p for p in P[n0:] if not p['name'].startswith(('lp_rm_ft', 'lp_rm_cp', 'lp_rm_hc', 'lp_rm_hp', 'lp_sp', 'lp_rm_gd'))]
    for x in (80.0, 200.0): a(f'rm_gd{x:.0f}', '50450', 0, T(x, periph.Y_TRAY + r - 366, zg) @ kitst.AXV, 'qram')
    q = lambda n, p, c, x, y, z, M=np.eye(4): a('rm_' + n, p, c, T(xg + x, y + 8 + r, zg + z) @ M, 'qram')
    q('hp', '3020', DBG, 0, -420, 0)
    for k in range(9): q(f'hc{k}', '3001', DBG if k % 2 else LBG, 0, -412 + 24*k, 0)
    q('hq0', '3020', DBG, 0, -196, 0); q('hq', '3034', RED, -20, -188, 0)
    q('hl', '3022', RED, XA + 30, -180, 0)                                                                    # press face for the L-beam, 8 lower
    q('pa', '4274', LBG, XA, -180, 10, PEG); q('ps', '4274', LBG, XS, -180, 10, PEG)
    G = T(XR - xg, -8, ZL - zg)
    for p in P[n0:]: p['M'] = G @ p['M']
    for zc in (-60.0, -200.0):
        for x in (80.0, 200.0): add(f'lp_tl{zc:.0f}_{x:.0f}', '3020', LBG, T(XR - xg + x, -8, ZL - zg + zc), 'frame')
    for b, why in (('qram', 'slides on its two guide axles'), ('qpin', 'turns in the beams'), ('qdrv', 'on the hub output'), ('qmid', 'turns in its columns')): lcheck.RESTING[b] = why
PEG = R('z', -90)                                                    # 4274: stud up, pin down

# ---------------------------------------------------------------- timeline of one set (k = wagon)
N_LEG = 3
def rface(y, low): return y - P0 - (8.0 if low else 0.0)            # ram travel that brings the press face (low: the one round peg A) to height y
UP = -28.0
def _keys():
    """keys (t, ram r, train x of wagon 0), events"""
    K = [(0.0, UP, None)]; ev = {}; X = lambda k, peg, nx: (XR + (XA if peg == 'A' else XS)) - nx + k*WP              # wagon 0 stands so that place nx of wagon k is under the peg
    t = 0.0; x = X(0, 'A', XL - 20); K[0] = (0.0, UP, x)
    def to(x1, r1, dt):
        nonlocal t; t += dt; K.append((t, r1, x1))
    for k in range(N_LEG):
        for part, peg, nx, yn, low in (('L', 'A', XL - 20, YL0, True), ('B', 'S', XBK - 20, YB0, False)):
            xp = X(k, peg, nx); to(xp, UP, abs(xp - K[-1][2])/420 + .15); to(xp, rface(yn, low), .5); ev['take', k, part] = t + .1; to(xp, rface(yn, low), .2); to(xp, UP, .5)
            xc = X(k, peg, XC - 20); yc = YT + 20 if part == 'L' else YT
            to(xc, UP, abs(xc - xp)/420 + .15); to(xc, rface(yc, low), .6); ev['put', k, part] = t + .1; to(xc, rface(yc, low), .25); to(xc, UP, .5)
    to(K[-1][2] + 300, UP, 1.2); return K, ev
KEYS, EV = _keys(); DUR = KEYS[-1][0]
def state(t):
    ts = [k[0] for k in KEYS]; i = int(np.clip(np.searchsorted(ts, t, 'right') - 1, 0, len(KEYS) - 2)); a, b = KEYS[i], KEYS[i + 1]; u = np.clip((t - a[0])/max(b[0] - a[0], 1e-9), 0, 1); u = .5 - .5*np.cos(np.pi*u)
    return a[1] + (b[1] - a[1])*u, a[2] + (b[2] - a[2])*u
def build(t, ground=True):
    standin(); P.clear(); r, x0 = state(t); press(r); lcheck.RESTING['held'] = 'on the peg'
    if ground:
        rails.STRAIGHT['LG'] = ((-1180.0, ZL), (1.0, 0.0), 6*rails.SEG); rails.track('LG'); rails.tiles('LG', set())
        for i in (-2, -1, 0, 1):
            for j in (-3, -2): add(f'bp{i}_{j}', '3811', LBG, T(640*i + 320, 0, 640*j + 330 - 0))
    for k in range(N_LEG):
        x = x0 - k*WP; has = {p for p in 'LB' if t < EV['take', k, p]}; wagon(k, x, ZL, has)
        rails_c = f'lg{k}'; lcheck.RESTING[rails_c] = 'stands in its cell'
        done = 'W' + ''.join(p for p in 'LB' if t >= EV['put', k, p])
        lift = 0.0; place(f'k{k}', done, x + XC, YT + lift, ZL + ZR, rails_c)
        for p, nx, yn in (('L', XL, YL0 - 20), ('B', XBK, YB0)):
            if p in has: b = f'ln{k}{p}'; lcheck.RESTING[b] = 'lies in its nest'; place(f'k{k}', p, x + nx, yn, ZL + ZR, b)
            elif p not in done:
                peg = XA if p == 'L' else XS; y = P0 + r + (8.0 if p == 'L' else 0.0); place(f'k{k}', p, XR + peg + 20, y - (20 if p == 'L' else 0), ZL + ZR, 'held')
    return P
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 40; bad = 0; print(f'{N_LEG} legs in {DUR:.1f} s')
    for i in range(N):
        t = DUR*(i + .5)/N; q = lcheck.run(build(t), verbose=False); c = [a[:3] for a in q['clashes'] if not ('_wh' in a[0] and '_wh' in a[1])]; u = [z for z in q['unconnected'] if 'frame' not in z and ' trk' not in z]
        if c or q['bad_fits'] or u: bad += 1; print((f'{t:.2f} {len(P)} {c[:7]} {q["bad_fits"][:3]} {u[:3]}')[:400], flush=True) if bad < 7 else None
    print('time points with a fault:', bad, 'of', N)
