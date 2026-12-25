"""Wheel station: gives the wagons of the factory their wheels (rails.wheel_parts), so that the bricklayer only has to lay two plates and four Technic bricks.

  platform : two old wagon undercarriages end to end, a smooth rail of tiles on top. The new chassis (plate 4x6, 4 bricks 3701, plate 6x16; laid by layer_wagon.py) waits at XLAY,
             a loco with a long nose slides it into the station; that chassis pushes the finished one before it out, onto an elevated track (UP above the ground).
  trains   : on each side a train of three wagons with the tools: 0 smooth pins, 1 L-beams, 2 train wheels on their axle pins. One crank pusher per side
             presses everything on from both sides at once, so the forces cancel in the chassis.
  frame    : x along the tracks, z across, build lane at z = 0. Side B is side A turned by 180 degrees about the vertical axis through x = 0.
  python3 wheelst.py N [k0 k1]: clash check at N times over the cycle"""
import numpy as np
import asm2, rails, lcheck, tunit, dock, ldr
from asm2 import T, R, col3, add, P, LBG, DBG, BLK, RED, YEL, ORG, BLU
UP = 88.0                                       # the new wagon stands this much higher than one on the ground track (11 plates)
Y1, Y2 = -74.0 - UP, -34.0 - UP                 # tool rods: height of the bricks' holes, and one hole under the wheel axles (-54 - UP)
ZL = 220.0; XLAY = -360.0; ZM = 620.0; RC = 60
ROTZ = R('y', 90); BEAMX = col3((0, 1, 0), (0, 0, 1), (1, 0, 0)); BEAMY = np.eye(4)
BEAMY[:3, 0], BEAMY[:3, 1], BEAMY[:3, 2] = (1, 0, 0), (0, 0, 1), (0, -1, 0)                     # liftarm upright, holes along z
TR = (84.0, 64.0, 64.0)                         # way back of the tools: clear of the lips (|z| 80) that hold the deck
RY = R('y', 180); PITCH = 300 + 2*rails.ARM + 16

# ---------------------------------------------------------------- chassis
GROUP = {'pin': 0, 'beam': 1, 'axle': 2, 'wheel': 2}
def chassis(x, stage, body, tag, e=None, up=UP):
    """stage: tools 0 .. stage-1 have done their work; e = (tool, way) for the parts that tool holds at the moment"""
    a = lambda n, p, c, M, b: add(f'{tag}_{n}', p, c, T(x, -up, 0) @ M, b)
    a('deck', '3027', BLU, T(0, -92, 0), body)
    for n, p, c, M, g in rails.wheel_parts(0.0, 0.0):
        k = GROUP.get(g, -1)
        if k < stage: a(n, p, c if k >= 0 else 14 if n == 'pl' else 19, M, body)
    if WALLS:
        import layer_wagon
        for p in layer_wagon.walls(): a(p['name'], p['part'], p['col'], p['M'], body)
WALLS = True                                    # the chassis arrives with the brick walls of a supply wagon already on it (layer_wagon.py)
def held(k, x, e, side, tag):
    """the parts on tool k (side A geometry: z > 0)"""
    for n, p, c, M, g in rails.wheel_parts(0.0, 0.0):
        if GROUP.get(g) == k and M[2, 3] > 0:
            nm = {'pin': n, 'beam': n, 'axle': n[:-1] + 'w', 'wheel': n}[g]; b = f'{tag}held_{nm}'
            add(f'{tag}h_{n}', p, c, T(x, -UP, e) @ M, b); lcheck.RESTING[b] = 'held by the tool'

# ---------------------------------------------------------------- tools on their wagons (local: wagon centre x 0, build lane z 0, wagon lane z ZL)
def spacer(x, n, body, y=-106):
    """keeps the supply wagon off the platform when a band pulls its tool back"""
    f = lambda nn, p, c, M: add(f'{n}_sp_{nn}', p, c, T(x, 0, 0) @ M, body)
    f('ax', '3708', BLK, T(140, y, 202) @ ROTZ); f('cap', '3713', RED, T(140, y, 92)); f('b0', '32123a', YEL, T(140, y, 195)); f('b1', '32123a', YEL, T(140, y, 285))
def tool(k, x, e, n, body, pb):
    f = lambda nn, p, c, M: add(f'{n}_{nn}', p, c, T(x, 0, e) @ M, pb)
    add(f'{n}_deck', '3027', LBG, T(x, -92, ZL), body)
    rows = [(0, Y1)] + ([(0, Y2)] if k == 2 else [(0, -106.0)])
    tunit.wall_holes(x + 20, n, rows, body, zs=(ZL - 10, ZL + 50)); spacer(x, n, body, Y2 if k == 2 else -106)
    rod = lambda nm, dx, y, zc, p='50451': f(f'rod{nm}', p, BLK, T(dx, y, zc) @ ROTZ)
    if k == 0:                                                                                  # thin beams hold the pins by the outer half and push on their collars
        for s in (-1, 1):
            f(f'hold{s}', '32449', RED, T(70*s, Y1, 25) @ BEAMX)
            for dx in (40*s, 100*s): rod(dx, dx, Y1, 182); f(f'pad{dx}', '32123a', YEL, T(dx, Y1, 35))
        rods = (-100, -40, 40, 100); zend = 342
    if k == 1:                                                                                  # each L-beam hangs on the axle half of a pin (loose) and on a rod tip in its cross hole
        for s in (-1, 1):
            f(f'face{s}', '32316', RED, T(60*s, Y1, 50) @ BEAMX); f(f'peg{s}', '3749', LBG, T(40*s, Y1, 40) @ R('y', 90))
            for dx in (20*s, 100*s): rod(dx, dx, Y1, 190); f(f'pad{dx}', '32123a', YEL, T(dx, Y1, 65))
        rods = (-100, -20, 20, 100); zend = 350
    if k == 2:                                                                                  # a bush holds each axle pin by the end that sticks out of the wheel, and pushes on the hub
        for s in (-1, 1):
            f(f'up{s}', '32523', RED, T(80*s, Y1 + 20, 82.5) @ BEAMY); f(f'ax{s}', '4519', BLK, T(80*s, Y1 + 20, 92) @ ROTZ)
            f(f'bu{s}', '3713', YEL, T(80*s, Y1 + 20, 62.5)); f(f'bb{s}', '32123a', YEL, T(80*s, Y1 + 20, 97.5))
            rod(f'{s}u', 80*s, Y1, 234); rod(f'{s}l', 80*s, Y2, 195, '3708')
            for nm, y in (('u', Y1), ('l', Y2)):
                for z in (67.5 if False else None, 97.5):
                    if z: f(f'c{s}{nm}{z}', '32123a', YEL, T(80*s, y, z))
        rods = (-80, 80); zend = 394
    f('yoke', '32525', RED, T(0, Y1, 320) @ BEAMX)
    for dx in rods:
        for z in (305, 335): f(f'yb{dx}_{z}', '32123a', YEL, T(dx, Y1, z))
    f('push', '4519', BLK, T(0, Y1, 320) @ ROTZ)
    for z in (305, 335): f(f'pb{z}', '32123a', YEL, T(0, Y1, z))
    dx = rods[0]; dock.ret_band(x, e, n, (dx, Y1), (72, 90, 120)[k], Y1 - 10, 1, body, pb, zf=ZL + 50, id='85545')
    dock.stop_bush(x, e, n, (rods[-1], Y1), ZL - 25 - TR[k], pb)
    lcheck.RESTING.update({body: 'rolls on the rails', pb: 'slides in the wagon walls'})

# ---------------------------------------------------------------- platform, elevated track, pushing loco
def rail(a, x0, x1, wagons):
    """smooth rail 2 wide, top at -140, on platform wagons with centres at wagons; runs on past the last wagon, over the start of the elevated track.
    a(name, part, colour, x, y, z)"""
    for w in wagons:
        lo, hi = max(x0, w - 160), min(x1, w + 160); x = lo; i = 0
        while x < hi - 1:
            n = 8 if hi - x >= 160 else int(round((hi - x)/20)); a(f'r0_{w:.0f}_{i}', {8: '3007', 6: '2456', 4: '3001', 2: '3003'}[n], LBG, x + 10*n, -116, 0); x += 20*n; i += 1
    for k, (y, off) in enumerate(((-124, 4), (-132, 8))):                                         # two layers of plates tie the wagons together
        x = x0; i = 0
        while x < x1 - 1:
            n = min(off if i == 0 else 8, int(round((x1 - x)/20))); n = 8 if n >= 8 else 6 if n >= 6 else 4 if n >= 4 else n
            a(f'r{k + 1}_{i}', {8: '3034', 6: '3795', 4: '3020', 3: '3021', 2: '3022'}[n], DBG if k else LBG, x + 10*n, y, 0); x += 20*n; i += 1
    x = x0; i = 0
    while x < x1 - 1:
        n = 4 if x1 - x >= 80 else 2; a(f'rt_{i}', '87079' if n == 4 else '3068b', LBG, x + 10*n, -140, 0); x += 20*n; i += 1
def platform():
    a = lambda n, p, c, x, y, z, M=np.eye(4), b='plat': add(f'pl_{n}', p, c, T(x, y, z) @ M, b)
    lcheck.RESTING['plat'] = 'stands on the rails against the first pillar'
    for k, x in enumerate((0.0, XLAY)):
        n0 = len(P); rails.wagon_wheels(x, 0.0, 'plat', f'pl{k}'); a(f'deck{k}', '92438', DBG, x, -92, 0)
    rail(a, XLAY - 120, 240, (XLAY, 0.0))
    for sx in (-1, 1):
        for sz in (-1, 1):
            for i in range(4): a(f'lip{sx}{sz}_{i}', '3004', RED if i == 3 else (DBG if i % 2 else LBG), 140*sx, -116 - 24*i, 70*sz)           # hold the new deck by its edges
    for sz in (-1, 1): a(f'buf{sz}', '3004', ORG, -510, -116, 60*sz, ROTZ)                    # the loco stops against these: that sets the place of the chassis
XT = 340.0                                      # centre of the first elevated track piece
def viaduct(n=2):
    for i in range(n):
        x = XT + 320*i; add(f'vt{i}', '53401', DBG, T(x, rails.Y_TRK - UP, 0))
        for j, dx in enumerate((-120, 0) if i < n - 1 else (-120, 0, 120)):
            for z in (-40, 40):
                for k in range(3): add(f'vp{i}{j}{k}{z}', '3001', LBG if (k + j) % 2 else DBG, T(x + dx, -24*(k + 1), z))
                if i or j: add(f'vp{i}{j}3{z}', '3001', LBG if (3 + j) % 2 else DBG, T(x + dx, -96, z))
                else: add(f'vp003{z}', '2456', ORG, T(220, -96, z))                         # reaches to the platform's edge: the platform is pushed against it
def ground(x0=-1760.0, x1=960.0):
    """tracks on four 1x1 plates per piece, baseplates (studs at odd tens from the lanes' centre lines)"""
    def trk(n, x, z):
        add(f'trk{n}', '53401', DBG, T(x, rails.Y_TRK, z))
        for i, (u, v) in enumerate(((-90, -70), (-90, 70), (90, -70), (90, 70))): add(f'jp{n}_{i}', '3024', DBG, T(x + u, -8, z + v))
    for i in range(int((0 - x0)/320) + 1): trk(f'W{i}', -320.0*i, 0.0)
    for s in (-1, 1):
        for i in range(int((x1 - x0)/320) + 1): trk(f'S{s}{i}', x0 + 320.0*i, ZL*s)
    for ix in range(int(np.floor((x0 - 100)/640 + .5)), int(np.floor((x1 + 100)/640 + .5)) + 1):
        for iz in (-1, 0, 1): add(f'bp{ix}_{iz}', '3811', 74 if abs(iz) else LBG, T(640.0*ix, 0, 640.0*iz))
def ramp(x0=None, n=11, r0=0):
    """from the elevated track down to the ground: one plate a straight (2.5 %), a pillar under every joint. x0: x of the first joint"""
    x0 = XT + 160 + 320 if x0 is None else x0; a = np.degrees(np.arcsin(8/320.0))
    for i in range(n):
        xc = x0 + 320*np.cos(np.radians(a))*(i + .5); y = rails.Y_TRK - UP + 8*(i + .5); add(f'rt{i}', '53401', DBG, T(xc, y, 0) @ R('z', a))
        xj = x0 + 320*i; h = UP - 8*i                                                           # support of the joint at xj: h/8 plates high plus the usual one
        if i == 0: continue
        for z in (-40, 40):
            y = 0.0; k = 0
            while h + 8 + y > 24 + 8 - 1e-6: y -= 24; add(f'rp{i}_{z}_{k}', '3001', LBG if k % 2 else DBG, T(xj, y, z)); k += 1
            while h + y > 1e-6: y -= 8; add(f'rp{i}_{z}_{k}', '3020', LBG if k % 2 else DBG, T(xj, y, z)); k += 1
            add(f'rp{i}_{z}_t', '3070b', DBG, T(xj - 30, y - 8, z + (10 if z > 0 else -10)))       # carries the upper piece; the next one hangs on its joint
def rail_y(x, x0=None, n=11):
    """world height the wagon has come down by at x"""
    x0 = XT + 160 + 320 if x0 is None else x0; return float(np.clip((x - x0)/320*8, 0, 8*n))
def on_ramp(c, x0=None):
    """frame of a wagon (origin: on the ground track at its centre) with its axles over x = c -+80"""
    a, b = rail_y(c - rails.WAX, x0), rail_y(c + rails.WAX, x0); th = np.degrees(np.arctan2(b - a, 2*rails.WAX))
    return T(c, -UP + (a + b)/2 - 32, 0) @ R('z', th) @ T(0, 32, 0)
REACH = 520.0                                   # loco centre -> tip of its nose
def push_loco(x, geared=False):
    """x: tip of the nose. geared: the bricklayer's side car instead of the loco, its pinion on a rack beside the track (works.py: seven chassis are too much for tyres)"""
    c = x - REACH
    if geared:
        import layer
        n0 = len(P); layer.bogie(0.0, 'R', (c - 4.0)*360/64 + layer.PHX)               # (teeth of works.py's rack)
        for p in P[n0:]: p['M'] = T(c, 0, -layer.ZT) @ p['M']; p['name'] = 'ploco_' + p['name']; p['body'] = 'ploco'
        lcheck.RESTING['ploco'] = 'rolls on the rails'
    else: W = T(c, 0, 0) @ RY @ T(rails.LOCO_MID, 0, 0); rails.loco(W, 'pl_loco', 'ploco', 1)
    a = lambda n, p, c_, dx, y: add(f'nose_{n}', p, c_, T(c + dx, y, 0), 'ploco'); y0 = rails.LOCO_YB - 96
    for i, dx in enumerate((120, 280, 440)): a(f'a{i}', '3007', DBG, dx, y0 - 24)
    for i, (p, dx) in enumerate((('3007', 240), ('3007', 400), ('3021', 500))):
        if p == '3021': a(f'b{i}', '3003', LBG, 500, y0)
        else: a(f'b{i}', p, LBG, dx, y0)
    a('c', '3001', ORG, 480, y0 + 24)

# ---------------------------------------------------------------- pushers
def pusher(theta, side):
    n0 = len(P); lift = asm2.LIFT; asm2.LIFT = 0.0
    try: asm2.pusher('A', theta, XM=0.0, ZM=ZM, tag='W' + side, rc=RC)
    finally: asm2.LIFT = lift
    out = []
    for p in P[n0:]:
        nm = p['name'].split('_', 1)[1]
        if nm.startswith('cf') and nm[2] in '01p': continue                                    # the layers under the lifted mechanism
        if nm.startswith('pf') and nm[3:].split('_')[0].rstrip('abt') in ('0', '1', '2') and nm[2] in 'wc': continue
        p['name'] = f'{side}{nm}'
        if nm.startswith('pf'): p['M'] = T(0, 56, 0) @ p['M']
        if nm in ('pb-10', 'pb10'): p['part'] = '3702'; p['M'] = p['M'] @ T(-40 if p['M'][2, 0] > 0 else 40, 0, 0)                        # longer nose: reaches over the ledge's end
        out.append(p)
    P[n0:] = out
def face(theta): return asm2.face_z(theta, ZM, RC) - 80
def e_of(theta, k): return float(np.clip(face(theta) - 350.0, 0, TR[k]))

# ---------------------------------------------------------------- lanes and cycle
X0, NT = -3000.0, 11
rails.STRAIGHT['WS'] = ((X0, ZL), (1.0, 0.0), NT*320.0); rails.LANE_DEF['WS'] = (ZL, 1.0)
rails.STRAIGHT['WT'] = ((-X0, -ZL), (-1.0, 0.0), NT*320.0); rails.LANE_DEF['WT'] = (-ZL, -1.0)
rails.DRIVE_SIDE.update(WS=1, WT=1)
E = lambda x: 0.5 - 0.5*np.cos(np.pi*np.clip(x, 0, 1))
T_IN, T_GO, T_BACK, T_STEP = 2.6, 1.7, 1.1, 1.4
def state(t):
    s = dict(theta=np.pi, k=0, train=0.0, nose=0.0, stage=0, cur=None)
    if t < T_IN: s['nose'] = XLAY*(1 - E(t/T_IN)) ; return s
    t -= T_IN; s['nose'] = XLAY*E(t/2.0) - 0.0
    for k in range(3):
        if t < T_GO + T_BACK:
            s['theta'] = np.pi*(1 - E(t/T_GO)) if t < T_GO else np.pi*E((t - T_GO)/T_BACK)
            s.update(k=k, train=k*PITCH, cur=k if t < T_GO else None, stage=k if t < T_GO else k + 1); return s
        t -= T_GO + T_BACK
        if k < 2:
            if t < T_STEP: s.update(train=(k + E(t/T_STEP))*PITCH, k=k + 1, stage=k + 1); return s
            t -= T_STEP
        else: s.update(train=2*PITCH, k=2, stage=3)
    return s
DUR = T_IN + 3*(T_GO + T_BACK) + 2*T_STEP + 0.6
def build(t, gnd=True):
    P.clear(); st = state(t); done = st['stage']
    platform(); viaduct()
    if gnd: ground()
    cx = st['nose'] if t < T_IN else 0.0
    chassis(cx, 0 if t < T_IN else done, 'new', 'nw'); lcheck.RESTING['new'] = 'lies on the tiles between the lips'
    if t < T_IN or t < DUR:                                                                   # the finished one before it
        xf = max(0.0, cx + 320.0) if t < T_IN else 320.0
        chassis(xf, 3, 'fin', 'fi'); lcheck.RESTING['fin'] = 'rolls on the elevated track'
    push_loco(-160.0 + (cx if t < T_IN else st['nose'] - 0.0))
    for side in 'AB':
        lane = 'WS' if side == 'A' else 'WT'; n0 = len(P); pusher(st['theta'], side)
        if side == 'B':
            for p in P[n0:]: p['M'] = RY @ p['M']
        for k in range(3):
            act = st['theta'] < np.pi - 1e-9 and st['k'] == k; e = e_of(st['theta'], k) if act else TR[k]
            def bld(sx0, k=k, e=e):
                n1 = len(P); tool(k, 0.0, e, f'{side}t{k}', f'{side}wag{k}', f'{side}plg{k}')
                if k >= done and not (k == done - 1): held(k, 0.0, e, side, f'{side}{k}')
                if side == 'B':
                    for p in P[n1:]: p['M'] = RY @ p['M']
            rails.cart(lane, -X0 + st['train'] - k*PITCH, bld, 0.0, f'{side}wag{k}', f'{side}w{k}')
            if k:
                front = (rails.cart_frame(lane, -X0 + st['train'] - k*PITCH) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud(lane, -X0 + st['train'] - (k - 1)*PITCH)
                d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
                rails.coupler_at(front, d, f'{side}c{k}f', f'{side}wag{k}'); rails.coupler_at(rear, -d, f'{side}c{k}r', f'{side}wag{k - 1}')
        rails.loco_at(lane, -X0 + st['train'] - 2*PITCH, f'{side}loco', f'{side}loco', f'{side}w2', f'{side}wag2')
    return P
def row(t, n=5):
    """film: a row of finished undercarriages rolls down the ramp, each pushed by the one behind it"""
    P.clear(); viaduct(2); ramp(); x1 = XT + 480 + 11*320
    for i in range(3):
        add(f'ge{i}', '53401', DBG, T(x1 + 320*i + 160, rails.Y_TRK, 0))
        for j, (u, v) in enumerate(((-90, -70), (-90, 70), (90, -70), (90, 70))): add(f'gj{i}_{j}', '3024', DBG, T(x1 + 320*i + 160 + u, -8, v))
    for ix in range(0, 9):
        for iz in (-.5, .5): add(f'bp{ix}_{iz}', '3811', LBG, T(640.0*ix, 0, 640.0*iz))
    for k in range(n):
        c = 2300.0 + 110.0*t - 321.0*k; n0 = len(P); chassis(0.0, 3, f'rw{k}', f'rw{k}', up=0.0); lcheck.RESTING[f'rw{k}'] = 'rolls on the ramp'; G = on_ramp(c)
        for p in P[n0:]: p['M'] = G @ p['M']
    return P
def report(t, verbose=True):
    r = lcheck.run(build(t), verbose=False)
    U = [u for u in r['unconnected'] if 'frame' not in str(u) and '53401' not in str(u) and '3811' not in str(u)]
    print(f'{t:.2f} n {len(P)}', 'C', len(r['clashes']), [c[:3] for c in r['clashes']][:14], 'B', len(r['bad_fits']), r['bad_fits'][:4], 'U', [str(u)[:80] for u in U[:3]], flush=True)
    return r
if __name__ == '__main__':
    import sys
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 12; k0, k1 = (int(x) for x in sys.argv[2:4]) if len(sys.argv) > 3 else (0, N)
    print('cycle', round(DUR, 1), 's')
    for i in range(k0, k1): report(DUR*(i + .5)/N)
