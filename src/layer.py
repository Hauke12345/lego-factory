"""The bricklayer: a gantry on two tracks that lays everything in the factory that can be put down from above (closure.py: 41 % of all parts),
straight onto the baseplates, course by course, from a train that brings the parts lying loose in stud-free nests.

Three hubs, no cable: one on each side drives a pinion on a rack beside the track (no wheel slip), the third stands upright on the carriage,
one of its motors moves the carriage across (pinion on a rack on the rear beam), the other one the ram up and down.
  grip  : the foot is a 1x1 brick; pressed on ONE stud of a loose part it holds it (1 .. 3 N; a part weighs 0.05 N)
  place : the part's own studs, two or more, hold better than that one: the foot comes off when the ram goes up
  find  : on the stud tops the foot draws a small spiral (0.8 mm) until the part drops onto its studs
  press : then the foot steps along the part half a stud off (nothing sticks) and presses two studs at a time, 4 .. 5 N; the machine weighs 7 N
Frame: x along the tracks (+x = forward, the parts train comes from there), z across, y down, ground 0. xg = x of the gantry's middle,
zc = z of the carriage (axis of its hub's outputs), r = travel of the ram (0 = up).
usage: python3 layer.py [N]    clash check at N time points of the scene"""
import sys, numpy as np
import asm2, rails, lcheck, ldr
from asm2 import T, R, col3, add, P, LBG, DBG, RED, YEL, ORG, BLK
Q90 = R('y', 90); WHT = 15
BLU, DBU = 1, 272
ZT = 400.0                                                          # track centres at z -+ZT
YB = rails.LOCO_YB                                                  # decks of the side cars (top); hub on it: top at YB - 96
YH = YB - 96.0
NLEG = 5; YU = YH - 24.0*NLEG                                       # underside of the cross beams
YP = YU - 72.0 - 8.0                                                # top of the rail plate: tiles and rack stand on it
YR = YP - 8.0                                                       # running surface
YO = YR - 14.0                                                      # carriage axis: wheels of radius 14 run on the tiles, the pinion (r 10) on the rack 4 deep
XC = -40.0                                                          # carriage axis off the gantry's middle
ZL = 440.0                                                          # half length of the cross beams
RY = 141.0                                                          # rack centre above the axis when the ram is up
BZ = col3((1, 0, 0), (0, 0, -1), (0, 1, 0))
VX = col3((0, 0, -1), (1, 0, 0), (0, -1, 0))                        # liftarm upright (its length along y), holes along x
HX = col3((0, 1, 0), (-1, 0, 0), (0, 0, 1))                         # liftarm lying along z, holes along x

def bogie(xg, side, th):
    """one side car: hub on a 6x16 deck, four idle wheels, the hub's front outputs drive 40:24 a cross shaft with the pinion for the ground rack. th: pinion angle (deg)."""
    b = f'car{side}'; s = -1 if side == 'L' else 1; W = T(xg, 0, s*ZT); a = lambda n, p, c, M: add(f'bl{side}_{n}', p, c, W @ M, b)
    lcheck.RESTING[b] = 'rolls on the rails'
    a('deck', '3027', DBG, T(0, YB, 0)); a('hub', '26910', WHT, T(0, YH, 0) @ Q90)                                          # outputs at x 140, z -+60, y YB - 30
    for k, xa in enumerate((60.0, -120.0)):                                                                                # wheels, free on their axles
        for sz in (-1, 1):
            z = 30*sz; a(f'sup{k}{sz}_b', '3004', DBG, T(xa, YB + 8, z)); a(f'sup{k}{sz}_p', '3023', DBG, T(xa, YB + 32, z)); a(f'sup{k}{sz}_t', '3700', DBG, T(xa, YB + 40, z))
            Wm = np.eye(4); Wm[:3, 1] = (0, 1, 0); Wm[:3, 2] = (0, 0, -sz); Wm[:3, 0] = np.cross(Wm[:3, 1], Wm[:3, 2])
            a(f'wh{k}{sz}', '55423', BLK, T(xa, YB + 50, 51*sz) @ Wm)
        a(f'ax{k}', '3707', BLK, T(xa, YB + 50, 0) @ Q90)
    o = s                                                                                                                  # rack on the outer side
    for sz in (-1, 1):
        z = 30*sz; a(f'dsb{sz}', '3004', DBG, T(140, YB + 8, z)); a(f'dsp{sz}', '3023', DBG, T(140, YB + 32, z)); a(f'dst{sz}', '3700', DBG, T(140, YB + 40, z))
    a('out', '4519', BLK, T(140, YB - 30, 74*o) @ Q90 @ R('x', -th*24/40)); a('g40', '3649', LBG, T(140, YB - 30, 70*o) @ R('z', -th*24/40))
    a('shaft', '3737', BLK, T(140, YB + 50, 22*o) @ Q90 @ R('x', th)); a('g24', '3648b', LBG, T(140, YB + 50, 70*o) @ R('z', th)); a('g8', '3647', RED, T(140, YB + 50, 100*o) @ R('z', th + PHG))
    a('shb', '32123a', YEL, T(140, YB + 50, -45*o)); a('shc', '32123a', YEL, T(140, YB + 50, 45*o))
PHG = 0.0
def legs_beams(xg):
    """legs on the hubs and the two cross beams with their running rails"""
    b = 'carL'; a = lambda n, p, c, M, bb=b: add('bl_' + n, p, c, T(xg, 0, 0) @ M, bb)
    for s in (-1, 1):
        for i, xl in enumerate((-140.0, 140.0)):                                                                           # rear leg x -160 .. -120, front leg 100 .. 180
            for k in range(NLEG):
                y = YH - 24.0*(k + 1); c = BLU if k % 2 else DBU
                if k % 2 == 0:
                    for z in (-40, 0, 40): a(f'lg{s}{i}{k}_{z}', '3001' if i else '3003', c, T(xl, y, s*ZT + z))
                else:
                    for x in ((-20, 20) if i else (0,)): a(f'lg{s}{i}{k}_{x}', '2456', c, T(xl + x, y, s*ZT) @ Q90)
    for i, (xa, xb, xi) in enumerate(((-150.0, -130.0, -110.0), (170.0, 150.0, 130.0))):                                    # outer, inner row of the beam; row of the overhang
        for k in range(3):
            y = YU - 24.0*(k + 1); c = BLU if k % 2 else DBU; z = -ZL
            for j, n in enumerate((8, 8, 8, 8, 8, 4) if k % 2 == 0 else (4, 8, 8, 8, 8, 8)):
                a(f'bm{i}{k}{j}', '3007' if n == 8 else '3001', c, T((xa + xb)/2, y, z + 10*n) @ Q90); z += 20*n
        z = -ZL
        for j, n in enumerate((6, 8, 8, 8, 8, 6)):
            a(f'pi{i}{j}', '3034' if n == 8 else '3795', LBG, T((xb + xi)/2, YP, z + 10*n) @ Q90); a(f'po{i}{j}', '3460' if n == 8 else '3666', LBG, T(xa, YP, z + 10*n) @ Q90); z += 20*n
        for j in range(5):                                                                                                 # tiles bind the inner plates; wheels run on the overhang row
            for x, nm in ((xi, 'i'), (xb, 'm')): a(f'tl{i}{nm}{j}', '4162', YEL if nm == 'i' else DBG, T(x, YR, -ZL + 80 + 160*j) @ Q90)
        for x, nm in ((xi, 'i'), (xb, 'm')): a(f'tl{i}{nm}5', '2431', YEL if nm == 'i' else DBG, T(x, YR, ZL - 40) @ Q90)
        for j in range(11): a(f'rk{i}{j}', '3743' if i == 0 else '2431', LBG if i == 0 else DBG, T(xa, YR, -ZL + 40 + 80*j) @ Q90)
PHZ, PHY = 0.0, 1.8
RZ = 55.0                                                           # ram axis beside the carriage axis: radius of a 24T + 25 (kitst.drive)
FOOT = (110.0, 45.0)                                                # foot in the carriage's plan (x, z)
RK = col3((0, 1, 0), (0, 0, 1), (1, 0, 0))                          # rack upright: local x -> down, teeth towards -z
HUBUP = np.array([[1, 0, 0, 0], [0, 0, 1.0, 0], [0, -1, 0, 0], [0, 0, 0, 1]])     # hub upright: length down (outputs at the bottom), top face towards +z
def carriage(xg, zc, r):
    b = 'carr'; G = T(xg + XC, YO, zc); a = lambda n, p, c, M, bb=b: add('bc_' + n, p, c, G @ M, bb); f = lambda n, p, c, M: a('rm_' + n, p, c, T(0, r, 0) @ M, 'ramb')
    lcheck.RESTING[b] = 'runs on the cross beams'; lcheck.RESTING['ramb'] = 'slides in the carriage, held by the pinion'
    a('hub', '26910', WHT, T(0, -140, 66) @ HUBUP)
    for sx in (-1, 1):
        a(f'up{sx}', '32278', LBG, T(70*sx, -140, 0) @ VX)                                                                  # 15L beside the hub: four pins, the output axle in its last hole
        for y in (-280, -260, -240, -160): a(f'upp{sx}{y}', '2780', BLK, T(60*sx, y, 0))
        a(f'fr{sx}', '64178', RED, T(90*sx, -40, 20) @ HX)                                                                  # frame 5x11: holes at y -80 / 0, z -40, 0, 40, 80
        a(f'frp{sx}', '2780', BLK, T(80*sx, -80, 0))
    a('fr2', '64178', RED, T(150, -40, 20) @ HX)
    thz = -zc*360/64 + PHZ; thy = -r*360/192 + PHY                     # racks: 8 LDU a tooth
    a('outz', '3705', BLK, T(-84, 0, 0) @ R('x', thz), 'pinz'); a('pz', '3647', YEL, T(-110, 0, 0) @ R('x', thz) @ Q90, 'pinz')
    a('outy', '3706', BLK, T(104, 0, 0) @ R('x', thy), 'piny'); a('py', '3648b', YEL, T(110, 0, 0) @ R('x', thy) @ Q90, 'piny')
    for q in ('pinz', 'piny'): lcheck.RESTING[q] = 'on a hub output'
    for z in (-40, 80):                                                                                                    # wheels on the rails, hooks under them
        a(f'wxr{z}', '24316', BLK, T(-76, 0, z) @ np.diag([-1.0, 1, -1, 1])); a(f'whr{z}', '42610', LBG, T(-70, 0, z) @ Q90); a(f'hkr{z}', '6632', DBG, T(-55, 0, z) @ HK)
        a(f'hxr{z}', '3704', BLK, T(-60, 40, z)); a(f'hbr{z}', '3713', YEL, T(-70, 40, z) @ Q90);
        a(f'wxf{z}', '3706', BLK, T(129, 0, z)); a(f'whf{z}', '42610', LBG, T(170, 0, z) @ Q90); a(f'hkf{z}', '6632', DBG, T(105 if z > 0 else 130, 0, z) @ HK)
        a(f'hxf{z}', '3705', BLK, T(140, 40, z)); a(f'hbf{z}', '3713', YEL, T(170, 40, z) @ Q90); a(f'wbf{z}', '32123a', YEL, T(185, 0, z) @ Q90)
        if z < 0: a(f'ta{z}', '3706', BLK, T(120, -80, z))                                                                           # upper tie of the two front frames
        for x in (75, 165 if z < 0 else 175): a(f'tb{x}{z}', '32123a', YEL, T(x, -80, z) @ Q90, b if z < 0 else 'lever')
    # cage of the ram: two fixed pins on one side, on the other a wheel on a lever, half way between them, pulled against the ram by a rubber
    # band: no play (2 LDU between the pins would be 8 at the foot). The frames' faces hold it in x.
    import dock
    for y in (-80, 0): a(f'cp{y}', '3749', LBG, T(140, y, 40) @ AP)
    lv = T(0, -80, 80) @ R('x', LEV); L = lambda n, p, c, M: a('lv_' + n, p, c, lv @ M, 'lever'); lcheck.RESTING['lever'] = 'turns on its axle, pulled by the band'
    L('ax', '3706', BLK, T(120, 0, 0)); L('l1', '6632', RED, T(115, 0, 0) @ HK); L('l2', '6632', RED, T(165, 0, 0) @ HK)
    L('p1', '3749', LBG, T(120, 40, 0) @ AP); L('w', '42610', LBG, T(130, 40, 0) @ Q90); L('p2', '3749', LBG, T(180, 40, 0) @ AP)
    a('ba', '32556', LBG, T(170, -80, 0)); q0 = (lv @ np.array([190, 40, 0, 1]))[:3]; q1 = np.array([190, -80, 0.0]); u = q1 - q0; D = np.linalg.norm(u); u /= D
    M = np.eye(4); M[:3, 0] = u; M[:3, 2] = (1, 0, 0); M[:3, 1] = np.cross(M[:3, 2], M[:3, 0]); M[:3, 3] = q0
    a('band', dock.band_part(D, 6.0, 6.0), BLK, M, 'cband'); lcheck.RESTING['cband'] = 'rubber band round two pins'
    # ram: rack (x 110) and two beams end to end beside it (x 130), the foot below the rack
    y0 = -RY; f('rack', '18942', DBG, T(110, y0, RZ) @ RK)
    f('q1', '32278', LBG, T(130, y0 - 150, RZ) @ VX); f('q2', '32525', LBG, T(130, y0 + 110, RZ) @ VX)
    for y in (-110, -30, -10, 10, 30, 110): f(f'qp{y}', '2780', BLK, T(120, y0 + y, RZ))
    f('c0', '6541', DBG, T(110, y0 + 160, RZ) @ Q90); f('c1', '3024', DBG, T(110, y0 + 184, RZ)); f('c2', '3794b', DBG, T(110, y0 + 192, RZ) @ Q90); f('c3', '3700', DBG, T(110, y0 + 200, RZ) @ Q90)
    for y in (170, 210): f(f'cq{y}', '2780', BLK, T(120, y0 + y, RZ))
    f('c4', '3004', DBG, T(110, y0 + 224, RZ) @ Q90); 
    if not SHORT: f('c5', '3005', YEL, T(110, y0 + 248, FOOT[1]))
    for i in range(3): f(f'c{6 + i}', '3024', YEL, T(110, y0 + 272 + 8*i - SHORT, FOOT[1]))
SHORT = 0.0                                                         # 24: foot one brick shorter, for the wagon bench: carries over higher walls, does not reach the ground
FY = YO - RY + 296.0                                                # underside of the foot, ram up
LEV = -2.87                                                          # lever: wheel of radius 14 against the ram's edge at z 64
AP = np.diag([-1.0, 1, -1, 1])
HK = col3((0, 0, -1), (1, 0, 0), (0, 1, 0))                         # thin 3L link hanging down from its axle

# ---------------------------------------------------------------- the program: any structure of upright parts -> picks, places, presses
ZS = 240.0                                                          # lane of the parts train, inside the gantry
WPIT = 300 + 2*rails.ARM + 16
Y_NEST = -100.0                                                     # parts lie on the tiles of the wagons' decks
CELL = (-80.0, 80.0)                                                # two nests to a wagon
_BOX = {}
def box(part):
    """footprint (half x, half z), height and the stud positions of a brick-like part in its own frame"""
    if part not in _BOX:
        d = ldr.part(part); V = d['tris'].reshape(-1, 3); st = []
        for q in d['snaps']:
            if q['kind'] == 'cyl' and q['gender'] == 'M' and q['M'][1, 1] > .9 and abs(q['M'][1, 3]) < 1 and q['secs'][0][1] == 6.0: st.append((q['M'][0, 3], q['M'][2, 3]))
        k = V[:, 1] > 1
        lo, hi = V[k].min(0), V[k].max(0)
        if st: q = np.array(st); lo[[0, 2]] = q.min(0) - 10; hi[[0, 2]] = q.max(0) + 10          # (side studs don't count)
        _BOX[part] = (lo, hi, np.unique(np.round(np.array(st or [(0, 0)]), 1), axis=0))
    return _BOX[part]
def wbox(p):
    lo, hi, st = box(p['part']); C = np.array([[x, y, z, 1] for x in (lo[0], hi[0]) for y in (0, hi[1]) for z in (lo[2], hi[2])]) @ p['M'].T
    S = np.c_[st[:, 0], np.zeros(len(st)), st[:, 1], np.ones(len(st))] @ p['M'].T
    return C[:, :3].min(0), C[:, :3].max(0), S[:, [0, 2]]
def plan(parts):
    """list of steps: part, stud to grip (world x, z in the finished structure), press points (world x, z), nest offset"""
    B = [wbox(p) for p in parts]; order = sorted(range(len(parts)), key=lambda i: (-round(B[i][1][1]), -round(B[i][0][1]), round(B[i][0][0]/40), B[i][0][2])); out = []
    for n, i in enumerate(order):
        lo, hi, S = B[i]; c = (lo + hi)/2
        under = [(np.maximum(lo, B[j][0]), np.minimum(hi, B[j][1])) for j in order[:n] if abs(B[j][0][1] - hi[1]) < 3]
        under = [(a, b) for a, b in under if b[0] - a[0] > 8 and b[2] - a[2] > 8]
        if hi[1] > -1: under = [(lo, hi)]                            # on the baseplate
        if not under: raise ValueError(f"nothing under {parts[i]['name']}")
        inside = lambda q: any(a[0] - 1 < q[0] < b[0] + 1 and a[2] - 1 < q[1] < b[2] + 1 for a, b in under)
        G = [q for q in S if inside(q)] or list(S); g = min(G, key=lambda q: abs(q[0] - c[0]) + abs(q[1] - c[2]))
        pr = []                                                      # half a stud off along x (or z where the part is one stud long in x), every second stud
        X = np.arange(lo[0] + 20, hi[0] - 9, 40) if hi[0] - lo[0] > 30 else [c[0]]; Z = np.arange(lo[2] + 10, hi[2] - 9, 20) if hi[0] - lo[0] > 30 else np.arange(lo[2] + 20, hi[2] - 9, 40)
        if hi[0] - lo[0] <= 30 and hi[2] - lo[2] <= 30: Z = []
        for k, x in enumerate(X):
            for z in (Z if k % 2 == 0 else Z[::-1]):
                if inside((x, z)): pr.append((float(x), float(z)))
        lim = {}                                                    # how far the search spiral may go to each side: not into a neighbour that is already there
        for ax, o in ((0, 2), (2, 0)):
            for sg in (-1, 1):
                gap = [(B[j][0][ax] - hi[ax]) if sg > 0 else (lo[ax] - B[j][1][ax]) for j in order[:n] if min(hi[1], B[j][1][1]) - max(lo[1] - 4, B[j][0][1]) > .5 and min(hi[o], B[j][1][o]) - max(lo[o], B[j][0][o]) > .5]
                lim[ax, sg] = min([2.0] + [max(g_, 0.0) for g_ in gap if g_ > -3])
        out.append(dict(lim=lim, p=parts[i], lo=lo, hi=hi, grip=(float(g[0]), float(g[1])), press=pr, dg=(float(g[0] - c[0]), float(g[1] - c[2]))))
    return out
VX_, VZ_, VR_ = 260.0, 360.0, 420.0                                 # speeds, LDU / s (100, 145, 170 mm/s)
def slot(st, n): return st.get('slot') or divmod(n, 2)                  # wagon and nest of step n
def timeline(steps, x0):
    """keys (t, xg, zc, r, held step or None); parts train position keys (t, x of wagon 0); placed times"""
    K = [(0.0, x0, -200.0, 0.0, None)]; Tr = [(0.0, None)]; done = []
    def go(xf=None, zf=None, yf=None, held=None):
        t, xg, zc, r, _ = K[-1]; a = xg if xf is None else xf - XC - FOOT[0]; b = zc if zf is None else zf - FOOT[1]; c = r if yf is None else yf - FY
        dt = max(abs(a - xg)/VX_, abs(b - zc)/VZ_, abs(c - r)/VR_, 0.0); K.append((t + (dt + 0.12 if dt else 0.05), a, b, c, held))
    for n, st in enumerate(steps):
        gx, gz = st['grip']; top = st['lo'][1]; w, q = slot(st, n)
        cx, cz = nest(st, q); Tr.append((K[-1][0], gx - st['dg'][0] - cx + w*WPIT))                                  # the nest comes to where the part is needed: only the carriage moves
        go(xf=gx, zf=ZS + cz + st['dg'][1]); h = st['hi'][1] - st['lo'][1]
        go(yf=Y_NEST - h); K.append((K[-1][0] + 0.15,) + K[-1][1:4] + (n,)); go(yf=FY, held=n)
        go(xf=gx - st.get('slide', 0.0), zf=gz, held=n); go(yf=top - 4, held=n); q0 = K[-1]
        for j in range(1, 9 if 'slide' not in st else 1):                                        # on the stud tops: a small spiral until it drops (sim/stud_find.py: without it only 6 of 20 at 0.2 mm error)
            rr = 2.0*(j/8 if j < 8 else 0); L = st['lim']; K.append((q0[0] + 0.1*j, q0[1] + np.clip(rr*np.cos(2.4*j), -L[0, -1], L[0, 1]), q0[2] + np.clip(rr*np.sin(2.4*j), -L[2, -1], L[2, 1]), q0[3], n))
        go(yf=top, held=n)
        if 'slide' in st: go(xf=gx, held=n)                          # onto a smooth rail: pushed under two lips, they hold it down when the foot goes up
        K.append((K[-1][0] + 0.15,) + K[-1][1:4] + (None,)); done.append(K[-1][0])
        for x, z in st['press']:
            go(yf=top - 16); go(xf=x, zf=z); go(yf=top - 4)
        go(yf=FY)
    return K, Tr, done
def at(K, t):
    ts = [k[0] for k in K]; i = int(np.clip(np.searchsorted(ts, t, 'right') - 1, 0, len(K) - 2)); a, b = K[i], K[i + 1]
    u = np.clip((t - a[0])/max(b[0] - a[0], 1e-9), 0, 1); u = 0.5 - 0.5*np.cos(np.pi*u)
    return [a[k] + (b[k] - a[k])*u for k in (1, 2, 3)] + [a[4] if t < b[0] else b[4]]

# ---------------------------------------------------------------- the scene: a section of the track-unit line's guide wall (tline.guide_wall)
def target():
    import tline
    keep = list(P); P.clear(); tline.guide_wall('A', (0.0, 10.0, 2)); W = [dict(p) for p in P]; P.clear(); P.extend(keep)
    G = T(-170.0, 0, -170.0) @ R('y', 90)                           # length along the tracks (x -160 .. 160), rail towards the left track
    out = []
    for p in W:
        if p['M'][1, 1] < .99: continue                             # the rail's upright tiles are not the bricklayer's job
        q = dict(p); q['M'] = G @ p['M']; q['name'] = 'w_' + p['name'][4:]; q['body'] = 'wall'; q['col'] = 25 if p['col'] == DBG else 19; out.append(q)
    return out
_S = {}
def scene():
    if not _S:
        W = target(); lo = np.min([wbox(p)[0] for p in W], 0); hi = np.max([wbox(p)[1] for p in W], 0); _S['ext'] = (lo, hi)
        s = plan(W); _S['steps'] = s; _S['K'], _S['Tr'], _S['done'] = timeline(s, 0.0); K = _S['K']
        # the train rests from the start of a pick until the part is lifted, then brings the next nest
        lift = [next(k[0] for k in K if k[4] == n) + 0.6 for n in range(len(s))]; tk = [(0.0, _S['Tr'][1][1])]
        for n in range(len(s)): t0, x = _S['Tr'][n + 1]; tk += [(max(t0, tk[-1][0] + .01), x), (lift[n], x)]
        _S['tk'] = tk; _S['DUR'] = K[-1][0]
    return _S
def train_x(t):
    tk = scene()['tk']; ts = [a for a, _ in tk]; i = int(np.clip(np.searchsorted(ts, t, 'right') - 1, 0, len(tk) - 1))
    if i == len(tk) - 1: return tk[-1][1]
    (a, x), (b, y) = tk[i], tk[i + 1]; u = np.clip((t - a)/(b - a), 0, 1); return x + (y - x)*(0.5 - 0.5*np.cos(np.pi*u))
def nest(st, q):
    """centre of the part on its wagon (x, z): edges on the deck's stud grid"""
    s = st['hi'] - st['lo']; return (CELL[q] if q < 2 else 0.0) + (10 if round(s[0]/20) % 2 else 0), (10 if round(s[2]/20) % 2 else 0) + st.get('nz', 0.0)
def wagon(w, x, t):
    S = scene(); b = f'pw{w}'; a = lambda n, p, c, M: add(f'pw{w}_{n}', p, c, T(x, 0, ZS) @ M, b); lcheck.RESTING[b] = 'rolls on the rails'
    a('deck', '3027', LBG, T(0, -92, 0)); rails.wagon_wheels(x, ZS, b, f'pw{w}')
    used = set(); foot = []
    here = [(n, st, slot(st, n)[1]) for n, st in enumerate(S['steps']) if slot(st, n)[0] == w]
    for n, st, q in here:
            h = (st['hi'] - st['lo'])[[0, 2]]/2; c = nest(st, q); foot.append((c[0] - h[0], c[0] + h[0], c[1] - h[1], c[1] + h[1]))
    for n, st, q in here:
        cx, cz = nest(st, q); hx, hz = (st['hi'] - st['lo'])[[0, 2]]/2
        def stud(i, x_, z_, part, y, c=DBG):
            k = (round(x_), round(z_))
            if abs(z_) > 55 or abs(x_) > 155 or k in used or (part == '3024' and any(a_ < x_ < b_ and c_ < z_ < d_ for a_, b_, c_, d_ in foot)): return
            used.add(k); [a(f'n{q}_{i}_{j}', part, c, T(x_, y - 8*j, z_)) for j in range(1 if part == '3070b' else 2)]
        gx, gz = cx + st['dg'][0], cz + st['dg'][1]
        for i, (u, v) in enumerate(((cx - hx + 10, cz - hz + 10), (cx + hx - 10, cz + hz - 10), (cx - hx + 10, cz + hz - 10), (cx + hx - 10, cz - hz + 10), (gx, gz))): stud(f't{i}', u, max(min(v, 50), -50), '3070b', -100)
        m = lambda c, h: c + (0 if round(h/10) % 2 else 10)          # a stud row near the middle of the side
        for i, (u, v) in enumerate(((cx - hx - 10, m(cz, hz)), (cx + hx + 10, m(cz, hz)), (m(cx, hx), cz - hz - 10), (m(cx, hx), cz + hz + 10))): stud(f'f{i}', u, v, '3024', -100, YEL)
def static():
    for z, L in ((-ZT, 'LL'), (ZT, 'LR'), (ZS, 'LS')): rails.STRAIGHT[L] = ((-960.0, z), (1.0, 0.0), 6*rails.SEG)
    taken = set()
    import stops
    for s in (-1, 1): stops.reserve(taken, -1000, 1000, s*500 - 10, s*500 + 10)
    stops.reserve(taken, -1000, 1000, -290, 130)
    for L in ('LL', 'LR', 'LS'): rails.track(L); rails.tiles(L, taken)
    for s in (-1, 1):
        for i in range(-3, 3):
            x = 160.0*i + 80
            add(f'rk{s}_{i}b', '3008', LBG, T(x, -24, s*500)); add(f'rk{s}_{i}p', '3460', DBG, T(x, -32, s*500))
            for d in (-40, 40): add(f'rk{s}_{i}r{d}', '3743', YEL, T(x + d, -40, s*500))
    for i in range(-2, 2):
        for j in range(-1, 1): add(f'bp{i}_{j}', '3811', (LBG, 288)[0], T(640*i + 320, 0, 640*j + 330))
PHX = 21.0
def build(t):
    S = scene(); P.clear(); xg, zc, r, held = at(S['K'], t)
    static(); th = xg*360/64 + PHX; bogie(xg, 'L', th); bogie(xg, 'R', th); legs_beams(xg); carriage(xg, zc, r); x0 = train_x(t)
    for w in range(max(slot(st, n)[0] for n, st in enumerate(S['steps'])) + 1):
        x = x0 - w*WPIT
        if abs(x - xg) < 620: wagon(w, x, t)
    fx, fz = xg + XC + FOOT[0], zc + FOOT[1]; fy = FY + r
    for n, st in enumerate(S['steps']):
        q = dict(st['p']); c = (st['lo'] + st['hi'])/2
        if held == n: D = (fx - st['grip'][0], fy - st['lo'][1], fz - st['grip'][1]); q['body'] = 'held'
        elif t >= S['done'][n] - 1e-6: D = (0, 0, 0)
        else:
            w, k = slot(st, n); x = x0 - w*WPIT; cx, cz = nest(st, k); D = (x + cx - c[0], Y_NEST - st['hi'][1], ZS + cz - c[2]); q['body'] = f'load{n}'; lcheck.RESTING[q['body']] = 'lies loose in its nest'
            if abs(x - xg) > 620: continue
        q['M'] = T(*D) @ st['p']['M']; P.append(q)
    return P
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 24; k0, k1 = (int(sys.argv[2]), int(sys.argv[3])) if len(sys.argv) > 3 else (0, N); D = scene()['DUR']
    print('steps', len(scene()['steps']), 'duration %.0f s' % D); bad = 0
    for i in range(k0, k1):
        t = D*(i + .5)/N; q = lcheck.run(build(t), verbose=False); c = [a[:3] for a in q['clashes']]; u = [x for x in q['unconnected'] if 'frame' not in x and 'load' not in x and ' trk' not in x and 'body wall' not in x]
        bad += bool(c or q['bad_fits'] or u)
        if c or q['bad_fits'] or u: print(f'{t:.2f}', len(P), c[:8], q['bad_fits'][:3], u[:3], flush=True)
    print('time points with a fault:', bad, 'of', k1 - k0)
