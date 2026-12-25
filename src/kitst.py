"""Kit press: builds the builder robot's two shoulder kits (motor kit, sensor kit) from their parts, on the kit wagons' lead-in.

Canonical frame = the port station's kit frame (periph.kit with G = identity: brick centre x 160, lane K at z 260, wagon sx 80,
y down, ground 0); `place` maps it to the waiting stop of the kit wagon. Side B is the mirror image (built as side A, z -> -z).

  parts train : lane N, three wagons; every part stands free on smooth tiles between low fences. No studs in the nests: a wagon weighs 0.5 - 0.7 N,
                pulling a part off two studs would lift it off the rails (sim/grip.py)
  ram         : head on two 16L guide axles and a 1x14 gear rack; pinion 20T, 24T : 8T from a Move Hub on top of the tower
  stacking    : top part first. The device's nest comes loaded from outside: device, cable tray, folded cable, clamp feet and clamp covers lie loose on
                each other. The ram comes down, closes all these joints with one push, and its feet hold the tray by four free studs. Then it dips
                onto the next part: its clutch takes the part along. Every dip presses against the wagon deck.
  transfer    : the wagon's fork (periph.carrier) is pushed in by a paddle: its two guide axles enter the brick's free holes and the shoe slides
                under the plug. The ram goes up; the kit cannot follow, its shoulders stand against four fixed stripper posts under the beams, so the
                feet are pulled off its studs and the kit stays on the fork. The fork's rubber band takes the kit back.
Geometry is clash-checked; press and holding forces are estimates, not tested.
"""
import numpy as np
import asm2, rails, periph, lcheck
from asm2 import T, R, col3, add, P, Y0, LBG, DBG, BLK, WHT, RED, YEL, BLU, ORG
PXa = R('y', 90)                                   # 90 deg about the vertical: parts whose long side runs along z
HOLE_X = R('y', 90)                                # Technic brick 1xN along z (holes along x)
AXV = col3((0, 1, 0), (1, 0, 0), (0, 0, -1))       # axle vertical (local x along y)
AXX = np.eye(4)                                    # axle along x
KX = 2720.0; C0 = 1490.0                           # world x of the K lead-in; world z = canonical x + C0
LANE_N = 100.0
GRIP = {'motor': (160.0, 140.0), 'sensor': (100.0, 80.0)}      # ram axis over the tray's free studs
FEET = {'motor': [('3005', 30.0, -30.0), ('3005', -30.0, 30.0)], 'sensor': [('3004', 0.0, z) for z in (-30.0, 30.0)]}
STAGES = {'motor': ['device', 'plate2', 'plate', 'brick'], 'sensor': ['device', 'riser', 'plate2', 'plate', 'brick']}
H = {'device': 72.0, 'riser': 24.0, 'plate2': 8.0, 'plate': 8.0, 'brick': 24.0}
YB = {'brick': Y0 + 14, 'plate': Y0 - 10, 'plate2': Y0 - 18, 'riser': Y0 - 26}          # undersides in the finished kit
Y_NEST = -100.0                                    # parts lie on the deck's tiles (the device one plate higher: its plug hangs low)
DEV = 3                                            # the device's nest stands this many plates higher still: on its way in the motor passes over the pin press's stop (stops.pin_stop)
def ynest(stage): return Y_NEST - (8 + 8*DEV if stage == 'device' else 0)
UP = 32.0                                          # ram lift that clears the cable fold when the kit leaves sideways
def ybot(kind, stage): return YB[stage] if stage != 'device' else (Y0 - 26 if kind == 'motor' else Y0 - 50)

# ---------------------------------------------------------------- press
def tower(a, xg, zg):
    ty = min(zg - 100.0, 0.0)                          # the towers stay behind the parts lane; the beams reach further out where needed
    """a(name, part, colour, M, body): four beams cantilevered from two brick towers behind the parts lane, bearings, drive hub."""
    dx = xg - 140.0; dz = zg - 100.0
    b = lambda n, p, c, M, body='frame': a(n, p, c, T(dx, 0, dz) @ M, body)
    for zc in (-60.0 + ty - dz, -200.0 + ty - dz):
        for k in range(20):
            if k % 4 == 3: b(f'tw{zc:.0f}_{k}', '3006', DBG, T(140, -24*(k + 1), zc))                  # 2x10 bricks tie the halves
            else:
                for x in (80.0, 200.0): b(f'tw{zc:.0f}_{k}_{x:.0f}', '3001', LBG if k % 2 else DBG, T(x, -24*(k + 1), zc))
    for x in (50.0, 110.0, 170.0, 230.0):
        b(f'bm{x:.0f}', '3703', ORG, T(x, -504, 0) @ HOLE_X); rl = 80.0 + dz - ty; b(f'bmr{x:.0f}', {80: '3701', 120: '3894'}[round(rl)], ORG, T(x, -504, -160 - rl/2) @ HOLE_X)
        b(f'bmu{x:.0f}', '3701', ORG, T(x, -528, 120) @ HOLE_X)
    for x in (80.0, 200.0):
        b(f'brL{x:.0f}', '3709b', YEL, T(x + (20 if x > 140 else 0), -480, 100)); b(f'brU{x:.0f}', '3709b', YEL, T(x, -536, 100))
    for x in (110.0, 170.0, 230.0):                                                                   # columns: bearings of the middle shaft, hub seat
        for z in ((60.0, -100.0, -220.0) if x < 200 else (60.0,)):
            for k in range(2): b(f'cl{x:.0f}_{z:.0f}_{k}', '3023', DBG, T(x, -512 - 8*k, z) @ PXa)
            b(f'clt{x:.0f}_{z:.0f}', '3700', YEL, T(x, -544, z) @ HOLE_X)
    strippers(a, xg)
    b('hub', '26910', WHT, T(140, -640, -80))                                                         # output (+x) at y -574, z 60
POSTS = {'motor': [('3666', 80.0, 170.0, [(50.0, 10.0, -392.0), (110.0, 10.0, -392.0)]), ('3710', 60.0, 110.0, [(50.0, -10.0, -392.0)]),
                   ('3710', 100.0, 70.0, [(90.0, -10.0, -280.0)]), ('3710', 220.0, 70.0, [(230.0, -10.0, -280.0)])],
         'sensor': [('3710', 40.0, 50.0, [(50.0, -10.0, -392.0)]), ('3710', 40.0, 110.0, [(50.0, 10.0, -392.0)]), ('3023', 220.0, 90.0, [(230.0, 0.0, -280.0)])]}
def strippers(a, xg):
    """fixed posts that hang from the beams and end on stud tops of the raised kit, all around the ram's feet: plate under the beams (part, x, z), then per
    post x, its shift in z (0: 10 in x instead) and the y of the stud tops. A jumper at the top shifts the post by half a stud, so its end meets the studs with its wall and
    cannot clutch them. They stand on the clamp covers and on the free edge of the shoulder plate: nothing higher passes there when the kit leaves."""
    n = 0
    for pt, xp, z, posts in POSTS['motor' if xg > 130 else 'sensor']:
        y0 = -472.0 if pt == '3023' else -480.0; a(f'sp{n}p', pt, DBG, T(xp, y0, z))                      # (3023: under the bearing plate, which fills the layer above)
        for x, dz, y1 in posts:
            y = y0 + 8; a(f'sp{n}j', '3794b', RED, T(x, y, z) @ (PXa if dz else np.eye(4))); y += 8; k = 0; x += 0 if dz else 10
            while y1 - y >= 24: a(f'sp{n}_{k}', '3005', ORG if k % 2 else YEL, T(x, y, z + dz)); y += 24; k += 1
            while y1 - y >= 8: a(f'sp{n}_{k}', '3024', DBG, T(x, y, z + dz)); y += 8; k += 1
            assert abs(y - y1) < 1e-6, (n, y); n += 1
def ram(a, xg, zg, r):
    """r: ram travel, 0 = kit at the transfer height, + = down."""
    dx = xg - 140.0; dz = zg - 100.0; q = lambda n, p, c, M: a('rm_' + n, p, c, T(dx, r, dz) @ M, 'qram')
    yt = periph.Y_TRAY
    for i, (pt, x, z) in enumerate(FEET['motor' if zg > 100 else 'sensor']):
        for k in range(2): q(f'ft{i}_{k}', pt, RED if k == 0 else DBG, T(140 + x, yt - 24*(k + 1), 100 + z))
    mot = zg > 100
    if mot: q('hc', '3709b', DBG, T(60, yt - 56, 100))                                                # reaches over the two clamp covers
    for i, (x, z) in enumerate(((50, 90), (90, 70)) if mot else ((110, 90), (170, 110))):             # one stud on each cover: closes the clamps
        for k in range(2):
            if mot and i == 1 and k == 0:                                                             # plate over the cover's stud and a third foot
                q('cp1_0', '3023', RED, T(100, yt - 48, 70)); q('ft2_1', '3024', DBG, T(110, yt - 40, 70)); q('ft2_2', '3024', DBG, T(110, yt - 32, 70)); q('ft2_0', '3005', RED, T(110, yt - 24, 70))
            else: q(f'cp{i}_{k}', '3024', RED, T(x, yt - 48 + 8*k, z))
    q('hp', '3031', DBG, T(140, yt - 56, 100)); q('hb', '3738', YEL, T(140, yt - 64, 100))
    for x in (130.0, 170.0): q(f'mb{x:.0f}', '32000', DBG, T(x, yt - 88, 100) @ HOLE_X)
    yh = yt - 78                                                                                      # rack's end holes
    q('rack', '18942', LBG, T(150, yh - 130, 110) @ col3((0, -1, 0), (0, 0, 1), (-1, 0, 0)))          # local x up, teeth to -z
    q('rp1', '3705', BLK, T(150, yh, 90)); q('rp0', '3705', BLK, T(150, yh, 110))
    for x in (80.0, 200.0):
        lo = 8.0 if mot and x < 100 else 0.0
        q(f'gd{x:.0f}', '50451', BLK, T(x, yt - 206 + lo, 100) @ AXV)                                 # 16L: y yt-46 .. yt-366
        q(f'gb{x:.0f}a', '32123a', YEL, T(x, yt - 51 + lo, 100) @ R('x', 90)); q(f'gb{x:.0f}b', '32123a', YEL, T(x, yt - 73, 100) @ R('x', 90))
def drive(a, xg, zg, r):
    dx = xg - 140.0; dz = zg - 100.0; G = T(dx, 0, dz)
    th = r*360/160*DSGN + PH20                                                                        # 20T on the rack: 8 LDU a tooth
    a('pax', '3737', BLK, G @ T(192, -494, 60) @ R('x', th), 'qpin')                                  # 10L: 92 .. 292
    a('p20', '32269', LBG, G @ T(150, -494, 60) @ R('x', th) @ R('y', 90), 'qpin'); a('p24', '3648b', LBG, G @ T(280, -494, 60) @ R('x', th) @ R('y', 90), 'qpin')
    for x in (135.0, 205.0): a(f'pb{x:.0f}', '32123a', YEL, G @ T(x, -494, 60) @ R('y', 90), 'qpin')
    t2 = -3*th + PH8                                                                                  # middle shaft: 24T from the hub, 8T to the pinion
    a('max', '44294', LBG, G @ T(222, -534, 60) @ R('x', t2), 'qmid')
    a('m24', '3648b', LBG, G @ T(250, -534, 60) @ R('x', t2) @ R('y', 90), 'qmid'); a('m8', '3647', LBG, G @ T(280, -534, 60) @ R('x', t2) @ R('y', 90), 'qmid')
    a('mb', '32123a', YEL, G @ T(205, -534, 60) @ R('y', 90), 'qmid')
    t3 = -3*t2 + PH3
    a('dax', '3705', BLK, G @ T(220, -574, 60) @ R('x', t3), 'qdrv'); a('d8', '3647', LBG, G @ T(250, -574, 60) @ R('x', t3) @ R('y', 90), 'qdrv')
DSGN, PH20, PH8, PH3 = -1.0, 4.0, 22.0, 22.0          # rack drives the 20T; tooth phases found by scanning

# ---------------------------------------------------------------- kit pieces
def pieces(side, kind, stages, dy=0.0, dx=0.0, body='qkit', tag='', pins=True, gap=0.0):
    """the kit parts of the given stages, shifted down by dy; everything of the device stage hangs together.
    gap: the ram still has this far to go until the loose joints of the device stage are closed (LOOSE each: tray, clamp feet, clamp covers)."""
    n0 = len(P); periph.kit(side, kind, T(dx, dy, 0), body, pre='tmpk')
    new = P[n0:]; del P[n0:]
    for p in new:
        n = p['name'].split('_', 1)[1]
        st = 'brick' if n == 'brick' or n.startswith('pin') else n if n in ('plate', 'plate2', 'riser') else 'device'
        up = LOOSE*(3 if n.startswith('clc') else 2 if n.startswith('clw') else 1 if n.startswith(('tray', 'cable')) or p['part'].startswith('~') else 0)
        if st not in stages or (n.startswith('pin') and not pins): continue
        q = dict(p, name=f'{tag}k_{n}')
        if min(up, gap) > 0: q['M'] = T(0, -min(up, gap), 0) @ q['M']
        if 'ends' in p: q['ends'] = tuple(f"{tag}k_{e.split('_', 1)[1]}" for e in p['ends'])
        P.append(q)

# ---------------------------------------------------------------- parts train: nests on 6x16 decks (canonical, item under the ram)
# wagon -> [(stage, item offset along the lane)], cx = wagon centre when the item with offset 0 stands under the ram
WAG = {'motor': [(80.0, [('device', 0.0)]), (240.0, [('plate2', 0.0), ('plate', 160.0)]), (160.0, [('brick', 0.0)])],
       'sensor': [(80.0, [('device', 0.0)]), (240.0, [('riser', 0.0), ('plate2', 160.0)]), (240.0, [('plate', 0.0), ('brick', 160.0)])]}
WP = 300 + 2*rails.ARM + 16                         # coupled wagon pitch
# footprint of every part on its nest (z0, z1, x0, x1)
FOOTP = {'motor': {'device': (100, 220, 120, 200), 'plate2': (60, 140, 80, 240), 'plate': (60, 80, 80, 240), 'brick': (60, 80, 80, 240)},
         'sensor': {'device': (60, 100, 120, 200), 'riser': (60, 100, 120, 200), 'plate2': (60, 100, 80, 240), 'plate': (60, 80, 80, 240), 'brick': (60, 80, 80, 240)}}
LOOSE = 4.0                                         # a part laid loose on another one stands on its stud tops until the ram comes
def stop_x(kind, stage):
    """canonical x of wagon 0's centre when `stage` lies under the ram (the train runs towards -x)."""
    for i, (cx, items) in enumerate(WAG[kind]):
        for s, off in items:
            if s == stage: return cx - off - i*WP
def wagon(side, kind, i, sx, full, pinned=True, gap=99.0):
    """deck i at canonical x sx; full: stages still lying in their nests."""
    n0 = len(P); tag = side + 'kq_'; sxe, sx = sx, float(round(sx))
    cx, items = WAG[kind][i]; b = f'qwag{side}{i}'
    a = lambda n, p, c, M: add(f'{tag}n{i}_{n}', p, c, M, b)
    lcheck.RESTING.setdefault(b, 'rolls on the rails')
    a('deck', '3027', LBG, T(sx, -92, LANE_N))
    cells = {(sx - 150 + 20*u, LANE_N - 50 + 20*v) for u in range(16) for v in range(6)}
    fences = set(); floor = set()                       # nothing holds the parts but low fences beside them (cells of the deck)
    for s, off in items:
        X = lambda x: round(x + sx - cx + off)
        z0, z1, x0, x1 = FOOTP[kind][s]
        if s == 'device': floor |= {(X(x), z) for x in np.arange(x0 + 10, x1, 20) for z in np.arange(z0 + 10, min(z1, 160), 20)}      # stands one plate higher: its plug hangs low
        xs = (x0 + 30, x1 - 30) if s != 'brick' else (210, 230)                                      # the pins go in from this side (pinst.py)
        if s != 'brick' and any(q[0] == 'brick' for q in items): xs = (x0 + 30, x1 - 50)              # room for the pin press beside it
        fences |= {(X(x), z0 - 10.0) for x in xs} | ({(X(x), z1 + 10.0) for x in xs} if s != 'brick' else set())
        if len(items) == 1 or x1 - x0 < 100: fences |= {(X(x), z) for x in (x0 - 10, x1 + 10) for z in (z0 + 10.0,)}
    fences = {(x, z) for x, z in fences if (x, z) in {(round(a_), b_) for a_, b_ in cells}}
    post = {(round(X(x)), z) for x in (70, 90) for z in ((110.0, 130.0) if kind == 'motor' else (70.0, 90.0))} if i == 0 else set()     # post under the tray's free end
    wall = {(round(x + sx - cx + off), z) for s, off in items if s == 'brick' for x in range(90, 240, 20) for z in (90, 110, 130, 150)}
    if wall:                                            # smooth-topped wall behind the brick: takes the push of the pin press (pinst.py)
        xw = np.mean([w[0] for w in wall])
        for k in range(3): a(f'bw{k}', '3035', DBG, T(xw, -100 - 8*k, 120))                     # out to the deck's edge, where the ground stop stands (stops.pin_stop)
        for z in (90, 110, 130, 150): a(f'bw3_{z}', '4162', DBG, T(xw, -124, z))
    flat = {(round(x), round(z)) for x, z in cells} - fences - floor - wall - {(round(x), round(z)) for x, z in post}
    if post:
        xw, zw = np.mean([q[0] for q in post]), np.mean([q[1] for q in post]); y = -92.0; k = 0; top = periph.Y_TRAY + 8 + ynest('device') - ybot(kind, 'device')
        while y - 24 > top + 8: a(f'po{k}', '3003', ORG if k % 2 else DBG, T(xw, y - 24, zw)); y -= 24; k += 1
        while y - 8 > top + 1: a(f'po{k}', '3022', DBG, T(xw, y - 8, zw)); y -= 8; k += 1
        a('pot', '3068b', DBG, T(xw, y - 8, zw)); assert abs(y - 8 - top) < 1e-6, (y, top)
    import chainst
    k = 0
    for run in chainst._row_runs({(z, x) for x, z in flat}, 1):                       # tiles along the deck
        n = 0
        while n < len(run):
            m = next(q for q in (8, 6, 4, 3, 2, 1) if len(run) - n >= q); seg = run[n:n + m]; n += m
            a(f't{k}', {8: '4162', 6: '6636', 4: '2431', 3: '63864', 2: '3069b', 1: '3070b'}[m], DBG, T(np.mean([c[1] for c in seg]), -100, seg[0][0])); k += 1
    for x, z in sorted(floor):
        for q in range(1 + DEV): a(f'u{x}_{z}' + (f'_{q}' if q else ''), '3024', RED, T(x, -100 - 8*q, z))
        a(f'v{x}_{z}', '3070b', DBG, T(x, -108 - 8*DEV, z))
    for x, z in sorted(fences - floor):
        h = 2 + DEV if i == 0 else 1
        for q in range(h): a(f'f{x}_{z}_{q}', '3024', YEL, T(x, -100 - 8*q, z))
        a(f'ft{x}_{z}', '3070b', YEL, T(x, -100 - 8*h, z))
    for p in P[n0:]: p['M'] = T(sxe - sx, 0, 0) @ p['M']
    sx = sxe
    if side == 'B': mirror(n0)
    for s, off in items:
        if s in full:
            pieces(side, kind, [s], dy=ynest(s) - ybot(kind, s), dx=sx - cx + off, body=f'qpart{side}_{s}', tag=f'{tag}{s}_', pins=pinned, gap=gap)
        lcheck.RESTING.setdefault(f'qpart{side}_{s}', 'stands free between its fences')
MIR = np.diag([1.0, 1.0, -1.0, 1.0]); _FL = {}
def _flip(part):
    if part not in _FL:
        import tline; _FL[part] = tline._bflip(part)
    return _FL[part]
def mirror(n0):
    """side A geometry -> side B (parts lopsided along their z get an extra half turn, see tline._bflip)."""
    for p in P[n0:]:
        p['M'] = MIR @ p['M'] @ MIR
        if 'kq_' in p['name'] and _flip(p['part']): p['M'] = p['M'] @ R('y', 180)

# ---------------------------------------------------------------- sequence (w: seconds after the empty kit wagon is back)
def _ez(x): return 0.5 - 0.5*np.cos(np.pi*np.clip(x, 0, 1))
# the kit wagon arrives past the press and waits ahead: its plug shoe could not pass a hanging motor kit. When the kit hangs ready it backs in.
T_BACKIN = (18.0, 19.8)
T_FORK, T_REL, T_BACK = (19.8, 21.0), (21.0, 21.7), (21.7, 22.8)           # fork in, ram up, fork (with the kit) back
T0 = 22.9; T_COME = 2.0; T_STACK = 54.0; T_DIP, T_LIFT, T_STEP = 0.62, 0.62, 0.85            # the work for the next robot starts when the wagon has left
T_ON = (22.8, 25.0); GO_ON = 900.0                                          # and ahead again, waiting for the next robot
T_GIVE = 7.8                                                               # the robot has taken the kit this long before the wagon is back here
REST = 824.0                                                               # the empty train backs off this far to be restocked
def r_on(kind, stage):
    """ram travel at which the stack touches the part `stage` lying in its nest: its underside meets the part's top."""
    if stage == 'device': return ynest(stage) - ybot(kind, 'device')
    above = STAGES[kind][STAGES[kind].index(stage) - 1]
    return (Y_NEST - H[stage]) - ybot(kind, above)
OUT = 2000.0                                                               # so far behind its resting place the train is out of sight behind the gate
T_BACKN = (74.0, 77.6)
def schedule(kind):
    """[(t0, t1, what, a, b)]: train position (x of wagon 0) and ram travel, t = 22.9 .. 77.9 (runs over the end of the cycle)."""
    ev = []; t = T_STACK; S = STAGES[kind]; far = stop_x(kind, 'device') + REST; r = -UP
    def ram(b, d=T_DIP):
        nonlocal t, r; ev.append((t, t + d, 'ram', r, b)); t += d; r = b
    def go(x, d=T_STEP):
        nonlocal t, xt; ev.append((t, t + d, 'train', xt, x)); t += d; xt = x
    xt = far; go(stop_x(kind, 'device'), T_COME)                        # not earlier: the empty kit wagon has to come past
    for i, s in enumerate(S):
        ram(r_on(kind, s)); ev.append((t, t, 'take', s, None)); nx = S[i + 1] if i + 1 < len(S) else None
        ram(r_on(kind, nx) - (64.0 + 8*DEV if s == 'device' else 40.0) if nx else 0.0, T_LIFT*(1 if nx else 1.6))       # the plug hangs low: over the tray's post
        if nx: go(stop_x(kind, nx))
    go(far + OUT, 3.4); ev.append((t, t, 'reload', None, None)); t = max(t + .2, T_BACKN[0]); go(far, T_BACKN[1] - t)       # out through the gate, back with new parts
    return ev
_SCH = {}
def state(kind, w, tot=55.0):
    w = w % tot
    if kind not in _SCH: _SCH[kind] = schedule(kind)
    ev = _SCH[kind]; far = ev[0][3]; ramp = lambda ab: _ez((w - ab[0])/(ab[1] - ab[0])); t = w if w >= T0 else w + tot
    allp = set(STAGES[kind])
    st = dict(kind=kind, train=far, r=-UP, held=[], nests=set(allp), theta=TH_REST)
    for t0, t1, what, a, b in ev:
        if t < t0: break
        if what == 'take':
            st['nests'] = st['nests'] - {a}; st['held'] = st['held'] + [a]
        elif what == 'reload': st['nests'] = set(allp)
        else: st['train' if what == 'train' else 'r'] = a + (b - a)*_ez((t - t0)/(t1 - t0)) if t1 > t0 else b
    st['gap'] = max(0.0, r_on(kind, 'device') - st['r'])                # how far the ram is above the point where the device's loose joints are closed
    st['theta'] = TH_REST*(1 - ramp(T_FORK)) if w < T_REL[1] else TH_REST*ramp(T_BACK)
    if T_REL[0] <= w < T0: st.update(held=[], r=-UP*ramp(T_REL))
    import pinst; st['pin'] = pinst.state(w, tot); st['pin']['pinned'] |= w < next(e[0] for e in ev if e[2] == 'reload') - tot              # pinned bricks are used up by the stacking, new ones come with the reload
    st['on_wagon'] = T_REL[0] <= w < tot - T_GIVE
    st['e'] = fork_e(st['theta']); st['ahead'] = GO_ON*(1 - ramp(T_BACKIN) + ramp(T_ON))
    return st
ZMQ = 600.0; TH_REST = None
def fork_e(theta): return float(np.clip(asm2.face_z(theta, ZMQ, periph.RCK) - 10.0 - 400.0, 0, periph.TRK))
def _rest():
    from scipy.optimize import brentq
    return brentq(lambda th: asm2.face_z(th, ZMQ, periph.RCK) - 525.0, 0.5, np.pi)
TH_REST = _rest()

def paddle(a, theta):
    """like the port-station paddle, its walls half a stud nearer (jumpers): this lane's stud grid is shifted by half a stud."""
    zf = asm2.face_z(theta, ZMQ, periph.RCK)
    a('qpd_pl', '4282', DBG, T(80, -240, zf + 20))
    for x in (-70, -30, 10, 50, 110, 150, 190, 230): a(f'qpd_j{x}', '3794b', DBG, T(x, -248, zf + 20) @ PXa)
    a('qpd_w', '2465', RED, T(80, -272, zf + 20 - 0))

def build_canon(side, st):
    """press, hanging stack and fork pusher in the canonical frame (side B: mirrored)."""
    n0 = len(P); xg, zg = GRIP[st['kind']]; a = lambda n, p, c, M, b='frame': add(f'{side}kq_{n}', p, c, M, b if b == 'frame' else b + side)
    tower(a, xg, zg); ram(a, xg, zg, st['r']); drive(a, xg, zg, st['r'])
    paddle(lambda n, p, c, M: add(f'{side}kq_{n}', p, c, M, f'pusherQ{side}'), st['theta'])
    asm2.pusher('A', st['theta'], XM=80, ZM=ZMQ, tag=f'Q{side}', riser=False, rc=periph.RCK)
    for p in P[n0:]:
        if p['body'].endswith(f'Q{side}A'): p['body'] = p['body'][:-1]
    if side == 'B': mirror(n0)
    for b, why in (('qram', 'slides on its two guide axles'), ('qpin', 'pinion axle, turns in the beams'), ('qdrv', 'on the hub output'),
                   ('qmid', 'middle shaft, turns in its columns'), ('qkit', 'held by the ram head')): lcheck.RESTING[b + side] = why
    if st['held']: pieces(side, st['kind'], st['held'], dy=st['r'], body='qkit' + side, tag=f'{side}kq_h_')

# ---------------------------------------------------------------- the station in the line
from rails import SEG
rails.DRIVE_SIDE.update(NA=-1, NB=1)
rails.LANE_XJ.update(KA=KX - rails.RC, KB=KX - rails.RC); rails.LEAD.update(KA=2, KB=2); rails.LOOP.update(KA=2, KB=2)     # lead-in at x 2720 (stud grid); oval: the empty kit wagon runs on ahead of the robot, whose motor would not pass its plug shoe
ZN0, LN = 5800.0, 17*SEG                                                                    # parts lane: start |z|, length
for side, sg in (('A', 1), ('B', -1)):
    rails.STRAIGHT['N' + side] = ((KX + 260.0 - LANE_N, sg*ZN0), (0.0, -sg), LN); rails.LANE_DEF['N' + side] = (sg*LANE_N, -1.0)
    for L in ('N' + side, 'K' + side): rails._PATHS.pop(L, None)
S_STOP = 2*SEG + 260.0 + rails.RC - (80.0 + C0)                                             # kit wagon at the press (path parameter)
S_WAITK = S_STOP + GO_ON                                                                    # loaded, waiting for the next robot
def s_N(x): return ZN0 - C0 - x
def lanes(taken):
    """tracks, tiles and baseplate cells of the two parts lanes."""
    import pinst, stops; cells = set()
    for side, kind in (('A', 'motor'), ('B', 'sensor')): z0 = pinst.z_stop(side, kind); stops.reserve(taken, KX - 40, KX + 80, z0, z0 + 160)
    for L in ('NA', 'NB'): rails.track(L); rails.tiles(L, taken); cells |= rails.baseplates(L)
    return cells | pinst.layout(taken)
def station(side, st):
    sg = 1 if side == 'A' else -1; kind = st['kind']
    G = rails.cart_frame('K' + side, S_STOP) @ np.linalg.inv(rails.frame((80.0, 260.0*sg), (-1.0, 0.0)))
    n0 = len(P); build_canon(side, st)
    for p in P[n0:]: p['M'] = G @ p['M']
    lane = 'N' + side
    for i in range(3):
        x = st['train'] + i*WP; s = s_N(x)
        rails.cart(lane, s, lambda sx0: wagon(side, kind, i, sx0, st['nests'], st['pin']['pinned'] if 'pin' in st else True, st['gap']), 80.0, f'qwag{side}{i}', f'qw{side}{i}')
        if i >= 1:
            front = (rails.cart_frame(lane, s) @ np.array([150, -84, -10, 1.0]))[:3]; rear = rails.cart_stud(lane, s_N(x - WP))
            d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
            rails.coupler_at(front, d, f'qc{side}{i}f', f'qwag{side}{i}'); rails.coupler_at(rear, -d, f'qc{side}{i}r', f'qwag{side}{i - 1}')
    rails.loco_at(lane, s_N(st['train'] + 2*WP), f'qloco{side}', f'qloco{side}', f'qw{side}2', f'qwag{side}2')
    if 'pin' in st: import pinst; pinst.station(side, kind, st['pin'], G)
