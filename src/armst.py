"""Arm press: builds the parallel-link arm of placer and lifter (arms.py) from single parts, at the place of the tool press (lane UA, pusher E),
with its own tool wagon and its own, longer supply train on lane E: one wagon per step, one push each, from the outer layer inwards.

Same frame as toolst.py: x along the lane (0 = motor axis), y down (axis at -522), z = 36 - robot x: the arm lies level (arms.FIT), every
hole on the 20 grid. Seat = position at the end of a push, e = how far a plunger is pulled back from it (0 .. TRE).
Supply wagon : four rods (two long ones with the yoke, two short ones) in two brick walls carry two upright 15L beams 120 apart. On them sit
  tips : axles that reach 15 deep into free holes of a beam, half bushes push it; round holes let go when the plunger goes back
  thin : thin 7L beams that hold friction pins by 10 of their 20 (40) LDU tails and push on their collars, so the pins stay
  bar  : a 7L cross beam for tips between the uprights
  ax   : an axle 20 deep in the round hole of a short beam, a pin behind it
  ring : parts threaded on a guide axle that stands fixed on the wagon, end to end with the arm's peg axle; a cross beam pushes them over
Tool wagon   : four rods through free holes of the two links, pushed and pulled as one frame (tool station: shoulder.py)."""
import numpy as np
import asm2, rails, shoulder, arms, lcheck, toolst
from asm2 import T, R, col3, add, P, LBG, DBG, BLK, RED, YEL, ORG, BLU
from shoulder import BEAMV
from toolst import ZE, ZT, TOOLG, HY, WP, RC, ZMP, XP, s_E, _ez
Rz = R('y', 90); BEAMH = col3((0, 1, 0), (0, 0, 1), (1, 0, 0))          # liftarm along x, holes along z
TRE = 98.0; YA = HY['piv']; YB = YA + 40.0; W = -arms.L
RU, RL = -602.0, -442.0                             # rod heights
# step -> (x of the wagon's centre, face / collar plane z, kind, data)
def steps(kind):
    S = [('links', -140., 296., 'tips', [(-200, YA), (-80, YA), (-200, YB), (-80, YB)], ('t_link', 't_fol')),
         ('pinsA', -40., 296., 'thin', [YA, YB], ('t_lpin', 't_fpin')),
         ('pinsB', W, 296., 'thin', [YA, YB], ('t_wpin',)),
         ('crank', -60., 276., 'bar', [(-20, YA), (-100, YA)], ('t_crank',)),
         ('up', W + 60, 276., 'tips', [(W, YA + 120)], ('t_up',)),
         ('ax', 60., 256., 'ax', [(0, YA)], ('t_ax',)),
         ('pinsC', W, 276., 'thin', [YA + 140] if kind == 'place' else [YA + 120, YA + 160], ('t_epin',)),
         ('base', -60., 256., 'tips', [(0, YA - 40), (0, YA + 20)], ('t_base',)),
         ('lock', W + 60, 256., 'tips', [(W, YA + 100), (W, YA + 120)], ('t_lock',)) if kind == 'place' else
         ('foot', W, 256., 'bar', [(W - 20, YA + 160), (W - 40, YA + 160)], ('t_foot0',)),
         ('pinsD', 0., 256., 'thin', [YA - 20, YA + 20], ('t_bpin',))]
    if kind == 'place':
        S += [('gax', W + 60, 256., 'ax', [(W, YA + 160)], ('t_gax',)), ('pegs', W, 196., 'ring', [(W, YA + 160)], ('t_peg',))]
    else: S += [('foot2', W, 236., 'bar', [(W - 20, YA + 160), (W - 40, YA + 160)], ('t_foot1',))]
    return S
def walls(a, c, guide=False):
    """two planes of 1x8 bricks (z -10, -70); Technic 1x8 with holes at the two rod heights"""
    for zw in (-10.0, -70.0):
        y = -92.0
        low = [('3008', 24)]*10 + [('3460', 8)]*2 + [('3702', 24)] + [('3460', 8)] + [('3008', 24)]*2 if guide else [('3008', 24)]*14          # guide: a third row of holes at -362
        for k, (pt, h) in enumerate(low + [('3702', 24)] + [('3008', 24)]*5 + [('3460', 8)]*2 + [('3702', 24)]):
            y -= h; a(f'w{zw:.0f}_{k}', pt, YEL if pt == '3702' else (DBG if k % 2 else LBG), T(c, y, zw))
def supply(step, e, kind, full, add_):
    """add_(name, part, colour, M, group), group 'wag' | 'plg' | 'part'; built at the seat's x"""
    name, c, zf, how, data, own = step
    a = lambda n, p, cc, M: add_(n, p, cc, M, 'wag'); f = lambda n, p, cc, M: add_(n, p, cc, T(0, 0, -e) @ M, 'plg')
    a('deck', '3027', LBG, T(c, -92, ZE)); walls(a, c, how == 'ring')
    zv = zf - {'tips': 20, 'thin': 30, 'bar': 40, 'ring': 30, 'ax': 70 if name == 'gax' else 30}[how]                # uprights' centre plane
    for i, x in enumerate((c - 60, c + 60)):
        f(f'ru{i}a', '60485', BLK, T(x, RU, 210) @ Rz); f(f'ru{i}j', '59443', LBG, T(x, RU, 120)); f(f'ru{i}b', '50451', BLK, T(x, RU, -40) @ Rz)     # 300 .. -200
        f(f'rl{i}', '50451', BLK, T(x, RL, 135) @ Rz)                                             # 295 .. -25: guided by the front wall all the way
        f(f'up{i}', '32278', RED, T(x, -482, zv) @ BEAMV)
        for h in (RU, RL):
            for d in (15, -15): f(f'ub{i}_{h:.0f}_{d}', '32123a', YEL, T(x, h, zv + d))
        for z in (-165, -195): f(f'yb{i}_{z}', '32123a', YEL, T(x, RU, z))
    f('yoke', '32524', RED, T(c, RU, -180) @ BEAMH)
    def tip(n, x, y, z0, zb):                                                                    # 3L axle through a beam centred at zb, front end 15 beyond the face z0
        f(f'tp{n}', '4519', BLK, T(x, y, z0 - 15) @ Rz)
        for d in (15, -15): f(f'tb{n}_{d}', '32123a', RED if d > 0 else YEL, T(x, y, zb + d))
    def bar(n, y, zb):
        f(f'bar{n}', '32524', RED, T(c, y, zb) @ BEAMH)
        for x in (c - 60, c + 60): f(f'barp{n}_{x:.0f}', '2780', BLK, T(x, y, zb - 10) @ Rz)
    if how == 'tips':
        for k, (x, y) in enumerate(data): tip(k, x, y, zf, zv)
    elif how == 'thin':
        for k, y in enumerate(data):
            f(f'thin{k}', '32065', RED, T(c, y, zf - 5) @ BEAMH)
            for x in (c - 60, c + 60):
                f(f'ta{k}_{x:.0f}', '4519', BLK, T(x, y, zf - 30) @ Rz)
                for z in (zf - 15, zf - 45): f(f'tb{k}_{x:.0f}_{z:.0f}', '32123a', YEL, T(x, y, z))
    elif how == 'bar':
        bar(0, data[0][1], zf - 20)
        for k, (x, y) in enumerate(data): tip(k, x, y, zf, zf - 20)
    elif how == 'ring':
        (x, y), = data; bar(0, y, zf - 10); a('guide', '50451', LBG, T(x, y, zf - 2 - 160) @ Rz)
        for z in (-25, -55): a(f'gb{z}', '32123a', YEL, T(x, y, z))
    else:                                                                                        # axle end 20 deep in a round hole, a pin behind it
        (x, y), = data; zb = zf - (50 if name == 'gax' else 10)
        f('blk', '32523', RED, T(x, y - 20, zb) @ BEAMV)
        for h in (-20, -40): f(f'blp{h}', '2780', BLK, T(x, y + h, zb - 10) @ Rz)
        f('stop', '2780', BLK, T(x, y, zb - 30) @ Rz)
    if full:
        for n, (p, cc, M) in _parts(kind).items():
            if n.startswith(own): add_(n, p, cc, T(0, 0, -e) @ M, 'part')
_PT = {}
def _parts(kind):
    if kind not in _PT: _PT[kind] = {}; arms.arm(lambda n, p, c, M: _PT[kind].__setitem__(n, (p, c, TOOLG @ M)), kind, arms.FIT)
    return _PT[kind]
def names(kind, done):
    own = tuple(k for s in steps(kind) if s[0] in done for k in s[5]); return {n for n in _parts(kind) if own and n.startswith(own)}

# ---------------------------------------------------------------- tool wagon for the arm (called by shoulder.station)
OFFS = 140.0                                        # the motor axis lies this far (+x) from the wagon's centre
LZ = shoulder.LZ
def carrier(sx, e, body='usled', pb='uplung'):
    """sx: wagon centre; e: plungers pulled back (0 = arm on the motor, 36 = clear). Rods at x -60 and -220 from the motor axis, two heights."""
    a = lambda n, p, c, M, b=body: add(f'uc_{n}', p, c, M, b); f = lambda n, p, c, M: a(n, p, c, T(0, 0, e) @ M, pb); X = sx + OFFS
    a('base', '3027', LBG, T(sx, -92, LZ))
    for i, x in enumerate((X - 60, X - 220)):
        for z in (330.0, 390.0):
            y = -92.0
            for k, (pt, h) in enumerate([('3010', 24)]*12 + [('3710', 8), ('3701', 24), ('3710', 8), ('3710', 8), ('3701', 24)]):
                y -= h; a(f'w{i}_{z:.0f}_{k}', pt, YEL if pt == '3701' else (DBG if k % 2 else LBG), T(x, y, z))
            a(f'bb{i}_{z:.0f}', '32524', RED, T(x, YA + 60, z + 20) @ BEAMV)                      # upright bearing: holes -402 .. -522
            for h in (YA + 80, YA + 120): a(f'bbp{i}_{z:.0f}_{h:.0f}', '2780', BLK, T(x, h, z + 10) @ Rz)
        for h in (YA, YB):
            f(f'rod{i}_{h:.0f}', '3708', BLK, T(x, h, 384) @ Rz)                                  # 264 .. 504
            f(f'pad{i}_{h:.0f}', '3713', RED, T(x, h, 290))
            for z in (465, 495): f(f'rb{i}_{h:.0f}_{z}', '32123a', YEL, T(x, h, z))
        f(f'yv{i}', '32524', RED, T(x, YA - 20, 480) @ BEAMV)                                    # -482 .. -602
        f(f'yp{i}', '2780', BLK, T(x, RU, 490) @ Rz)
    f('yh', '41239', RED, T(X - 100, RU, 500) @ BEAMH)                                           # 13L along x: -220 .. 20
    f('push', '3705', BLK, T(X, RU, 520) @ Rz)                                                   # contact for the pusher at z 560, on the motor axis
    for k, (pt, z) in enumerate((('32123a', 485), ('3713', 520), ('3713', 540), ('32123a', 555))): f(f'pub{k}', pt, YEL, T(X, RU, z))
# ---------------------------------------------------------------- the station in the line
from rails import SEG
XS = -5700.0                                        # siding G: in from -z, along the press, out to -z again
NG = 28                                             # straights of the way in; the train of 12 wagons fits behind the gate at z -4400
def _path():
    for t1 in (1, -1):
        q = rails.Path((XS - rails.RC, ZE - rails.RC - NG*SEG), (0.0, 1.0)); q.S(NG*SEG).A(np.pi/2, t1)
        if abs(q.p[0] - XS) < 1 and abs(q.p[1] - ZE) < 1: break
    q.S(4*SEG).A(np.pi/2, t1).S(8*SEG); assert q.h[1] < -0.99, q.h
    return q
rails._PATHS['G'] = _path()
rails.LANE_DEF['G'] = (ZE, 1.0); rails.DRIVE_SIDE['G'] = -1
S0G = NG*SEG + rails.RC*np.pi/2
def s_G(x): return S0G + (x - XS)
T_IN, T_IDX, T_PUSH, T_RET, FAR, OUT = 2.4, 0.85, 0.85, 0.65, 800.0, 5940.0
T_STEP = T_IDX + T_PUSH + T_RET
def t_end(kind): return T_IN + len(steps(kind))*T_STEP - T_IDX
def e_of(theta): return float(np.clip(asm2.face_z(theta, ZMP, RC) + ZT, 0, TRE))
def state(ta, kind, tot=50.0):
    """ta: seconds in the line cycle. train: position of the first supply wagon's centre along the press straight (x), ux: centre of the tool wagon"""
    S = steps(kind); n = len(S); ox = lambda k: XP - S[k][1] - OFFS; TE = t_end(kind); al = [s[0] for s in S]
    st = dict(train=XP - FAR, theta=np.pi, e=[TRE]*n, done=set(), full=set(al), ux=ox(0), kind=kind)
    lead = lambda: XP - FAR*(1 - _ez((ta - 0.4)/(T_IN - 0.4)))                 # the first wagon comes forward
    if ta < T_IN - T_IDX: st['train'] = lead()
    if T_IN - T_IDX <= ta < TE:
        k = min(n - 1, int((ta - (T_IN - T_IDX))//T_STEP)); q = ta - (T_IN - T_IDX) - k*T_STEP; g = _ez(q/T_IDX)
        st['train'] = XP + (k - 1 if k else -FAR/WP)*WP*(1 - g) + k*WP*g
        if k == 0 and ta < T_IN: st['train'] = lead()
        st['done'] = set(al[:k]); st['ux'] = ox(max(k - 1, 0))*(1 - g) + ox(k)*g
        if q >= T_IDX:
            p = q - T_IDX; th = np.pi*(1 - _ez(p/T_PUSH)) if p < T_PUSH else -np.pi*_ez((p - T_PUSH)/T_RET)
            st['theta'] = th; st['e'][k] = e_of(th)
            if p >= T_PUSH: st['done'] = set(al[:k + 1])
    elif ta >= TE:
        st['done'] = set(al); st['ux'] = ox(n - 1); t1 = tot - 6.6; st['train'] = XP + (n - 1)*WP - ((n - 1)*WP + OUT)*_ez((ta - TE - 0.6)/(t1 - .3 - TE - 0.6)) + (OUT - FAR)*_ez((ta - t1)/6.5)
    st['full'] = set(al) - st['done'] if ta < tot - 6.7 else set(al)
    return st
def layout(taken):
    import stops; stops.reserve(taken, *stops.ROBOT_FOOT)
    rails.track('G'); rails.tiles('G', taken); return rails.baseplates('G')
def station(st):
    import stops; stops.press_stop(False)
    kind = st['kind']; n0 = len(P); shoulder.pusher(st['theta'], XP, ZM=ZMP, side='B', tag='E', rc=RC, risers=3); S = steps(kind)
    for k, s in enumerate(S):
        def bld(sx0, s=s, k=k):
            def ad(n, p, c, M, g): add(f'G{k}_{n}', p, c, T(sx0 - s[1], 0, 0) @ M, f'G{k}{g}' + (n if g == 'part' else ''))
            supply(s, st['e'][k], kind, s[0] in st['full'], ad)
        sk = s_G(st['train'] - k*WP); rails.cart('G', sk, bld, 0.0, f'G{k}wag', f'Gw{k}')
        lcheck.RESTING.update({f'G{k}wag': 'rolls on the rails', f'G{k}plg': 'slides in the walls'})
        if k:
            front = (rails.cart_frame('G', sk) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud('G', s_G(st['train'] - (k - 1)*WP))
            d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
            rails.coupler_at(front, d, f'Gc{k}f', f'G{k}wag'); rails.coupler_at(rear, -d, f'Gc{k}r', f'G{k - 1}wag')
    rails.loco_at('G', s_G(st['train'] - (len(S) - 1)*WP), 'Gloco', 'Gloco', f'Gw{len(S) - 1}', f'G{len(S) - 1}wag')
    for p in P[n0:]:
        if p['body'].startswith('G') and 'part' in p['body']: lcheck.RESTING.setdefault(p['body'], 'held by the supply tooling')
