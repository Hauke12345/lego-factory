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
NG, NG2 = 28, 31                                    # straights of the way in and of the way out: a whole train fits behind the gates at z -4400
def _path():
    for t1 in (1, -1):
        q = rails.Path((XS - rails.RC, ZE - rails.RC - NG*SEG), (0.0, 1.0)); q.S(NG*SEG).A(np.pi/2, t1)
        if abs(q.p[0] - XS) < 1 and abs(q.p[1] - ZE) < 1: break
    q.S(4*SEG).A(np.pi/2, t1).S(NG2*SEG); assert q.h[1] < -0.99, q.h
    return q
rails._PATHS['G'] = _path()
rails.LANE_DEF['G'] = (ZE, 1.0); rails.DRIVE_SIDE['G'] = -1
S0G = NG*SEG + rails.RC*np.pi/2
def s_G(x): return S0G + (x - XS)
# the train weighs 3 kg: two locos, one at each end, and no step faster than 1.9 s a wagon (sim/trains.py). It drives through: in on one leg of the U, out on the other, the next one follows.
# The press starts on the next robot's arm 9 s before that robot's cycle begins, as soon as the tool wagon is back.
T_IDX, T_PUSH, T_RET, T_DONE = 1.9, 0.85, 0.65, 29.75
T_STEP = T_IDX + T_PUSH + T_RET
X_IN, X_OUT = XP - 6310.0, XP + 11*WP + 6450.0      # first wagon's place along the press straight's axis when the train is out of sight on the way in / out
T_LEAVE, T_ENTER = 8.0, 10.5
def t_end(kind): return T_DONE
def t_first(kind): return T_DONE - len(steps(kind))*T_STEP + T_IDX                  # first push (negative: in the cycle before)
def e_of(theta): return float(np.clip(asm2.face_z(theta, ZMP, RC) + ZT, 0, TRE))
def state(ta, kind, tot=55.0):
    """ta: seconds in the line cycle. train: position of the first supply wagon's centre along the press straight (x), old: the used train on its way out, ux: centre of the tool wagon"""
    S = steps(kind); n = len(S); ox = lambda k: XP - S[k][1] - OFFS; al = [s[0] for s in S]; t0 = t_first(kind); TE = T_DONE; xe = XP + (n - 1)*WP
    if ta > 40.95: ta -= tot                                                       # already the next robot's arm
    st = dict(train=XP, old=None, theta=np.pi, e=[TRE]*n, done=set(), full=set(al), ux=ox(0), kind=kind)
    if t0 <= ta < TE:
        k = min(n - 1, int((ta - t0)//T_STEP)); q = ta - t0 - k*T_STEP; th = np.pi
        if q < T_PUSH: th = np.pi*(1 - _ez(q/T_PUSH))
        elif q < T_PUSH + T_RET: th = -np.pi*_ez((q - T_PUSH)/T_RET)
        g = _ez((q - T_PUSH - T_RET)/T_IDX) if k < n - 1 else 0.0; st['train'] = XP + (k + g)*WP
        st['ux'] = ox(k) + ((ox(k + 1) - ox(k))*g if k < n - 1 else 0.0); st['theta'] = th
        if q < T_PUSH + T_RET: st['e'][k] = e_of(th)
        st['done'] = set(al[:k + (q >= T_PUSH)]); st['full'] = set(al) - st['done']
    elif ta >= TE:                                                                          # the used train drives on and out, the next one comes in behind it
        g = _ez((ta - TE - 0.3)/T_LEAVE); st.update(done=set(al), ux=ox(n - 1)); te = tot + t0 - 0.3 - T_ENTER
        if g < 1: st['old'] = xe + (X_OUT - xe)*g
        if ta >= te: st['train'] = X_IN + (XP - X_IN)*_ez((ta - te)/T_ENTER)
        else: st['train'] = None
    if ta < t0: st['train'] = X_IN + (XP - X_IN)*_ez((ta - (t0 - 0.3 - T_ENTER))/T_ENTER)
    return st
def layout(taken):
    import stops; stops.reserve(taken, *stops.ROBOT_FOOT)
    rails.track('G'); rails.tiles('G', taken); return rails.baseplates('G')
def station(st):
    import stops; stops.press_stop(False)
    kind = st['kind']; n0 = len(P); shoulder.pusher(st['theta'], XP, ZM=ZMP, side='B', tag='E', rc=RC, risers=3); S = steps(kind)
    for tg, x0, full, es in (('G', st['train'], st['full'], st['e']), ('H', st['old'], set(), [TRE]*len(S))):
        if x0 is None: continue
        for k, s in enumerate(S):
            def bld(sx0, s=s, k=k):
                def ad(n, p, c, M, g): add(f'{tg}{k}_{n}', p, c, T(sx0 - s[1], 0, 0) @ M, f'{tg}{k}{g}' + (n if g == 'part' else ''))
                supply(s, es[k], kind, s[0] in full, ad)
            sk = s_G(x0 - k*WP); rails.cart('G', sk, bld, 0.0, f'{tg}{k}wag', f'{tg}w{k}')
            lcheck.RESTING.update({f'{tg}{k}wag': 'rolls on the rails', f'{tg}{k}plg': 'slides in the walls'})
            if k:
                front = (rails.cart_frame('G', sk) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud('G', s_G(x0 - (k - 1)*WP))
                d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
                rails.coupler_at(front, d, f'{tg}c{k}f', f'{tg}{k}wag'); rails.coupler_at(rear, -d, f'{tg}c{k}r', f'{tg}{k - 1}wag')
        rails.loco_at('G', s_G(x0 - (len(S) - 1)*WP), f'{tg}loco', f'{tg}loco', f'{tg}w{len(S) - 1}', f'{tg}{len(S) - 1}wag')
        rails.loco_front('G', s_G(x0), f'{tg}locof', f'{tg}locof', f'{tg}w0', f'{tg}0wag')
    for p in P[n0:]:
        if p['body'][0] in 'GH' and 'part' in p['body']: lcheck.RESTING.setdefault(p['body'], 'held by the supply tooling')
