"""Tool press: builds the robots' tools (tools.py) on the tool wagon from single parts, beyond the tool station on lane UA.

All joints of a tool lie along one direction, so four pushes along it do the job. The tool wagon (shoulder.carrier) stops with its two
rods pulled back; a supply train on lane E (inner side) brings one plunger wagon per step in front of one crank pusher:
  arm    : the double-bent beam, on two rod tips, goes onto the wagon's rods
  motor  : the 4L axle, its short end in a round hole with a pin behind it, goes through the arm's cross hole up to its round middle
  cross  : the 12L axle, held 40 deep in two round holes with a pin behind it, goes into the arm's far cross hole
  head   : hook beam or gripper pegs, threaded on a fixed guide axle that stands end to end with the cross axle; a ring pushes them over
Pull-back leaves the parts behind: round holes let axles go. The cross axle is backed by a pin in a bracket on the tool wagon.

Frame: x along the lane (0 = the arm's axis), z as in the world, y down. E = 36 (shoulder.TR) is how far the wagon's rods are pulled back.
Seat = position at the end of a push; e = how far a wagon's plungers are pulled back from it (0 .. TRE)."""
import numpy as np
import asm2, rails, shoulder, tools, lcheck, periph
from asm2 import T, R, col3, add, P, LBG, DBG, BLK, RED, YEL, ORG, BLU
from shoulder import BEAMV
ZE = -20.0; TRE = 66.0; ZT = -200.0                 # lane E centre, stroke, plunger tails at the seat
E0 = shoulder.TR
Rz = R('y', 90)                                     # axle / pin / bush turned along z ... (bushes need none)
HY = {k: v for k, v in (('piv', -522.0), ('cross', -682.0))}
RH = (-602.0, -642.0)                               # plunger heights
STEPS = ['arm', 'motor', 'cross', 'head']
DXS = {'arm': 0.0, 'motor': 0.0, 'cross': -80.0, 'head': -80.0}        # x of the step's axis
FRONT = {'arm', 'motor'}

def walls(a, x, front):
    """two bearing planes on a brick wall; front: planes z 10 / -30, else -50 / -90"""
    zw = -10.0 if front else -70.0; y = -92.0
    for k, (part, h) in enumerate([('3010', 24)]*8 + [('3710', 8)]*2 + [('3010', 24)]*7 + ([('3701', 24)] + [('3710', 8)]*2)*2 + [('3701', 24)]):
        y -= h; a(f'w{k}', part, YEL if part == '3701' else (DBG if k % 2 else LBG), T(x, y, zw))
    for i, zb in enumerate((zw + 20, zw - 20)):
        a(f'bb{i}', '41239', RED, T(x, -602, zb) @ BEAMV)                                             # 13L upright: holes -482 .. -722
    for h in (-482, -562): a(f'bbp{h}', '6558', BLK, T(x, h, zw) @ Rz)                                # long pins through beam, wall and beam
def rods(f, x, tip, parts):
    """two plungers: parts = axle lengths from the tip backwards (joined by smooth joiners), yoke and bushes near the tail."""
    L = {16: '50451', 12: '3708', 10: '3737', 9: '60485', 8: '3707', 7: '44294', 6: '3706'}
    for i, h in enumerate(RH):
        z = tip
        for k, n in enumerate(parts):
            f(f'rod{i}_{k}', L[n], BLK, T(x, h, z - 10*n) @ Rz); z -= 20*n
            if k + 1 < len(parts): f(f'join{i}_{k}', '59443', LBG, T(x, h, z) @ JOIN)
        for zb in (z + 25, z + 55): f(f'yb{i}_{zb:.0f}', '32123a', YEL, T(x, h, zb))
    f('yoke', '32523', RED, T(x, -622, z + 40) @ BEAMV)
JOIN = np.eye(4)
def supply(step, e, kind, full, add_):
    """plunger wagon of a step; add_(name, part, colour, M, group) with group 'wag' | 'plg' | 'part'"""
    x = DXS[step]; a = lambda n, p, c, M: add_(n, p, c, M, 'wag'); f = lambda n, p, c, M: add_(n, p, c, T(0, 0, -e) @ M, 'plg')
    a('deck', '3027', LBG, T(x, -92, ZE)); walls(a, x, step in FRONT)
    W = T(0, 0, E0)                                                                                 # tool seat -> world (z = -robot x)
    part = {}
    tools.tool(lambda n, p, c, M: part.__setitem__(n, (p, c, TOOLG @ M)), kind)
    if step == 'arm':
        rods(f, x, 300.0, [9, 16])
        for i, h in enumerate(RH): f(f'pad{i}', '32123a', RED, T(x, h, 271))
        own = ['t_arm']
    elif step == 'motor':
        rods(f, x, 260.0, [7, 16])
        for k, z in enumerate((246, 226)): f(f'fr{k}', '32524', RED if k else DBG, T(x, -582, z) @ BEAMV)      # 7L: holes -522 .. -642
        f('stop', '2780', BLK, T(x, -522, 216) @ Rz)
        for h in RH: f(f'fb{h}', '32123a', YEL, T(x, h, 211))
        own = ['t_ax']
    elif step == 'cross':
        rods(f, x, 120.0, [16])
        for k, z in enumerate((86, 66, 46)): f(f'sl{k}', '32316', RED if k == 1 else DBG, T(x, -642, z) @ BEAMV)  # 5L: holes -602 .. -682
        f('stop', '2780', BLK, T(x, -682, 36) @ Rz)
        for h in RH:
            for z in (31, 101): f(f'sb{h}_{z}', '32123a', YEL, T(x, h, z))
        own = ['t_cross']
    else:
        rods(f, x, 120.0, [16])
        f('ring', '32316', RED, T(x, -642, 46) @ BEAMV)
        for h in RH:
            for z in (31, 61): f(f'rb{h}_{z}', '32123a', YEL, T(x, h, z))
        a('guide', '50451', LBG, T(x, -682, 54 - 160) @ Rz)
        for z in (-35, -105): a(f'gb{z}', '32123a', YEL, T(x, -682, z))
        own = [n for n in part if n.startswith(('t_hook', 't_grip'))]
    if full:
        for n in own: p, c, M = part[n]; add_(n, p, c, T(0, 0, -e) @ M, 'part')
# robot frame -> this frame for a robot at the tool station pose: robot z (back) -> +x, robot x -> -z; output axis at x 0, height -521.4
TOOLG = T(0, 0, E0) @ T(-tools.ZP, -522.0 - tools.YP, 0) @ R('y', 90)

# ---------------------------------------------------------------- the station in the line
from rails import SEG
XP = -4900.0; WP = 300 + 2*rails.ARM + 16; XE0, LE = -8360.0, 15*SEG
rails.STRAIGHT['E'] = ((XE0, ZE), (1.0, 0.0), LE); rails.LANE_DEF['E'] = (ZE, 1.0); rails._PATHS.pop('E', None)
def s_E(x): return x - XE0
RC, ZMP = 60, -ZT + 190.0
def e_of(theta): return float(np.clip(asm2.face_z(theta, ZMP, RC) + ZT, 0, TRE))
def _ez(x): return 0.5 - 0.5*np.cos(np.pi*np.clip(x, 0, 1))
T_IN, T_IDX, T_PUSH, T_RET = 2.6, 1.1, 1.0, 0.8     # first push starts, train index, push, pull back
T_STEP = T_IDX + T_PUSH + T_RET
FAR, OUT = 700.0, 1600.0                             # it waits this far back; out of sight behind the gate
T_END = T_IN + 4*T_STEP - T_IDX
def state(ta, tot=55.0):
    """ta: seconds in the line cycle (the tool wagon reaches the press at 2.2)"""
    st = dict(train=XP - FAR, theta=np.pi, e=[TRE]*4, done=set(), full=set(STEPS), ux=XP)
    lead = lambda: XP - FAR*(1 - _ez((ta - 0.3)/(T_IN - 0.3)))                 # the first wagon comes forward
    if ta < T_IN - T_IDX: st['train'] = lead()
    if T_IN - T_IDX <= ta < T_END:
        k = min(3, int((ta - (T_IN - T_IDX))//T_STEP)); f = ta - (T_IN - T_IDX) - k*T_STEP; g = _ez(f/T_IDX)
        st['train'] = XP + (k - 1 if k else -FAR/WP)*WP*(1 - g) + k*WP*g
        if k == 0 and ta < T_IN: st['train'] = lead()
        st['done'] = set(STEPS[:k]); st['ux'] = XP + (80.0 if k > 2 else 80.0*g if k == 2 else 0.0)
        if f >= T_IDX:
            p = f - T_IDX; th = np.pi*(1 - _ez(p/T_PUSH)) if p < T_PUSH else -np.pi*_ez((p - T_PUSH)/T_RET)
            st['theta'] = th; st['e'][k] = e_of(th)
            if p >= T_PUSH: st['done'] = set(STEPS[:k + 1])
    elif ta >= T_END:
        st['done'] = set(STEPS); st['ux'] = XP + 80.0
        st['train'] = XP + 3*WP - (3*WP + OUT)*_ez((ta - T_END)/4.5) + (OUT - FAR)*_ez((ta - tot + 6)/2.5)      # out through the gate, back with the next parts
    st['full'] = set(STEPS) - st['done'] if ta < T_END + 6.0 else set(STEPS)
    return st
def names(kind, done):
    ns = []; tools.tool(lambda n, p, c, M: ns.append(n), kind)
    key = {'arm': ('t_arm',), 'motor': ('t_ax',), 'cross': ('t_cross',), 'head': ('t_hook', 't_grip')}
    return {n for n in ns for s in done if n.startswith(key[s])}
def layout(taken):
    rails.track('E'); rails.tiles('E', taken); return rails.baseplates('E')
def station(st, kind):
    import stops; stops.press_stop(True)
    n0 = len(P); shoulder.pusher(st['theta'], XP, ZM=ZMP, side='B', tag='E', rc=RC, risers=3)
    for k, s in enumerate(STEPS):
        def bld(sx0, s=s, k=k):
            x0 = DXS[s]
            def ad(n, p, c, M, g): add(f'E{k}_{n}', p, c, T(sx0 - x0, 0, 0) @ M, f'E{k}{g}' + (n if g == 'part' else ''))
            supply(s, st['e'][k], kind, s in st['full'], ad)
        rails.cart('E', s_E(st['train'] - k*WP), bld, 0.0, f'E{k}wag', f'Ew{k}')
        lcheck.RESTING.update({f'E{k}wag': 'rolls on the rails', f'E{k}plg': 'slides in the bearing beams'})
        if k:
            front = (rails.cart_frame('E', s_E(st['train'] - k*WP)) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud('E', s_E(st['train'] - (k - 1)*WP))
            d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
            rails.coupler_at(front, d, f'Ec{k}f', f'E{k}wag'); rails.coupler_at(rear, -d, f'Ec{k}r', f'E{k - 1}wag')
    rails.loco_at('E', s_E(st['train'] - 3*WP), 'Eloco', 'Eloco', 'Ew3', 'E3wag')
    for p in P[n0:]:
        if p['body'].startswith('E') and 'part' in p['body']: lcheck.RESTING.setdefault(p['body'], 'held by the supply tooling')
