"""Pin press for the shoulder bricks: while the parts train of the kit press stands at its resting place, a second small wagon beside it
pushes the three smooth pins sideways into the 1x8 brick that waits on the train (canonical frame of kitst.py, side A geometry).

  pin wagon : a thin 7L beam holds the pins by 10 of their 20 LDU long tails and pushes on their collars; the brick takes the other half
              20 deep, so the pins stay in the brick when the beam goes back. Four rods in Technic bricks carry the frame.
  backing   : a smooth-topped wall of plates behind the brick on the train takes the push (kitst.wagon)
  pusher    : the usual crank pusher, on the frame's cross beam"""
import numpy as np
import asm2, rails, shoulder, lcheck, kitst
from asm2 import T, R, col3, add, P, LBG, DBG, BLK, RED, YEL, ORG, BLU
from rails import SEG
LANE_P = -80.0; TRP = 50.0; YH = -114.0; PINX = (100.0, 120.0, 140.0); RODX = (60.0, 180.0)
Rz = R('y', 90); BEAMX = col3((0, 1, 0), (0, 0, 1), (1, 0, 0))          # liftarm along x, holes along z
RC, ZMP = 60, 380.0
def face(th): return asm2.face_z(th, ZMP, RC)
TH_END = 0.0
def e_of(th): return float(np.clip(face(th) - 190.0, 0, TRP))
def wagon(add_, sx, e, full):
    """add_(name, part, colour, M, group); sx: wagon centre = the brick's x 120 (middle pin)"""
    a = lambda n, p, c, M: add_(n, p, c, T(sx - 120, 0, 0) @ M, 'wag'); f = lambda n, p, c, M: add_(n, p, c, T(sx - 120, 0, -e) @ M, 'plg')
    a('deck', '3027', LBG, T(120, -92, LANE_P))
    for x in RODX:
        for z in (-30.0, -130.0):                                                               # columns with a bearing at each rod height
            a(f'bp{x:.0f}_{z:.0f}', '3023', DBG, T(x, -100, z)); a(f'bb{x:.0f}_{z:.0f}', '3700', YEL, T(x, -124, z))
            for k in range(4): a(f'bc{x:.0f}_{z:.0f}_{k}', '3004', DBG, T(x, -148 - 24*k, z))
            a(f'bt{x:.0f}_{z:.0f}', '3700', YEL, T(x, -244, z))                                 # upper rods pass over the pusher's ledge
        f(f'rod{x:.0f}', '3708', BLK, T(x, YH, -60) @ Rz); f(f'rodt{x:.0f}', '3708', BLK, T(x, YH - 120, -110) @ Rz)
        f(f'b{x:.0f}', '32123a', YEL, T(x, YH, 45))
        f(f'yv{x:.0f}', '40490', DBG, T(x, YH - 80, -160) @ shoulder.BEAMV)                     # 9L upright: holes -114 .. -274
        for h in (YH, YH - 120):
            for z in (-145, -175): f(f'yb{x:.0f}_{h:.0f}_{z}', '32123a', YEL, T(x, h, z))
        f(f'yp{x:.0f}', '2780', BLK, T(x, YH - 140, -170) @ Rz)
    f('hold', '32065', RED, T(120, YH, 55) @ BEAMX)
    f('yoke', '32524', DBG, T(120, YH - 140, -180) @ BEAMX)
    if full:
        for x in PINX: add_(f'pin{x:.0f}', '3673', LBG, T(sx - 120 + x, YH, 60 - e) @ Rz, 'part')
# ---- sequence (w as in kitst.state)
def _ez(x): return 0.5 - 0.5*np.cos(np.pi*np.clip(x, 0, 1))
T_PUSH, T_RET, T_OFF, T_ON = (26.2, 27.5), (27.5, 28.4), (28.7, 31.2), (23.6, 26.0)        # in and out only while the parts train rests: its loco gear would meet the pins
T_OUT, T_IN, OUT = (14.4, 17.4), (17.7, 20.6), 1260.0       # for new pins it goes out through the gate behind the parts train, and comes in before it
AWAY = -640.0                                   # towards the press, away from the parts train's loco
def state(w, tot=50.0):
    w = w % tot; r = lambda ab: _ez((w - ab[0])/(ab[1] - ab[0]))
    th = np.pi - (np.pi - TH_END)*r(T_PUSH) if w < T_PUSH[1] else TH_END + (np.pi - TH_END)*r(T_RET)
    return dict(theta=th, e=e_of(th), pinned=w >= T_PUSH[1], off=AWAY*(1 - r(T_ON) + r(T_OFF)) + (OUT - AWAY)*(r(T_OUT) - r(T_IN)), full=0.5*(T_OUT[1] + T_IN[0]) < w < T_PUSH[1])
def x_brick(kind): return kitst.stop_x(kind, 'device') + kitst.REST - kitst.stop_x(kind, 'brick')      # shift of the brick (kit x 160) when the train rests
def z_stop(side, kind):
    w = x_brick(kind) + 160.0 + kitst.C0; return 20*round(((w if side == 'A' else -w) - 90)/20) + 10       # the resting brick's centre in the world, minus half the stop
XS0, LP = 5340.0, 10*SEG
rails.DRIVE_SIDE.update(PA=-1, PB=1)
for _s, _g in (('A', 1), ('B', -1)):
    rails.STRAIGHT['P' + _s] = ((kitst.KX + 260.0 - LANE_P, _g*XS0), (0.0, -_g), LP); rails.LANE_DEF['P' + _s] = (_g*LANE_P, -1.0); rails._PATHS.pop('P' + _s, None)
def layout(taken):
    cells = set()
    for L in ('PA', 'PB'): rails.track(L); rails.tiles(L, taken); cells |= rails.baseplates(L)
    return cells
def station(side, kind, st, G):
    """G: canonical -> world of the kit press"""
    X = x_brick(kind) + 120.0; n0 = len(P)
    shoulder_pusher(st['theta'], X, side)
    if side == 'B': kitst.mirror(n0)
    for p in P[n0:]: p['M'] = G @ p['M']
    import stops                                                                                 # ground stop behind the resting brick wagon, on the stud grid
    stops.pin_stop(stops.frame((kitst.KX + 80.0, z_stop(side, kind)), 0.0, (0, 1), (-1, 0)), f'stP{side}')
    lane = 'P' + side
    def bld(sx0):
        n1 = len(P)
        wagon(lambda n, p, c, M, g: add(f'{side}pw_{n}', p, c, M, f'pw{side}{g}' + (n if g == 'part' else '')), sx0, st['e'], st['full'])
        if side == 'B': kitst.mirror(n1)
    rails.cart(lane, XS0 - kitst.C0 - (X + st['off']), bld, 0.0, f'pw{side}wag', f'pw{side}')
    rails.loco_at(lane, XS0 - kitst.C0 - (X + st['off']), f'pwloco{side}', f'pwloco{side}', f'pw{side}', f'pw{side}wag')
    lcheck.RESTING.update({f'pw{side}wag': 'rolls on the rails', f'pw{side}plg': 'slides in its bearing bricks'})
    for x in PINX: lcheck.RESTING[f'pw{side}partpin{x:.0f}'] = 'held by its tail in the thin beam'
def shoulder_pusher(th, X, side):
    n0 = len(P); asm2.pusher('B', th, XM=X, ZM=ZMP, tag=f'P{side}', riser=True, rc=RC)
    for p in P[n0:]:
        if p['body'].endswith(f'P{side}B'): p['body'] = p['body'][:-1]
