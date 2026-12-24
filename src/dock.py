"""Docking: how wagons find their exact place, and what brings a pushed tool back.

A loco's wheel sensor stops a wagon to a few mm only; pins and axles want about 0.5 mm.
- build wagon (light): the loco's second hub motor, idle so far, swings down an arm with a small wheel into the notch between two round posts
  beside the track; small nudges of the drive settle it (sim/index_sim.py). arm(), posts().
- wagons that stop at the end of their travel stand against a buffer. buffers().
- a pusher can only press; the way back is a rubber band from a pin on the tool to a round brick on top of the wagon's front wall, up to a
  stop bush. While the pusher holds the tool against its band, the band pulls the light wagon over: hooks() on the wagon run under hold_downs().
Canonical frame as tunit.py. e = tool pulled back from the end of its push."""
import numpy as np
import ldr, lcheck, asm2
from asm2 import T, R, col3, add, Y0, LBG, DBG, BLK, YEL, RED, ORG

ROTZ = R('y', 90); BEAMX = col3((0, 1, 0), (0, 0, 1), (1, 0, 0)); BEAMY = col3((-1, 0, 0), (0, 0, 1), (0, 1, 0))
def block(s): return col3((0, 0, 1), (s, 0, 0), (0, s, 0))          # 6536 on a rod along z, its pin hole upright 20 beside it (s = +-1: side)
def spacer(sx, n, body, zw=240.0):
    """keeps the two wagons apart: when a band pulls a tool off the unit, supply and build wagon lean towards each other (they tip at 0.2 N)"""
    f = lambda nn, p, c, M: add(f'{n}_sp_{nn}', p, c, M, body)
    f('ax', '3708', BLK, T(sx + 120, -106, 222) @ ROTZ); f('cap', '3713', RED, T(sx + 120, -106, 113))                       # 102 .. 342, brick on the build wagon at 100
    f('b0', '32123a', YEL, T(sx + 120, -106, zw - 5)); f('b1', '32123a', YEL, T(sx + 120, -106, 325)); f('hk', '32123a', RED, T(sx + 120, -106, 336))
    f('ax2', '3706', BLK, T(sx - 100, -106, 282) @ ROTZ); f('b2', '32123a', YEL, T(sx - 100, -106, zw - 5)); f('b3', '32123a', YEL, T(sx - 100, -106, 325))
    f('hk2', '32123a', RED, T(sx - 100, -106, 336))                 # tails of both axles: run under the beams of hold_downs()

def hold_downs(tag, zw, xw):
    """beams beside the track, 2 LDU above the axle tails of the parked supply wagons: a wagon that is pulled over by its band can't lift off the rail.
    zw: world z of the wagons' middles, xw: world x of canonical z = 0 (canonical z -> world x)"""
    for k, z in enumerate(zw):
        G = T(xw, 0, 20*round((z - 10)/20) + 10) @ R('y', 90)
        assert abs(G[0, 2] - 1) < 1e-9
        f = lambda n, p, c, M: add(f'{tag}{k}_{n}', p, c, G @ M)
        for s in (-80, 80):
            for i in range(4): f(f'c{s}_{i}', '3001', DBG if i % 2 else LBG, T(s, -24*(i + 1), 370))
            for i in range(2): f(f'p{s}_{i}', '3020', DBG if i % 2 else LBG, T(s, -104 - 8*i, 370))
            f(f't{s}', '3701', DBG, T(s, -136, 360)); f(f'r{s}', '3010', DBG, T(s, -136, 380)); f(f'q{s}', '3020', LBG, T(s, -144, 370))
            for d in (-20, 20): f(f'n{s}_{d}', '2780', BLK, T(s + d, -126, 350) @ ROTZ)
        f('beam', '32278', ORG, T(0, -126, 340) @ BEAMX)

def spacer_block(sx, body): add('bw_sp', '3004', RED, T(sx + 120, -116, 90), body)

# ---------------------------------------------------------------- rubber bands, stretched round two upright posts
SLACK = {'85543': np.pi*37.5, '85545': np.pi*65.0, '85546': np.pi*82.5}          # LEGO bands 15, 26, 33 mm: length unstretched
def band_mesh(L, r1, r2, id='85543'):
    """(22, 8, 3) points: 22 sections of 8; the same order for every L, so a film can blend between two lengths"""
    rt = 2.0*np.sqrt(SLACK[id]/max(SLACK[id], band_len(L, r1, r2))); a1, a2 = r1 + rt + 0.3, r2 + rt + 0.3
    b = np.arcsin((a2 - a1)/L); C = []
    for t in np.linspace(np.pi/2 + b, 3*np.pi/2 - b, 11): C.append((a1*np.cos(t), a1*np.sin(t)))
    for t in np.linspace(-np.pi/2 - b, np.pi/2 + b, 11): C.append((L + a2*np.cos(t), a2*np.sin(t)))
    C = np.array(C); d = np.roll(C, -1, 0) - np.roll(C, 1, 0); d /= np.linalg.norm(d, axis=1)[:, None]; nrm = np.c_[d[:, 1], -d[:, 0]]
    q = np.linspace(0, 2*np.pi, 9)[:-1]
    return np.array([[(*(C[i] + nrm[i]*rt*np.cos(u)), rt*np.sin(u)) for u in q] for i in range(len(C))]), C
def band_part(L, r1, r2, id='85543'):
    """band formed round two posts of radius r1, r2 at distance L (as LDraw's own -f1 .. -f5 forms); r1 at the origin, r2 at +x, plane x-y."""
    L = round(float(L), 1); name = f'{id}-l{L:g}-{r1:g}-{r2:g}.dat'
    if name in ldr._DYN: return name[:-4]
    V, C = band_mesh(L, r1, r2, id); tr = []
    for i in range(len(C)):
        j = (i + 1) % len(C)
        for k in range(8):
            m = (k + 1) % 8; A, B, D, E = V[i, k], V[j, k], V[j, m], V[i, m]; tr += [(A, B, D), (A, D, E)]
    tr = np.array(tr); g = np.cross(tr[:, 1] - tr[:, 0], tr[:, 2] - tr[:, 0]); mid = tr.mean(1)
    near = C[np.argmin(((mid[:, None, :2] - C[None])**2).sum(2), 1)]; out = np.c_[mid[:, :2] - near, mid[:, 2]]
    fl = (g*out).sum(1) < 0; tr[fl] = tr[fl][:, ::-1]
    ldr._DYN[name] = dict(tris=tr.astype(np.float32), cols=np.full(len(tr), 16), snaps=[], title='Rubber Belt Round (formed)')
    return name[:-4]
def band_len(L, r1, r2): return 2*np.hypot(L, r2 - r1) + np.pi*(r1 + r2) + 2*np.pi*2.0
def band_force(L, r1=6.0, r2=10.0, id='85543'):
    """N, rubber (Mooney) with 0.6 MPa shear modulus: an assumption, not measured"""
    lam = band_len(L, r1, r2)/SLACK[id]; A = np.pi*0.8**2
    return 2*0.6*A*max(lam - 1/lam**2, 0)

def ret_band(sx, e, n, rod, zb, top, side, body, pb, zf=250.0, xf=None, sg=1, id='85543'):
    """rod: (dx, y) of the tool's rod that carries the pin; zb: z of its block at e = 0; top: top of the front wall; the rod's course must be the top one.
    sg = -1: built on the far side (z -> -z)."""
    dx, y = rod; assert abs(top - (y - 10)) < 1e-6, (n, top, y)
    f = lambda nn, p, c, M, b: add(f'{n}_rb_{nn}', p, c, M, b); zb, zf, e = zb*sg, zf*sg, e*sg
    xp = sx + dx + 20*side; xf = xp - 10*side if xf is None else sx + xf
    f('blk', '6536', DBG, T(sx + dx, y, zb + e) @ block(side), pb); f('pin', '3673', LBG, T(xp, y - 10, zb + e) @ R('z', 90), pb)
    f('post', '3062b', LBG, T(xf, top - 24, zf), body)
    a = np.array([xp, zb + e]); b = np.array([xf, zf]); L = np.linalg.norm(b - a); u = (b - a)/L
    M = np.eye(4); M[:3, 0] = (u[0], 0, u[1]); M[:3, 2] = (0, 1, 0); M[:3, 1] = np.cross(M[:3, 2], M[:3, 0]); M[:3, 3] = (a[0], y - 22, a[1])
    bb = pb + '_band'; lcheck.RESTING[bb] = 'rubber band stretched round two posts'
    f('band', band_part(L, 6.0, 10.0, id), RED, M, bb)
    FORCES[n] = max(FORCES.get(n, 0), band_force(L, id=id)); REST[n] = min(REST.get(n, 9), band_len(L, 6.0, 10.0)/SLACK[id])
    return L
FORCES, REST = {}, {}

def ret_beam(sx, e, n, body, pb, z0=176.0, y=-278.0, x=-160.0, zf=257.0):
    """drive set: the band runs round the tool's upright frame beam (centre z0) and a pin on an axle through the wagon's walls"""
    f = lambda nn, p, c, M, b=body: add(f'{n}_rb_{nn}', p, c, M, b)
    f('ax', '32073', BLK, T(sx + x + 20, y - 20, zf + 40) @ ROTZ); f('blk', '6536', DBG, T(sx + x + 20, y - 20, zf) @ block(-1))
    f('pin', '3673', LBG, T(sx + x, y - 10, zf) @ R('z', 90)); f('b0', '32123a', YEL, T(sx + x + 20, y - 20, zf + 15)); f('b1', '32123a', YEL, T(sx + x + 20, y - 20, 325))
    L = zf - z0 - e; M = np.eye(4); M[:3, 0] = (0, 0, 1); M[:3, 2] = (0, 1, 0); M[:3, 1] = np.cross(M[:3, 2], M[:3, 0]); M[:3, 3] = (sx + x, y, z0 + e)
    bb = pb + '_band'; lcheck.RESTING[bb] = 'rubber band stretched round beam and pin'
    f('band', band_part(L, 13.5, 6.0), RED, M, bb)
    return L

def stop_bush(sx, e, n, rod, z, pb, sg=1): add(f'{n}_rb_stop', '32123a', YEL, T(sx + rod[0], rod[1], (z + e)*sg), pb)

# ---------------------------------------------------------------- handover: both wagons are at the end of their travel there, so they stand against fixed buffers
def buffers(side):
    """crossbars over the tracks: the build wagon's deck runs against one (|z| 1360), the track wagon's loco against the other (|z| 2080);
    the supply train's first wagon at its home (|z| 2400)"""
    sg = 1 if side == 'A' else -1
    for nm, zf, d, xs, xc in (('bw', 1360.0, -1, (-1890.0, -1630.0), -1760.0), ('tl', 2080.0, 1, (-1570.0, -1310.0), -1440.0), ('st', 2400.0, -1, (-1570.0, -1310.0), -1440.0)):
        z = sg*(zf + 10*d)
        for x in xs:
            for k in range(3): add(f'{side}bf_{nm}{x:.0f}_{k}', '3004', DBG if k % 2 else LBG, T(x, -24*(k + 1), z) @ ROTZ)
            add(f'{side}bf_{nm}{x:.0f}_j', '3794b', DBG, T(x, -80, z) @ ROTZ)
        add(f'{side}bf_{nm}_bar', '32018', ORG, T(xc, -104, z))

# ---------------------------------------------------------------- index arm on a loco (loco frame: x forward, z across) and its posts on the ground
R_ROLL, R_POST, HALF, ARM = 14.0, 9.0, 20.0, 60.0
SEAT = np.sqrt((R_ROLL + R_POST)**2 - HALF**2)                       # wheel centre above the post centres when it sits in the notch
Y_POST = -114.0; Y_ROLL = Y_POST - SEAT
A_UP = 40.0                                                         # arm up while driving (deg)
def arm_angle(y_out): return float(np.degrees(np.arcsin((y_out - Y_ROLL)/ARM)))          # arm in the notch: slope (deg, + = tip above the output)
def arm(a, xo, yo, s, ang):
    """a(name, part, col, M): adds in the loco's hub frame. xo, yo: the free hub output; s: its side; ang: slope of the arm (deg)."""
    c, q = np.cos(np.radians(ang)), np.sin(np.radians(ang)); u = np.array([-c, -q, 0.0]); v = np.array([q, -c, 0.0])     # towards the hub's middle
    a('ix_ax', '4519', BLK, T(xo, yo, 74*s) @ R('y', 90) @ R('x', ang))
    M = np.eye(4); M[:3, 2] = u; M[:3, 1] = (0, 0, 1); M[:3, 0] = np.cross(M[:3, 1], M[:3, 2]); M[:3, 3] = np.array([xo, yo, 75*s]) + 30*u
    a('ix_arm', '32449', YEL, M); a('ix_b', '32123a', YEL, T(xo, yo, 65*s) @ R('z', ang)); a('ix_b2', '32123a', YEL, T(xo, yo, 85*s) @ R('z', ang))
    p = np.array([xo, yo, 0.0]) + ARM*u; w = np.eye(4); w[:3, 0] = (0, 0, -s); w[:3, 1] = v; w[:3, 2] = np.cross(w[:3, 0], w[:3, 1])
    w[:3, 3] = p + np.array([0, 0, 80.0*s]); a('ix_pin', '3749', LBG, w); a('ix_wh', '42610', LBG, T(p[0], p[1], 90*s))
def posts(tag, x, z, d):
    """notch with its middle at plan z (any value: the two blocks slide on their axle and are held by bushes); x: stud column of the foot, d: +-1 towards the track"""
    f = lambda n, p, c, M: add(f'{tag}_{n}', p, c, M); zc = 20*round(z/20) - 10; xa = x + 10*d                # zc: 10 mod 20
    for e in (-60, 60):
        for k in range(3): f(f'f{e}_{k}', '3004', DBG if k % 2 else LBG, T(x, -24*(k + 1), zc + e) @ ROTZ)
        f(f'p{e}', '3022', DBG, T(xa, -80, zc + e)); f(f'h{e}', '32064a', YEL, T(xa, -104, zc + e + 10))
    f('ax', '3708', BLK, T(xa, -94, zc + 10) @ ROTZ)
    for q in (-1, 1): f(f'blk{q}', '6536', ORG, T(xa, -94, z + 20*q) @ col3((0, 0, 1), (0, -1, 0), (1, 0, 0))); f(f'b{q}', '32123a', YEL, T(xa, -94, z + 35*q))
    f('b0', '3713', YEL, T(xa, -94, z))
