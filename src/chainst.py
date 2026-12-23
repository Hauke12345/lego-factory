"""Chain station: builds the track unit's drive set (3 sprockets + a closed 34-link chain) from single parts.

Geometry is written in the left track unit's robot frame (worker2: x right, y down, z back), in the pose where the finished
drive set sits exactly where the S4 supply wagon's guides take it over ("tilted" pose). The build table tilts 90 deg about a
hinge axle along robot y (lane direction) into its "horizontal" pose: stubs pointing up, chain plane horizontal, so the open
chain lies flat on the table while it is built link by link.

  table      : plates (Technic plates with holes carry the three stub axles), smooth tiles under the chain, the drive Move Hub
               underneath (output B -> bevel pair -> 24T -> 8T on the drive stub; output A -> rack -> transfer frame)
  stubs      : axles at the three sprocket axes, tips 2 LDU short of the S4 guide tips
  rods       : three push rods through the table behind the sprockets, on a thin-liftarm frame driven by the rack: they slide
               the finished drive set off the stubs onto the S4 guides (56 LDU)
  hinge      : 1x2 axle-hole Technic bricks under the table on an axle into the station's tilt Move Hub (fixed pedestal)
Links are added one at a time at the bottom run (slot = link 20 of worker2's loop), radially from outside, each new link
snapping its clips onto the bar of the tail (the 3873 clip opens towards the sprocket side, so links run clips-first:
worker2.link_flip); between insertions two driven sprockets turn the chain on by one pitch.
Validated in MuJoCo (sim/sync_sim.py): with only one driven sprocket the open chain's head lags by two links; with two driven
together and a guide channel every link stays on the loop. So:
  coupling   : idler z -80 and the drive stub carry 16T gears at x 28 joined by a 25-link 3711 chain over three bush rollers
  guides     : round 1x1 posts outside (arcs included) and inside on the straight runs (GUIDES)
Closing the loop (34th link): the fork in closer.py bends the chain's free head outward until four joints sit on their hard
stops (a 3873 joint bends outward only ~12 deg), link 34 goes straight in like every other link, then the fork's jaw presses
the head's hooks over its pins (sim/closing/fork_sim.py + straight.py: validated with physics and on the real meshes).
"""
import numpy as np
import asm2, worker2, lcheck
from asm2 import T, R, col3, add, P, LBG, DBG, BLK, WHT, RED, YEL, ORG, BLU

AT, PITCH, PER = worker2.track_path()
K_SLOT = 20                                       # worker2 link index in the insertion slot (bottom run, entering the driven idler)
X_TOP = -110.0                                    # table surface (the chain's inner edge)
X_HINGE, Z_HINGE = -60.0, 140.0                   # hinge axle (along robot y): on the ground stud grid (canonical z 60, height 110)
DRV = (-71.0, 0.0); IDL = [(-11.0, 80.0), (-11.0, -80.0)]
PO = col3((0, 1, 0), (1, 0, 0), (0, 0, -1))      # plate/brick: studs facing -x (towards the chain), long axis (local x) along robot y
PZ = col3((0, 0, 1), (1, 0, 0), (0, 1, 0))       # same, long axis along robot z
AXX = R('z', 0)                                   # axles: local x along robot x
THIN_Z = col3((1, 0, 0), (0, 1, 0), (0, 0, 1))   # thin liftarm: holes along local y ... set per use

def link_M(s):
    """worker2 link frame at loop parameter s (left unit)."""
    p, t = AT(s)
    out = -np.array([-t[1], t[0]])
    Z = np.array([0, t[0], t[1]]); Yv = np.array([0, out[0], out[1]]); X = np.cross(Yv, Z)
    M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2] = X, Yv, Z; M[:3, 3] = [-136, p[0], p[1]]
    return M @ worker2.link_flip(PITCH)
S_SLOT = K_SLOT*PITCH
MAG = np.array([0.0, 14.0, 0.0])                  # magazine step (radially out from the slot, +y)

import os as _os
_REC = np.load(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)), 'fork_motion.npz'))['rec']
_IO = int(np.argmax(_REC[:, 0])); _IP = int(np.argmin(_REC[:, 0]))
def head_bends(phase, s):
    """outward bend (deg) of joints k|k+1, k = 0..7, recorded in the physics test: phase 'out' (fork at s on its way out),
    'in' (on its way back) or 'flat' (s = 1 .. 0: the pressed chain straightens as the drive pulls it)."""
    if phase == 'out': r = _REC[:_IO + 1]; return np.array([np.interp(s, r[:, 0], r[:, k]) for k in range(1, 9)])
    if phase == 'in': r = _REC[_IO:_IP + 1][::-1]; return np.array([np.interp(s, r[:, 0], r[:, k]) for k in range(1, 9)])
    return _REC[_IP, 1:9]*s
def head_links(bends):
    """matrices of links 0..7 (slot empty, link 0's hooks at the slot's rear joint) with these joint bends."""
    G = np.eye(4); out = {}
    for k in range(7, -1, -1):
        J = (link_M(S_SLOT - (k + 1)*PITCH) @ np.array([0, 0, 16.0, 1]))[:3]; J = (G @ np.r_[J, 1])[:3]
        G = T(*J) @ R('x', bends[k]) @ T(*(-J)) @ G; out[k] = G @ link_M(S_SLOT - (k + 1)*PITCH)
    return out

def chain_links(n, adv):
    """links in place after n insertions, the chain advanced by `adv` pitches since the first one (adv = n - 1 + fraction).
    Link j (j = 0 first inserted) sits at loop parameter S_SLOT + (adv - j)*PITCH (it travels the loop direction +s)."""
    out = []
    for j in range(n):
        s = S_SLOT + (adv - j)*PITCH
        k = int(round((s/PITCH))) % 34                     # final worker2 index (identity of the slot it ends in)
        out.append((j, link_M(s)))
    return out

# ---------------------------------------------------------------- table
YR = [-1.0 + 20*k for k in range(-11, 3)]         # stud rows y -221 .. 39
ZC = [10.0 + 20*k for k in range(-12, 8)]         # stud columns z -230 .. 150
def _cells_gap(points, r=1):
    """cells touching corner points (2x2 around each)."""
    g = set()
    for y, z in points:
        for dy in (-10, 10):
            for dz in (-10, 10): g.add((y + dy, z + dz))
    return g
STUB_PTS = [DRV] + IDL
CC_ID = [(-31.0, -20.0), (-111.0, -20.0), (-91.0, -60.0)]; CC_N = 25     # coupling chain: outer roller, two inner rollers; links
ROD_PTS = [(-71.0, 20.0), (-31.0, 80.0), (-31.0, -80.0)]     # (the roller axles CC_ID end inside the bearing layer, closed on top)
# cut-outs: NOTCH = through the whole table (the closing fork's finger comes up from the ground, closer.py), EDGE = cells of the
# outer row left out for the fixed ledge, the queue guide and the fork's jaw (all standing on the ground)
NOTCH = {(-1.0, -50.0), (19.0, -50.0), (39.0, -50.0)}
EDGE = {(39.0, z) for z in (-130.0, -110.0, -90.0, -70.0, -30.0)}

def _row_runs(cells, axis):
    """split a set of cells into straight runs along robot y (axis 0) or z (axis 1)."""
    runs = []
    keyf = (lambda c: (c[1], c[0])) if axis == 0 else (lambda c: (c[0], c[1]))
    cs = sorted(cells, key=keyf); cur = []
    for c in cs:
        if cur and keyf(c)[0] == keyf(cur[-1])[0] and abs(keyf(c)[1] - keyf(cur[-1])[1] - 20) < 1e-6: cur.append(c)
        else:
            if cur: runs.append(cur)
            cur = [c]
    if cur: runs.append(cur)
    return runs

PLATES = {8: '3460', 6: '3666', 4: '3710', 3: '3623', 2: '3023', 1: '3024'}
TILES = {4: '2431', 3: '63864', 2: '3069b', 1: '3070b'}
def _lay(a, name, cells, x_top, axis, parts, col, stagger=True):
    k = 0
    for r, run in enumerate(_row_runs(cells, axis)):
        i = 0
        while i < len(run):
            cap = 4 if (stagger and i == 0 and r % 2) else 99          # brick bond: odd rows start with a short piece
            n = max(L for L in parts if L <= min(len(run) - i, cap))
            seg = run[i:i + n]; y = np.mean([c[0] for c in seg]); z = np.mean([c[1] for c in seg])
            Mo = PO if axis == 0 else PZ
            a(f'{name}{k}', parts[n], col, T(x_top, y, z) @ Mo); k += 1; i += n
    return k

IDM = IDL[1]                                      # driven sprocket: the idler at z -80 (the slot feeds straight onto it)
SHAFT = (-11.0, -120.0)                           # x-shaft: 24T meshing the 8T on the driven idler stub (40 apart)
X_GEAR = -76.0                                    # gear layer under the table (underside x -86)
M2O = (-36.0, -120.0)                             # chain motor output (x, z), axis along y, front face y -51 (2 plates below the table)
M1O = (-52.0, 80.0)                               # transfer motor output (x, z), axis along y, front face y -111
MOT_Y = col3((0, 0, -1), (1, 0, 0), (0, -1, 0))   # Boost motor: top (studs) -> -x (table), output along +y

# ---------------------------------------------------------------- coupling: idler z -80 and drive stub turn together, 1:1
# Two driven sprockets are enough (sim/sync_sim.py: head 5.9 LDU off with idm + drv driven, 8.9 with all three, 31.5 with one).
# 16T gears on both stubs, a 25-link 3711 chain around them, and three plain bushes as rollers (one pressing from outside, two
# inside): found by search over the plate-hole grid so that the loop closes with 6 LDU slack AND both 16T gears mesh with their
# axles at the same angle (0.6 deg off). 8T gears are no good here: the 3711 link's side bars would cut into their axle. Nothing
# runs along the bottom side any more, so the closing fork (closer.py) stays clear of the table's underside when it tilts.
X_CC = 28.0                                       # coupling plane, below the rods' tails (x <= 13.4)
R16 = 8/np.sin(np.pi/8)
def _spr_Ms():
    Q = []; worker2.build(M0=np.eye(4), tag='x', body='x', P=Q, modules={'trackL'})
    return [(q['name'].split('_spr_')[1], q['M']) for q in Q if '_spr_' in q['name']]
SPR_M = _spr_Ms()
def _cc_curve(rb):
    """closed belt curve (signed radii: the outer roller wraps the other way); rb: chain radius at the inner rollers (slack side)"""
    cen = [np.array(c) for c in (IDL[1], CC_ID[0], DRV, CC_ID[1], CC_ID[2])]; rad = [R16, -16.1, R16, rb, rb]; seg = []
    for i in range(5):
        p, q = cen[i], cen[(i + 1) % 5]; L = np.linalg.norm(q - p); u = (q - p)/L; m = np.array([u[1], -u[0]])
        s = (rad[i] - rad[(i + 1) % 5])/L; n = np.sqrt(1 - s*s)*m + s*u; seg.append((p + rad[i]*n, q + rad[(i + 1) % 5]*n))
    pc = []
    for i in range(5):
        j = (i + 1) % 5; p0, p1 = seg[i]; q = seg[j][0]; c = cen[j]; pc.append(('l', p0, p1, np.linalg.norm(p1 - p0)))
        a0 = np.arctan2(*(p1 - c)[::-1]); a1 = np.arctan2(*(q - c)[::-1]); sg = np.sign(rad[j]); da = ((a1 - a0)*sg) % (2*np.pi)
        pc.append(('a', c, a0, da*abs(rad[j]), sg, abs(rad[j])))
    per = sum(x[3] for x in pc)
    def at(u):
        u %= per
        for x in pc:
            if u <= x[3] + 1e-9:
                if x[0] == 'l': return x[1] + (x[2] - x[1])*u/x[3]
                b = x[2] + x[4]*u/x[5]; return x[1] + x[5]*np.array([np.cos(b), np.sin(b)])
            u -= x[3]
        return pc[0][1]
    return at, per
def _cc_walk(rb, u0):
    at, per = _cc_curve(rb); pts = [at(u0)]; u = u0
    for _ in range(CC_N):
        lo, hi = u, u + 26.0
        for _ in range(45):
            m = (lo + hi)/2
            if np.linalg.norm(at(m) - pts[-1]) < 16.0: lo = m
            else: hi = m
        u = (lo + hi)/2; pts.append(at(u))
    return pts, u - u0 - per
def _solve_rb():
    lo, hi = 12.0, 24.0
    for _ in range(40):
        m = (lo + hi)/2
        if _cc_walk(m, 0.0)[1] > 0: lo = m
        else: hi = m
    return (lo + hi)/2
CC_RB = _solve_rb(); CC_PHASE = 1.3             # CC_PHASE: chain start along the loop (LDU) that meshes with the gears at angle 0
def coupling(a, adv, body='ccoupl'):
    th = -30.0*adv; trav = -th/22.5*_cc_curve(CC_RB)[1]/CC_N           # chain travel (a tooth of the 16T = one link); drive turns negatively about +x
    pts, _ = _cc_walk(CC_RB, CC_PHASE - trav)     # the curve runs positively about +x (y -> z)
    for n, (y, z) in (('m', IDL[1]), ('d', DRV)): a(f'cg16_{n}', '4019', LBG, T(X_CC, y, z) @ R('x', th) @ R('y', 90))
    for n, c in enumerate(CC_ID): a(f'ccr{n}', '3713', LBG, T(X_CC, *c) @ R('x', th) @ R('y', 90))
    for k in range(CC_N):
        q0, q1 = pts[k], pts[k + 1]; t = (q1 - q0)/np.linalg.norm(q1 - q0); out = np.array([t[1], -t[0]])
        Z = np.array([0, t[0], t[1]]); Yv = -np.array([0, out[0], out[1]]); X = np.cross(Yv, Z)
        M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2] = X, Yv, Z; M[:3, 3] = [X_CC, q0[0], q0[1]]
        a(f'cc{k:02d}', '3711', DBG, M, body)

def table(a, adv=0.0):
    """a(name, part, colour, M): the table and everything fixed to it (robot frame, tilted pose). Its two Boost motors
    are powered from the tilt hub (ports C, D): no hub rides on the table. adv: chain advance in pitches (turns the drive train:
    sprockets 30 deg per link, 2 teeth; chain runs -z along the bottom run, so the driven idler turns negatively about +x)."""
    th_idl = -30.0*adv; th_sh = -th_idl*8/24          # 8T on the idler stub -> 24T on the x-shaft (opposite sense, 1/3);
                                                       # the 90-deg double-bevel pair turns the motor shaft (+y) at the shaft's rate
    allc = {(y, z) for y in YR for z in ZC} - NOTCH - EDGE
    tech = []
    techy = [('3709b', (-11.0, z)) for z in (80.0, -80.0, -120.0)]   # 2x4 along y, holes y -31 / -11 / 9: rod + idler stub, x-shaft
    techy.append(('3709b', (-91.0, -60.0)))                          # holes y -111 / -91 / -71: coupling roller
    techz = [('3709b', c) for c in ((-71.0, 20.0), (-31.0, -20.0), (-111.0, 0.0))]   # 2x4 along z: drive stub (0) + drive rod (20); two rollers
    tcells = set()
    for part, (y0, z0) in tech:
        for dy in (-10, 10):
            for k in range(8): tcells.add((y0 + dy, z0 - 70 + 20*k))
    for part, (y0, z0) in techy:
        for dz in (-10, 10):
            for k in range(4): tcells.add((y0 - 30 + 20*k, z0 + dz))
    for part, (y0, z0) in techz:
        for dy in (-10, 10):
            for k in range(4): tcells.add((y0 + dy, z0 - 30 + 20*k))
    holes = STUB_PTS + ROD_PTS
    tg = _cells_gap(holes); sg = _cells_gap([SHAFT])
    _lay(a, 'tile', allc - tg - set(GUIDE_CELLS) - set(MOUTH_CELLS), X_TOP, 1, TILES, LBG)   # smooth top (posts stand in the gaps)
    _lay(a, 'L1_p', allc - tg, X_TOP + 8, 0, PLATES, DBG)            # plates along y, 2x2 gaps where axles/rods pass
    for part, (y0, z0) in tech: a(f'L2_t{y0:.0f}_{z0:.0f}', part, YEL, T(X_TOP + 16, y0, z0) @ PZ)
    for part, (y0, z0) in techz: a(f'L2_z{y0:.0f}_{z0:.0f}', part, YEL, T(X_TOP + 16, y0, z0) @ PZ)
    for part, (y0, z0) in techy: a(f'L2_t{y0:.0f}_{z0:.0f}', part, YEL, T(X_TOP + 16, y0, z0) @ PO)
    _lay(a, 'L2_p', allc - tcells, X_TOP + 16, 1, PLATES, LBG)       # Technic plates (the bearings) + plates along z
    # stubs (axles in the Technic-plate holes; sprockets ride on them): idm and drv long, down to the coupling chain; idp free
    for i, (y, z) in enumerate([DRV] + IDL):
        drv = (y, z) == IDM; free = (y, z) == IDL[0]
        a(f'stub{i}', '32073' if free else '3737', BLK, T(-110 if free else -60, y, z) @ R('x', th_idl))
        if drv: a('g8', '3647', LBG, T(X_GEAR, y, z) @ R('x', th_idl) @ R('y', 90))
        else: a(f'stubb{i}', '32123a', YEL, T(-81, y, z) @ R('y', 90))
    for n, c in enumerate(CC_ID):                                        # roller axles, 6L: -93.5 .. 26.5, stopped by the plate layer above
        a(f'stubC{n}', '3706', BLK, T(-33.5, *c) @ R('x', th_idl)); a(f'stubCb{n}', '32123a', YEL, T(-81, *c) @ R('x', th_idl) @ R('y', 90))
    coupling(a, adv)
    # chain drive: Boost motor -> bevel pair -> x-shaft -> 24T -> 8T on the driven idler stub
    a('shaft', '32073', BLK, T(-44, *SHAFT) @ R('x', th_sh))                        # 5L: -94 .. 6 (bearing in the Technic plate)
    a('g24', '3648b', LBG, T(X_GEAR, *SHAFT) @ R('x', th_sh) @ R('y', 90))
    a('bevS', '32269', LBG, T(M2O[0] + 30, *SHAFT) @ R('x', th_sh) @ R('y', 90))    # crossing at x -52; double bevels 30 from it
    for k in range(2): a(f'm2sh{k}', '3020', DBG, T(-86 + 8*k, -131, M2O[1]) @ PO)   # 2x4 shims under the motor's studs
    a('m2', '26913', WHT, T(-70, -111, M2O[1]) @ MOT_Y)              # front y -51
    a('m2ax', '3704', BLK, T(M2O[0], -51, M2O[1]) @ R('y', th_sh) @ R('z', 90))     # 2L: y -71 .. -31
    a('bevM', '32269', LBG, T(M2O[0], SHAFT[0] - 30, M2O[1]) @ R('y', th_sh) @ R('x', 90))
    # transfer motor (crank in the plane y -111 .. -81)
    a('m1', '26913', WHT, T(-86, -171, M1O[1]) @ MOT_Y)              # front y -111
    guides(a)
    # hinge: axle-hole bricks under the table, axle along y
    for y in (-201.0, -41.0, 19.0):
        for k in range(2): a(f'hs{y:.0f}_{k}', '3023', DBG, T(-86 + 8*k, y, Z_HINGE) @ PZ)
        a(f'hb{y:.0f}', '32064b', DBG, T(-70, y, Z_HINGE) @ PZ)

# ---------------------------------------------------------------- transfer: rods + frame + crank
XFER = 39.0                                       # rod travel = drive-set travel: 39 out, onto the S4 guides, just clear of the next unit's axle ends (more: a rod's bush meets the 8T gear)
SET_OUT = XFER
ROD_TIP = -126.6                                  # rod tips touch the sprocket faces (they carry the sprockets when the table lies flat)
RODS = {'A': (-71.0, 20.0), 'B': (-31.0, 80.0), 'C': (-31.0, -80.0)}
RCR, LCR = 40.0, 40.0                             # crank radius, conrod length (thin 3L, axle holes at both ends)
Z_SL = 40.0                                       # slider pin: 6536 on rod A, pin hole along y at z 40
X_SL0 = -16.6                                     # slider x with the rods back
def _crank_P(ph):
    """crank pin Q (x, z) and slider x for crank angle ph (from +x towards -z)."""
    Q = np.array(M1O) + RCR*np.array([np.cos(ph), -np.sin(ph)]); dz = Q[1] - Z_SL
    return Q, Q[0] - np.sqrt(max(LCR**2 - dz*dz, 0))
def crank_phi(u):
    """crank angle for slider travel u (0 .. XFER), near the toggle with the rods back."""
    target = X_SL0 - u; lo, hi = 0.0, np.radians(80)
    for _ in range(60):
        mid = (lo + hi)/2
        if _crank_P(mid)[1] > target: lo = mid
        else: hi = mid
    return (lo + hi)/2
def _frame(dz_local, ylocal):
    """liftarm frame: local z along dz_local, local y along ylocal."""
    z = np.asarray(dz_local, float); y = np.asarray(ylocal, float); return col3(np.cross(y, z), y, z)
BAR = col3((0, -1, 0), (1, 0, 0), (0, 0, 1))      # thin liftarm, holes along x, length along z
ARM_Y = col3((0, 0, 1), (1, 0, 0), (0, 1, 0))     # thin liftarm, holes along x, length along y
ALONG_Z = R('y', 90)                              # axles / bushes / gears with local axis -> robot x ... (local z -> x)
def transfer(a, u, body='xfer'):
    """push rods at travel u (0 = back). Rod A carries the slider (6536) and the arm to the bar that carries rods B, C."""
    b = lambda n, p, c, M: a(n, p, c, M, body)
    for k, (y, z) in RODS.items(): b(f'rod{k}', '44294', LBG, T(ROD_TIP + 70 - u, y, z))
    b('slider', '6536', DBG, T(X_SL0 - u, -71, 20) @ R('x', 90))         # axle hole on rod A, pin hole (z 40) along y
    b('arm', '6632', RED, T(8.4 - u, -71, 20) @ ARM_Y)                 # rod A (axle hole) .. joint (axle hole), 40 apart
    b('bar', '40490', RED, T(-6.6 - u, -31, 0) @ BAR)                   # thick 9L: rods B, C (160 apart), joint
    b('armpin', '3749', BLK, T(3.4 - u, -31, 20))                      # pin half in the bar, axle half in the arm
    for k, xs in (('A', (-1.6,)), ('B', (-21.6, 8.4)), ('C', (-21.6, 8.4))):
        y, z = RODS[k]
        for x in xs: b(f'rb{k}{x}', '32123a', YEL, T(x - u, y, z) @ ALONG_Z)

def crank(a, u, body='crank'):
    """double thin crank (32449 x2: axle hole on the motor axle, round hole 40 out) in y -111 .. -91, axle-pin crank pin,
    thin 3L conrod (y -91 .. -81) to an axle-pin in the slider's pin hole."""
    ph = crank_phi(u); Q, px = _crank_P(ph); C = np.array(M1O)
    dQ = np.array([np.cos(ph), 0.0, -np.sin(ph)])
    a('cr_ax', '3704', BLK, T(C[0], -111, C[1]) @ R('z', 90), body)          # 2L: y -131 .. -91 (20 in the motor output)
    for y in (-106, -96): a(f'cr_arm{y}', '32449', ORG, T(C[0], y, C[1]) @ _frame(dQ, (0, 1, 0)) @ T(0, 0, 30), body)
    a('cr_pin', '3749', BLK, T(Q[0], -91, Q[1]) @ R('z', 90), body)          # pin half in the cranks, axle half in the conrod
    dP = np.array([px - Q[0], 0.0, Z_SL - Q[1]])/LCR
    a('conrod', '6632', ORG, T(Q[0], -86, Q[1]) @ _frame(dP, (0, 1, 0)), 'conrod')
    a('sl_pin', '3749', BLK, T(px, -81, Z_SL) @ R('z', -90), 'conrod')      # pin half in the slider's pin hole, axle half in the conrod
    return ph

def drive_set(a, n=34, adv=33.0, sprockets=True):
    if sprockets:
        Q = []; worker2.build(M0=np.eye(4), tag='x', body='x', P=Q, modules={'trackL'})
        for q in Q:
            if '_spr_' in q['name']: a(q['name'].split('tkL')[1], q['part'], q['col'], q['M'])
    for j, M in chain_links(n, adv): a(f'link{j:02d}', '3873', BLK, M)

def hinge_M(theta):
    """table pose: theta 0 = tilted (stubs towards S4), 90 = horizontal (stubs up). Rotation about the hinge axle (robot y)."""
    return T(X_HINGE, 0, Z_HINGE) @ R('y', -theta) @ T(-X_HINGE, 0, -Z_HINGE)

# ---------------------------------------------------------------- chain guides (the open chain is pushed round the loop)
SLOT_ZONE = (-100.0, -40.0)                       # bottom-run z range kept open for the slot and the magazine mouth
def _outline():
    ss = np.linspace(0, PER, 1200, endpoint=False)
    pts = np.array([AT(s)[0] for s in ss]); return pts
_LV = None
def link_cloud(xr=(-154.0, -110.0)):
    """(y, z) of every tread-link vertex in the post height range, the closed chain sampled over one pitch of travel."""
    global _LV
    if _LV is None:
        import ldr
        V = np.array([v for t in ldr.part('3873')['tris'] for v in t], float); V = np.unique(V.round(2), axis=0)
        Vh = np.c_[V, np.ones(len(V))]; out = []
        for f in np.linspace(0, 1, 8, endpoint=False):
            for k in range(34):
                W = (link_M((k + f)*PITCH) @ Vh.T).T[:, :3]
                out.append(W[(W[:, 0] >= xr[0]) & (W[:, 0] <= xr[1])][:, 1:])
        _LV = np.concatenate(out)
    return _LV
def guide_cells(gap=(0.6, 6.0)):
    """grid cells (stud centres) for square posts just outside the chain's outer faces (real link geometry, all phases)."""
    pts = _outline(); from matplotlib.path import Path as _P
    inside = _P(pts); LV = link_cloud()
    out = []
    for y in YR:
        for z in ZC:
            if inside.contains_point((y, z)): continue
            dy_ = np.maximum(np.abs(LV[:, 0] - y) - 10, 0); dz_ = np.maximum(np.abs(LV[:, 1] - z) - 10, 0)
            d = np.min(np.hypot(dy_, dz_))                           # square 1x1 post to the nearest link point
            if not (gap[0] <= d <= gap[1]): continue
            if y > 19 and SLOT_ZONE[0] - 10 <= z <= SLOT_ZONE[1] + 10: continue
            out.append((y, z))
    return out
# guide channel (validated in MuJoCo: all three sprockets driven + guides keep the open chain on its path, the free head
# arrives at the slot within 5 LDU). Round 1x1 posts, chosen on the stud / half-stud (jumper) lattice from the real link
# geometry over a whole pitch of travel: outside the loop 2 .. 2.3 LDU from the links (arcs included), inside on the straights
# 1 .. 5 LDU, clear of the sprockets, stubs and rods; the outer bottom-left (feed row, pusher, closing fork) stays open.
# 'd' = on a stud of the bottom plate layer, 'jy'/'jz' = on a jumper (1x2, centre stud) along y / z in the tile layer.
GUIDES = [(-81.0, 70.0, 'd'), (-51.0, 50.0, 'jy'), (-51.0, 110.0, 'jy'), (9.0, 130.0, 'jy'), (39.0, 100.0, 'jz'), (39.0, 60.0, 'jz'), (-1.0, 30.0, 'd'), (39.0, 30.0, 'd'), (-1.0, 0.0, 'jz'), (39.0, 0.0, 'jz'), (-1.0, -30.0, 'd'), (9.0, -130.0, 'jy'), (-31.0, -130.0, 'jy'), (-61.0, -100.0, 'jz'), (-51.0, -50.0, 'jy'), (-81.0, -70.0, 'd'), (-111.0, -30.0, 'jy'), (-121.0, 20.0, 'jz')]
def _post_cells(y, z, k):
    return [(y, z)] if k == 'd' else ([(y - 10, z), (y + 10, z)] if k == 'jy' else [(y, z - 10), (y, z + 10)])
GUIDE_CELLS = [c for y, z, k in GUIDES for c in _post_cells(y, z, k)]
MOUTH_CELLS = []                                   # the slot mouth is guided from the ground (closer.py: ledge guide, fork jaw)
LOW = {(9.0, 130.0), (-51.0, 110.0), (39.0, 100.0)}               # nearest the hinge: shorter, or they swing through the finished chain when the table tilts back
def guides(a):
    """two-high round 1x1 posts (on a jumper they start one plate higher)."""
    for y, z, k in GUIDES:
        x0 = -102.0
        if k != 'd':
            a(f'gj{y:.0f}_{z:.0f}', '3794b', DBG, T(-110, y, z) @ (PO if k == 'jy' else PZ)); x0 = -110.0
        a(f'gp{y:.0f}_{z:.0f}_0', '3062b', DBG, T(x0 - 24, y, z) @ PO)
        if (y, z) in LOW: a(f'gp{y:.0f}_{z:.0f}_1', '6141', DBG, T(x0 - 32, y, z) @ PO)
        else: a(f'gp{y:.0f}_{z:.0f}_1', '3062b', DBG, T(x0 - 48, y, z) @ PO)
