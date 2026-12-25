"""Track-unit line, laid out beside the long lead-ins of track lanes A and B (side B is the mirror image).

  build lane TA (x -1790): one open build wagon per side shuttles S0 .. S7, then down to the handover beside the lead-in
  supply lane SA (x -1450, upstream of the lead-in): an eight-wagon supply train, one wagon per station, a ninth with loose sprockets ('X')
      and the loco behind; parked during the build; after S7 it backs off to be restocked (S7 and X at the chain station)
  stations: S0 hub pin -> build wagon's holder, S1 upright 13L beam + drive axle, S2 two long pins, S3 T-beam, S4 two pins, S5 9L foot beam,
      S6 idler axles, S7 drive set (3 sprockets with the closed chain, from the chain station)
  handover (z 1520): the build wagon's own plungers slide the finished unit onto the waiting track wagon's guides.
All pushes by crank pushers (asm2 cell mechanism) on baseplates; each wagon is a rails cart pulled by its own loco.
"""
import numpy as np
import asm2, rails, tunit, lcheck
from asm2 import T, R, add, P, LBG, DBG, YEL
from rails import SEG
import dock

ZREF = 1520.0                                   # handover |z| (track wagon parked there on the lead-in)
PITCH = 300 + 2*rails.ARM + 16                  # coupled cart centres
Z0 = 2560.0
ZK = [Z0 + k*PITCH for k in range(8)]           # station |z|, S0 .. S7 (S7 furthest out: the chain station sits beyond it)
ZT0, LT = 5980.0, 15*SEG                        # build lane: start |z|, length
ZS0, LS = 11720.0, 29*SEG                        # supply lane (reaches past the chain station)
REFILL = 1296.0                                 # supply train backs off this far to be restocked
for side, sg in (('A', 1), ('B', -1)):
    rails.STRAIGHT['T' + side] = ((-1790.0, sg*ZT0), (0.0, -sg), LT)
    rails.STRAIGHT['S' + side] = ((-1450.0, sg*ZS0), (0.0, -sg), LS)
    rails._PATHS.pop('T' + side, None); rails._PATHS.pop('S' + side, None)

def s_lead(z): return rails.LEAD['A']*SEG + 260 + rails.RC - z             # lane A/B lead-in parameter of |z|
S_H = s_lead(ZREF)
def s_T(z): return ZT0 - z
def s_S(z): return ZS0 - z

# pushers: canonical XM offset from the cart's sx (-40) and ZM; contact faces checked in tunit tests
# long-stroke cranks (rc 60): the faces stand 64 back from the retracted yokes, so a backing-off supply train passes every pusher
SUP_PUSH = {'pin': (40, 590), 'tpin': (-100, 590), 'hpin': (-160, 610), 'vbeam': (-20, 590), 'tee': (-80, 590), 'hbeam': (-160, 610), 'axles': (-140, 610), 'driveset': (-140, 610)}
RCS = 60
H_PUSH = (-90, 370)                               # handover (B-type pusher, pushes +z; long-stroke crank)
trs = tunit.trs
def e_sup(stage, theta): return float(np.clip(asm2.face_z(theta, SUP_PUSH[stage][1], RCS) - (SUP_PUSH[stage][1] - 190), 0, trs(stage)))
def e_hand(theta): return float(np.clip(tunit.TRH - (asm2.face_z(theta, H_PUSH[1], RCS) - (H_PUSH[1] - 190)), 0, tunit.TRH))

MIR = np.diag([1.0, 1.0, -1.0, 1.0])
def _mirror_new(n0, keep=()):
    """side B: mirror the parts added since n0 (z -> -z, proper rotation), except bodies in keep."""
    for p in P[n0:]:
        if p['body'] in keep: continue
        p['M'] = MIR @ p['M'] @ MIR

_FLIP = {}
def _bflip(part):
    """side-B placement of a station part: plain conjugation mirrors it along its local z; parts lopsided along z (but
    symmetric along x: tread links, motors, hubs) are mirrored along local x instead (extra half turn about local y)."""
    if part not in _FLIP:
        w = lcheck.world_tris(dict(name='x', part=part, col=0, M=np.eye(4), body='x')).reshape(-1, 3)
        zs = abs(w[:, 2].min() + w[:, 2].max()) > 0.5; xs = abs(w[:, 0].min() + w[:, 0].max()) < 0.5
        _FLIP[part] = (zs and xs) or part in ('26913', '26910', '21980')
    return _FLIP[part]

def _place_canon(n0, G):
    for p in P[n0:]: p['M'] = G @ p['M']

def cart_G(lane, s, zc):
    return rails.cart_frame(lane, s) @ np.linalg.inv(rails.frame((-40.0, zc), (1.0, 0.0)))

def _snap(G, XM, side):
    """shift the pusher along the lane so its frame bricks land on the baseplate studs (world z = 10 mod 20 for XM)."""
    w = G @ np.array([XM, 0, 0, 1.0]); z = w[2]
    zt = 20*np.round((z - 10)/20) + 10; return XM + (z - zt)*(1 if side == 'A' else -1)

def unit_parts(side, Mu, stages, body, tag):
    if side == 'A': return tunit.unit_parts(Mu, stages, tag=tag, body=body)
    # side B: the right unit, mirrored placement of a right track module
    import worker2
    Q = []; worker2.build(M0=Mu, tag=tag, body=body, P=Q, modules={'trackR'})
    out = []
    for q in Q:
        n = q['name'].split('tkR', 1)[1]
        st = next((s for s, keys in tunit._GROUPS.items() if any(n.startswith(k) for k in keys)), None)
        if st in stages: out.append(q)
    return out

DSET_OUT = 39.0                                   # the chain station leaves the drive set 39 out on the S4 guides (pads reach it after 17)
def part_off(stage, e): return min(e, DSET_OUT) if stage == 'driveset' else e

def unit_M(side, dz):
    sg = 1 if side == 'A' else -1
    return T(0, 0, sg*dz) @ asm2.core_M0(0.0)                               # unit at canonical sx = -40 (core at px 0)

GWALL = (-1860.0, 2350.0, 19)                     # face x, first z (studs: 0 mod 20), number of 160 long bays
def guide_wall(side, GW=None, tag='gw', flip=False, ext=0):
    """buttressed brick wall with a tiled rail behind the build wagon's lane. The pushers press the parts on from the other side; the wagon
    weighs about 2 N and would tip over, so its columns lean on this rail (2 LDU of air while it drives)."""
    n00 = len(P); xf, z0, n = GW or GWALL; sg = 1 if side == 'A' else -1; Q = R('y', 90)
    def a(nm, part, col, x, y, z, rot=False): add(f'{side}{tag}_{nm}', part, col, T(x, y, sg*z) @ (Q if rot else np.eye(4)))
    for i in range(n):
        c = z0 + 80 + 160*i; xb = xf - 40; w = xb - 20                                            # buttress centre, wall centre plane
        for k in range(8):
            y = -24.0*(k + 1); col = DBG if k % 2 else LBG; step = (0, 0, 0, 0, 1, 1, 2, 2)[k]
            if k % 2 == 0:
                part, L = (('3007', 160), ('2456', 120), ('3001', 80))[step]; a(f'b{i}_{k}', part, col, xb - L/2, y, c)
                if i < n - 1: a(f'w{i}_{k}', '2456', col, w, y, c + 80, True)
            else:
                part, L = (('2456', 120), ('3001', 80), ('3003', 40))[step]; a(f'b{i}_{k}', part, col, xb - 40 - L/2, y, c); a(f'w{i}_{k}', '3007', col, w, y, c, True)
            if k % 2 == 0:
                for j, zz in ((0, z0 + 30), (n - 1, z0 + 160*n - 30)):
                    if i == j: a(f'e{i}_{k}', '3002', col, w, y, zz, True)
        if i < n - 1: a(f'p0_{i}', '3034', DBG, xf - 40, -200, c + 80, True)
        if ext: a(f'p1_{i}', '3035', LBG, xf - 20, -208, c, True)                               # the rail one stud further out
        else: a(f'p1_{i}', '3034', LBG, xf - 20, -208, c, True); a(f'p2_{i}', '3460', LBG, xf - 50, -208, c, True)      # the rail stands two studs in front of the wall: room for the track's tiles and the loco's gears
        for d in (-40, 40):
            add(f'{side}{tag}_s{i}_{d}', '30414', DBG, T(xf - 10 + ext, -232, sg*(c + d)) @ R('y', GW_ROT)); [a(f'r{i}_{d}_{q}', '3010', DBG, xf - q, -232, c + d, True) for q in ((10, 30, 50) if ext else (30, 50))]
        if ext or i < n - 1:
            for d in ((-40, 40) if ext else (40, 120)): a(f't{i}_{d}', '2431', YEL, 0, 0, 0); P[-1]['M'] = T(xf + 8 + ext, -222, sg*(c + d + 0)) @ GW_TILE
    for zz, nm in ((z0 + 40, 'a'), (z0 + 160*n - 40, 'z')): a(f'p0_{nm}', '3020', DBG, xf - 40, -200, zz, True)
    if flip:                                                                                  # same wall facing -x
        C = T(xf, 0, sg*(z0 + 80*n)); C = C @ R('y', 180) @ np.linalg.inv(C)
        for p in P[n00:]: p['M'] = C @ p['M']
HWALL = (-1360.0, 1350.0, 2)                      # behind the track wagon at the handover: the unit's friction on the guides would tip it
GW_ROT = -90
GW_TILE = asm2.col3((0, 0, 1), (-1, 0, 0), (0, -1, 0))                             # tile 1x4 upright, its face towards the lane (+x)

def hold_z(side):
    """world z of the parked supply wagons' middles"""
    return [float((cart_G('S' + side, s_S(ZK[k]), 260.0*(1 if side == 'A' else -1)) @ np.array([-30.0, 0, 0, 1]))[2]) for k in range(len(ZK))]
def index_z(k):
    """|z| of the index arm's wheel when the build wagon stands at station k"""
    W = rails._loco_frame('TA', rails.loco_s('TA', s_T(ZK[k])))
    return float((W @ np.array([rails.AX_F - rails.LOCO_MID - dock.ARM*np.cos(np.radians(IX_SEAT)), 0, 0, 1.0]))[2])
IX_SEAT = dock.arm_angle(rails.LOCO_YB - 30)
def index_posts(side):
    sg = 1 if side == 'A' else -1
    for k in range(len(ZK)): dock.posts(f'{side}ix{k}', -1890.0, sg*index_z(k), 1)
OFF0 = 0.0                                        # film only: the build wagon stops this far (LDU) from its station until the arm has settled it
def index_state(tau):
    """(slope of the arm, how far the wagon still is off): down at the end of a drive, settled by the first 0.45 s of the push (free travel of the tool), up again while the tool goes back"""
    for t0, t1, kind, dat in SEQ:
        if kind == 'push' and t0 - 0.2 <= tau < t0 + 1.95:
            up = max(1 - _ez((tau - t0 + 0.2)/0.25), _ez((tau - t0 - 1.65)/0.3)); off = OFF0*(1 - _ez((tau - t0 - 0.05)/0.4))
            h = np.sqrt((dock.R_ROLL + dock.R_POST)**2 - (dock.HALF - min(abs(off), dock.HALF))**2) - dock.SEAT      # the wheel rides on a post while the wagon is off
            return IX_SEAT + max((dock.A_UP - IX_SEAT)*up, float(np.degrees(np.arcsin(h/dock.ARM)))), off
    return dock.A_UP, OFF0 if tau < SEQ[1][0] else 0.0

def build_side(side, st):
    """st: bz (build wagon |z|), eh, stages (done on the build wagon), unit (True if a unit is on the build wagon),
    cur (stage being pushed or None), ce (its supply offset), ctheta, htheta, train_dz (supply train backed off by),
    loaded (set of stages whose part is still on its supply wagon)."""
    sg = 1 if side == 'A' else -1
    guide_wall(side); dock.buffers(side); index_posts(side)
    dock.hold_downs(f'{side}hd', hold_z(side), -1710.0); guide_wall(side, HWALL, 'hw', True, 20)
    # ---- build wagon + unit
    off = st.get('ix_off', 0.0); rails.IDX['T' + side] = st.get('ix_ang', dock.A_UP)
    def bld(sx0):
        n0 = len(P); tunit.build_wagon(sx0, st['eh'], body=f'bwag{side}', pb=f'hplung{side}')
        if side == 'B': _mirror_new(n0)
        for p in P[n0:]: p['name'] = side + p['name']
        if st['unit']:
            for q in unit_parts(side, unit_M(side, st['eh']), st['stages'], f'bunit{side}', f'tu{side}'): P.append(q)
        if st['cur'] and st['cur'] not in st['stages']:
            for q in unit_parts(side, unit_M(side, part_off(st['cur'], st['ce'])), [st['cur']], f'part{side}', f'tp{side}'):
                q['body'] = f'part{side}'; q['M'] = T(-off, 0, 0) @ q['M']; P.append(q)      # (the tool holds it, not the wagon)
    rails.cart('T' + side, s_T(st['bz']) + off, bld, -40.0, f'bwag{side}', f'bw{side}')
    rails.loco_at('T' + side, s_T(st['bz']) + off, f'bloco{side}', f'bloco{side}', f'bw{side}', f'bwag{side}')
    lcheck.RESTING.update({f'bwag{side}': 'rolls on the rails', f'hplung{side}': 'slides in the build-wagon walls',
                           f'bunit{side}': 'hangs on the build stubs', f'part{side}': 'held by the supply tooling'})
    # ---- supply train
    for k, stage in enumerate(tunit.STAGES):
        z = ZK[k] + st['train_dz']; s = s_S(z)
        e = st['ce'] if st['cur'] == stage else trs(stage)
        def sbld(sx0, stage=stage, e=e):
            n0 = len(P); tunit.SUPPLY[stage](sx0, e, body=f'swag{side}{k}', pb=f'splung{side}{k}')
            if side == 'B': _mirror_new(n0)
            for p in P[n0:]: p['name'] = side + p['name']
            if stage in st['loaded'] and not (st['cur'] == stage and st['ce'] <= 0):
                for q in unit_parts(side, unit_M(side, part_off(stage, e)), [stage], f'spart{side}{k}', f'ts{side}{k}'):
                    q['M'] = T(sx0 + 40, 0, 0) @ q['M']; q['body'] = f'spart{side}{k}'; P.append(q)
        rails.cart('S' + side, s, sbld, -40.0, f'swag{side}{k}', f'sw{side}{k}')
        lcheck.RESTING.update({f'swag{side}{k}': 'rolls on the rails', f'splung{side}{k}': 'slides in the supply-wagon walls',
                               f'spart{side}{k}': 'held by the supply tooling'})
        if k > 0:                                                            # magnet coupling: this wagon's front to the rear of the one ahead (k-1)
            sf = s_S(ZK[k - 1] + st['train_dz'])
            front = (rails.cart_frame('S' + side, s) @ np.array([150, -84, 10, 1.0]))[:3]
            rear = rails.cart_stud('S' + side, sf)
            d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
            rails.coupler_at(front, d, f'sc{side}{k}f', f'swag{side}{k}'); rails.coupler_at(rear, -d, f'sc{side}{k}r', f'swag{side}{k - 1}')
    # S5: loose sprockets for the chain station, behind S4
    z5 = ZK[-1] + PITCH + st['train_dz']; s5 = s_S(z5)
    def sbld5(sx0):
        n0 = len(P); tunit.supply_sprockets(sx0, st['s5e'], body=f'swag{side}X', pb=f'splung{side}X', name='sp5')
        if side == 'B': _mirror_new(n0)
        for p in P[n0:]: p['name'] = side + p['name']
        if st['s5_loaded'] or st['s5theta'] < np.pi:
            if st['s5_loaded'] and st['s5e'] > 0:
                for q in unit_parts(side, unit_M(side, st['s5e']), ['driveset'], f'spart{side}X', f'ts{side}X'):
                    if '_spr_' in q['name']: q['M'] = T(sx0 + 40, 0, 0) @ q['M']; q['body'] = f'spart{side}X'; P.append(q)
    rails.cart('S' + side, s5, sbld5, -40.0, f'swag{side}X', f'sw{side}X')
    lcheck.RESTING.update({f'swag{side}X': 'rolls on the rails', f'splung{side}X': 'slides in the supply-wagon walls',
                           f'spart{side}X': 'held by the supply tooling'})
    sf = s_S(ZK[-1] + st['train_dz'])
    front = (rails.cart_frame('S' + side, s5) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud('S' + side, sf)
    d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
    rails.coupler_at(front, d, f'sc{side}Xf', f'swag{side}X'); rails.coupler_at(rear, -d, f'sc{side}Xr', f'swag{side}{len(ZK) - 1}')
    rails.loco_at('S' + side, s5, f'sloco{side}', f'sloco{side}', f'sw{side}X', f'swag{side}X')
    # ---- pushers (canonical in the parked supply wagon's frame, on the stud grid)
    for k, stage in enumerate(tunit.STAGES):
        G = cart_G('S' + side, s_S(ZK[k]), 260.0*sg)
        dx, ZM = SUP_PUSH[stage]; th = st['ctheta'] if st['cur'] == stage else np.pi
        XM = _snap(G if side == 'A' else G @ MIR, -40 + dx, side)
        n0 = len(P); asm2.pusher('A', th, XM=XM, ZM=ZM, tag=f'S{side}{k}', rc=RCS)
        if side == 'B': _mirror_new(n0)
        _place_canon(n0, G if side == 'A' else G)
    G = cart_G('T' + side, s_T(ZREF), -80.0*sg)
    XM = _snap(G, -40 + H_PUSH[0], side)
    n0 = len(P); asm2.pusher('B', st['htheta'], XM=XM, ZM=H_PUSH[1], tag=f'H{side}', rc=RCS)
    if side == 'B': _mirror_new(n0)
    _place_canon(n0, G)
    # ---- chain station at the refill stop (+ the pusher that moves S5's sprockets onto its table)
    if st.get('chain', True):
        import cstation
        G = cart_G('S' + side, s_S(ZK[-1] + REFILL), 260.0*sg)
        n0 = len(P); cstation.build_canon(cstation.state(st['u_ref']), st)
        XM = _snap(G if side == 'A' else G @ MIR, -40 + SUP_PUSH['driveset'][0], side)
        asm2.pusher('A', st['s5theta'], XM=XM, ZM=SUP_PUSH['driveset'][1], tag=f'C{side}', rc=RCS)
        if side == 'B':                                # mirrored placement; parts whose local z extent is lopsided are re-centred
            for p in P[n0:]:
                p['M'] = MIR @ p['M'] @ MIR
                if p['name'].startswith('cs_') and _bflip(p['part']): p['M'] = p['M'] @ R('y', 180)
        _place_canon(n0, G)
        CB = {'ctable', 'cxfer', 'ccrank', 'cconrod', 'cdsetdrv', 'cdsetidf', 'cdsetidb', 'cchain', 'cbelt', 'cqueue', 'cbelt0', 'cbelt1', 'ccoupl',
              'cfork', 'cforkm', 'cfeed', 'cflag', 'cfcon', 'cfcrank'}
        for p in P[n0:]:
            if p['name'].startswith('cs_'): p['name'] = side + p['name']
            if p['body'] in CB: p['body'] = side + p['body']
        for k_ in CB: lcheck.RESTING[side + k_] = lcheck.RESTING.get(k_, 'moving station part')

def layout(taken):
    """tracks, tile carpets and the baseplate cells this line needs (returned)."""
    import stops
    for side in 'AB':
        for z in hold_z(side):
            for d in (-80, 80): zc = 20*round((z - 10)/20) + 10 + d; stops.reserve(taken, -1380.0, -1340.0, zc - 40, zc + 40)       # feet of the hold-down beams
    cells = set()
    for side in ('A', 'B'):
        for L in ('T' + side, 'S' + side):
            rails.track(L); rails.tiles(L, taken); cells |= rails.baseplates(L)
    return cells

# ---------------------------------------------------------------- timeline (absolute seconds in the robot cycle)
T_HAND = 26.5                                   # handover push starts (track wagon back at the lead-in, during 'drive')
SEQ = []                                         # (tau0, tau1, kind, data) relative to the build wagon leaving the handover
def _seq():
    out = [(0.0, 2.5, 'move', (ZREF, ZK[0]))]; t = 2.5; n = len(tunit.STAGES)
    for k, stage in enumerate(tunit.STAGES):
        out.append((t, t + 1.2, 'push', stage)); out.append((t + 1.2, t + 1.95, 'retract', stage)); t += 1.95
        z1 = ZK[k + 1] if k + 1 < n else ZREF; dur = 0.9 if k + 1 < n else 20.0          # not before the track wagon has left the handover (11.7 s)
        out.append((t, t + dur, 'move', (ZK[k], z1))); t += dur
    return out
SEQ = _seq(); T_LEAVE = 30.0                      # build wagon leaves the handover (tau = 0)
T_HAND = 26.5                                     # handover push starts (absolute cycle time, during the robot's 'drive')

def _ez(x): return 0.5 - 0.5*np.cos(np.pi*np.clip(x, 0, 1))

# refill stop (u: seconds from the build wagon leaving S4): S4 at the chain station takes the drive set, then S5 brings sprockets
REF = dict(back=(0.0, 3.5), up1=(3.5, 5.5), push=(5.5, 7.0), ret=(7.0, 8.0), down1=(8.0, 10.0), fwd=(10.0, 12.0),
           up2=(12.0, 14.0), s5push=(14.0, 15.5), s5ret=(15.5, 16.5), down2=(16.5, 18.5),
           out=(17.5, 24.6), home=(24.9, 33.0), chain=19.0)          # slow: the train weighs 1.9 kg (sim/trains.py)
DZ_OUT = 5360.0                                   # the whole train behind the gate
def train_dz(u):
    def seg(k): a, b = REF[k]; return _ez((u - a)/(b - a))
    if u < REF['back'][1]: return REFILL*seg('back')
    if u < REF['fwd'][0]: return REFILL
    if u < REF['fwd'][1]: return REFILL - PITCH*seg('fwd')
    if u < REF['out'][0]: return REFILL - PITCH
    if u < REF['home'][0]: return REFILL - PITCH + (DZ_OUT - REFILL + PITCH)*seg('out')
    if u < REF['home'][1]: return DZ_OUT*(1 - seg('home'))
    return 0.0
def state(t, tot):
    """unit-line state at absolute cycle time t (both sides identical)."""
    ta = t % tot; tau = (ta - T_LEAVE) % tot
    st = dict(bz=ZREF, eh=0.0, stages=[], unit=False, cur=None, ce=tunit.TRS, ctheta=np.pi, htheta=np.pi, train_dz=0.0,
              loaded=set(), reloaded=False, s5_loaded=False, s5theta=np.pi, s5e=tunit.TRS)
    done = []
    for t0, t1, kind, dat in SEQ:
        if tau < t0: break
        g = _ez((tau - t0)/(t1 - t0)); live = tau < t1
        if kind == 'move':
            za, zb = dat; st['bz'] = za + (zb - za)*g if live else zb
        elif kind == 'push':
            if live:
                th = np.pi*(1 - g); st.update(cur=dat, ctheta=th, ce=e_sup(dat, th))
            else: done.append(dat)
        elif kind == 'retract' and live:
            th = -np.pi*g; st.update(cur=dat, ctheta=th, ce=e_sup(dat, th))
    if st['cur'] in done:                      # retracting: the part is already on the unit, the tooling goes back
        st['retract'] = True
    st['ix_ang'], st['ix_off'] = index_state(tau)
    st['stages'] = list(done); st['unit'] = bool(done) or st['cur'] is not None
    # supply train: parked with all parts before S0; after S4 it backs off, is restocked, comes back loaded
    u = (tau - SEQ[-1][0]) % tot                  # from the start of the last move (all parts used)
    started = set(done) | ({st['cur']} if st['cur'] else set())
    st['train_dz'] = train_dz(u); st['u_ref'] = u
    t_new = 0.5*(REF['out'][1] + REF['home'][0])      # behind the gate: a full train takes over (its drive set was put on when it left, one round ago)
    if u < t_new: st['loaded'] = {'driveset'} if u >= REF['ret'][0] else set()
    elif u < REF['home'][1] + .05: st['loaded'] = set(tunit.STAGES)
    else: st['loaded'] = set(tunit.STAGES) - started
    # S5 (loose sprockets for the chain station): loaded at the refill stop, pushed onto the table's stubs there
    st['s5_loaded'] = u >= t_new or u < REF['s5push'][1]; st['s5theta'] = np.pi; st['s5e'] = tunit.TRS
    if REF['s5push'][0] <= u < REF['s5push'][1]:
        th = np.pi*(1 - _ez((u - REF['s5push'][0])/1.5)); st.update(s5theta=th, s5e=e_sup('driveset', th))
    elif REF['s5ret'][0] <= u < REF['s5ret'][1]:
        th = -np.pi*_ez((u - REF['s5ret'][0])/1.0); st.update(s5theta=th, s5e=e_sup('driveset', th))
    # handover: the finished unit slides onto the track wagon (which came back to the lead-in during 'travel'/'lift')
    if T_HAND <= ta < T_HAND + 1.5:
        th = np.pi*(1 - _ez((ta - T_HAND)/1.5)); st.update(bz=ZREF, unit=True, stages=list(tunit.STAGES), htheta=th, eh=e_hand(th))
    elif T_HAND + 1.5 <= ta < T_LEAVE:
        th = np.pi*_ez((ta - T_HAND - 1.5)/1.0)        # back over the top: below, the rod would dip into the way of the tool wagon's loco
        st.update(bz=ZREF, unit=False, stages=[], htheta=th, eh=e_hand(th))
    st['reloaded'] = ta >= T_HAND + 1.5
    return st

def track_cart(t, s_station, run):
    """track wagon path parameter (A and B identical) at absolute cycle time t (line-3 phase times)."""
    if t < 11.7: return S_H
    if t < 14.7: return S_H + (s_station - S_H)*_ez((t - 11.7)/3.0)
    if t < 17.0: return s_station
    if t < 19.0: return s_station + run*_ez((t - 17.0)/2.0)
    if t < 26.0: return s_station + run + (S_H - s_station - run)*_ez((t - 19.0)/7.0)
    return S_H
