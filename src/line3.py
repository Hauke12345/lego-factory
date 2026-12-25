"""Line 3: one line, two robot configurations. Lower modules go on while the robot lies on its back, upper ones once it stands.

  port station (x=PXK, lying)   builder: shoulder kits (motor C, sensor D)      tug: nothing
  track station (x=0, lying)    builder: plain track units                      tug: right unit with the belly sensor + plug D
  stand-up flap (x=PXE)         the robot drives off on its own tracks along the exit rails
  shoulder station (x=RX)       builder: nothing                                tug: hook module + plug C on the left shoulder

The per-robot config only changes which wagons the side trains bring. Main flow -x.
"""
import numpy as np
import robot_out
import asm2, worker2, lcheck, line1, line2, periph, rails, lowmods, shoulder, mods, tline, kitst, tools, toolst, armst
from asm2 import T, R, add, P, LBG
from line1 import PXE, X2, flapM, arm_angle, fpallet, standup_station

CFG = {'builder': dict(kcfg={'A': 'motor', 'B': 'sensor'}, eye=False, tool='grip'),
       'tug':     dict(kcfg={'A': 'motor', 'B': 'sensor'}, eye=False, tool='hook'),
       'placer':  dict(kcfg={'A': 'motor', 'B': 'sensor'}, eye=False, tool='place'),       # long parallel-link arm: arm press instead of tool press
       'lifter':  dict(kcfg={'A': 'motor', 'B': 'sensor'}, eye=False, tool='fork')}
PXK, RUNK, RUN = line2.PXK, line2.RUNK, line2.RUN
BASE_TAKEN = line2.BASE_TAKEN
TH0 = line2.TH0
STATE = dict(line2.STATE, cfg='tug', ucart=520.0, utheta=np.pi, ue=shoulder.TR, umod='wagon', hook=mods.SH_UP, show=False)

def robot_M(st):
    """robot frame -> world (worker2 convention) for the robot's current state."""
    px = st['px']; M0 = asm2.core_M0(px)
    if not st['free']: return flapM(px, st['a']) @ M0
    d = st['drive']
    Mr = T(-d, 0, 0) @ flapM(px, np.pi/2) @ M0
    Q = []; worker2.build(M0=Mr, tag='tmp', body='tmp', P=Q, modules={'trackL', 'trackR'}, track_phase=d)
    C = np.array([[x, -8, z, 1] for x in (-26, 26) for z in (-1, 11)], float).T; lift = 0.0
    for q in Q:
        if q['part'] != '3873': continue
        for w in (q['M'] @ C).T:
            if abs(abs(w[2]) - 130) <= 20: lift = max(lift, 120 - (-w[1]))
    return T(0, -lift*np.clip((d - 14.0)/12.0, 0, 1), 0) @ Mr

_BB = {}
def ground():
    """baseplates under every ground-standing frame part that has none yet."""
    import ldr
    have = {(round(p['M'][0, 3]), round(p['M'][2, 3])) for p in P if p['part'] == '3811'}; need = set()
    for p in P:
        if p['body'] != 'frame' or p['part'] == '3811' or round(p['M'][1, 3]) not in (-24, -8): continue
        if p['part'] not in _BB: v = ldr.part(p['part'])['tris'].reshape(-1, 3); _BB[p['part']] = (v.min(0), v.max(0))
        lo, hi = _BB[p['part']]
        if abs((p['M'] @ [0, hi[1], 0, 1])[1]) > 1: continue
        for cx in (lo[0] + 5, hi[0] - 5):
            for cz in (lo[2] + 5, hi[2] - 5):
                x, _, z, _ = p['M'] @ [cx, 0, cz, 1]; need.add((int(640*np.floor(x/640) + 320), int(640*np.floor((z - 10)/640) + 330)))
    for cx, cz in sorted(need - have): add(f'baseG{cx}_{cz}', '3811', LBG, T(cx, 0, cz))

def build(st=None):
    st = dict(STATE, **(st or {})); P.clear(); px = st['px']; rails.TAKEN.clear()
    cfg = CFG[st['cfg']]; st['kcfg'] = cfg['kcfg']
    if st['s0']: periph.station(PXK, st)
    if st['s1']:
        for x, z in ((-320, 330), (320, 330), (-320, -310), (320, -310), (-320, 970), (-320, -950)): add(f'base{x}_{z}', '3811', LBG, T(x, 0, z))
        asm2.lane('M', 0, st['belt_m'])
        for L in ('A', 'B'): rails.track(L); rails.tiles(L, rails.TAKEN)
        cells = set().union(*[rails.baseplates(L) for L in ('A', 'B', 'KA', 'KB')])
        if st.get('tline', True):
            cells |= tline.layout(rails.TAKEN)
            n0 = len(P)
            for sd in ('A', 'B'): tline.build_side(sd, st['tl'])
            if st.get('ks'):
                cells |= kitst.lanes(rails.TAKEN)
                for sd in st['ks']: kitst.station(sd, st['ks'][sd])
            for p in P[n0:]:                                            # baseplates under the station pushers
                if (p['body'] == 'frame' and p['name'].startswith('ps')) or p['name'][1:].startswith(('cs_', 'kq_tw', 'gw_')):
                    x, z = p['M'][0, 3], p['M'][2, 3]
                    cells.add((640*np.floor(x/640) + 320, 640*np.floor((z - 10)/640) + 330))
        for cx, cz in sorted(cells - BASE_TAKEN): add(f'baseT{cx}_{cz}', '3811', LBG, T(cx, 0, cz))
    if st['s2']:
        asm2.lane('N', 0, st['belt_m'], X2); standup_station(arm_angle(st['a']))
        shoulder.layout(base_taken=BASE_TAKEN | cells if st['s1'] else BASE_TAKEN)
        arm = cfg['tool'] in shoulder.ARMS
        if arm: cells2 = armst.layout(rails.TAKEN); armst.station(st['tp'])
        else: cells2 = toolst.layout(rails.TAKEN); toolst.station(st['tp'], cfg['tool'])
        for p in P:
            if p['body'] == 'frame' and p['name'].startswith('psEB'): x, z = p['M'][0, 3], p['M'][2, 3]; cells2.add((640*np.floor(x/640) + 320, 640*np.floor((z - 10)/640) + 330))
        for cx, cz in sorted(cells2 - {(round(p['M'][0, 3]), round(p['M'][2, 3])) for p in P if p['part'] == '3811'}): add(f'baseE{cx}_{cz}', '3811', LBG, T(cx, 0, cz))
        shoulder.station(dict(st, tool_on_wagon=st['umod'] == 'wagon', tool=cfg['tool'], robot_M_station=shoulder.robot_M(shoulder.RX, shoulder.D_STOP)))
    asm2.lane('K2', 0, st['belt_m'], PXK + 1280)                       # the belt comes in through the gate
    fpallet(st.get('pal_x', px), st['a'])
    Mr = robot_M(st); out = st.get('out')
    if out is not None:                                                 # the finished robot leaves, the next body comes in on its pallet
        robot_out.robot(Mr, out, st['drive'], cfg, st['kcfg'], st['ta'])
        if st['new_in']: worker2.build(M0=asm2.core_M0(st['pal_x']), tag='rob', body='robot', P=P, modules={'core'})
    else: worker2.build(M0=Mr, tag='rob', body='robot', P=P, modules={'core'})
    if st['kdone'] and out is None:
        for side, kind in st['kcfg'].items():
            if kind: periph.kit(side, kind, Mr @ periph.M0REF_INV, 'robot')
    if st['umod'] == 'robot' and out is None: shoulder.tool(Mr, 0.0, cfg['tool'], body='robot', a=st.get('ta', 0.0))
    for side, mod, s in (('A', 'trackL', 1), ('B', 'trackR', -1)):
        eye = cfg['eye'] and side == 'B'
        if st['seated'] and out is None:
            worker2.build(M0=Mr, tag='rob', body='robot', P=P, modules={mod}, track_phase=st['drive'])
            if eye: lowmods.eye_on_unit(Mr, 'robot')
        if not st['s1']: continue
        def bld(sx, side=side, mod=mod, s=s, eye=eye):
            asm2.carrier(side, sx, st['e'])
            if eye: lowmods.plug_shoe(sx, st['e'], side)
            if not st['seated'] or st.get('tl', {}).get('reloaded'):
                d = st['d'] if not st['seated'] else asm2.TR; pxu = px if not st['seated'] else sx + 40
                Mu = T(sx + 40 - pxu, 0, s*d) @ asm2.core_M0(pxu)
                eye = eye and not st['seated']                         # a freshly built unit is plain (eye bracket station: later)
                worker2.build(M0=Mu, tag='rob' if not st['seated'] else 'ru', body=f'unit{side}', P=P, modules={mod})
                if eye: lowmods.eye_on_unit(Mu, f'unit{side}')
        sc = st['tcart'][side]
        rails.cart(side, sc, bld, -40.0, f'sled{side}', f'tw{side}')
        rails.loco_at(side, sc, f'tloco{side}', f'tloco{side}', f'tw{side}', f'sled{side}')
        asm2.pusher(side, st['theta'])
    import gate
    robot_out.floor(); gate.build(['P', 'R', 'SA', 'SB'] + (['NA', 'NB'] if st.get('ks') else []) + ((['G', 'H'] if cfg['tool'] in shoulder.ARMS else ['E']) if st['s2'] else []))
    ride_over_belt_ends(st); ground()
    return P

_LV = None
def ride_over_belt_ends(st):
    """links wrapping round a belt's end sprocket stand up to 1.5 LDU proud of the run: a pallet crossing there rides up on them."""
    global _LV
    if st['free'] and st['a'] > 0: return
    import ldr
    if _LV is None:
        V = ldr.part('3873')['tris'].reshape(-1, 3); _LV = np.c_[V, np.ones(len(V))].T
    base = next(p for p in P if p['name'] == 'pal_base'); bx = base['M'][0, 3]
    top = -84.0
    for p in P:
        if not p['name'].startswith('tread') or abs(p['M'][0, 3] - bx) > 190: continue
        W = p['M'] @ _LV; m = (np.abs(W[0] - bx) < 160) & (np.abs(W[2]) < 60)
        if m.any(): top = min(top, W[1][m].min())
    lift = -84.0 - top
    if lift <= 0.05: return
    riders = {'pallet', 'flap', 'robot'}
    for p in P:
        if p['body'] in riders: p['M'] = T(0, -lift, 0) @ p['M']

D_STOP = shoulder.D_STOP; DRV0 = line2.DRV
PHASES = line2.PHASES[:-2] + [('drive', 4.0), ('lower', 1.5), ('ufeed', 5.0), ('upush', 1.5), ('uretract', 1.0), ('uleave', 2.0), ('swap', 14.0)]
TOT = sum(d for _, d in PHASES)                      # 55 s; 'swap': the finished robot drives off, the next pallet comes in, trains fetch parts
U_WAIT = 520.0                                        # module wagon waits up on the curve, well clear of the robots driving past
T_KBACK = 14.8                                        # the empty kit wagon, leaving with the robot at 8.2, has run round its oval to the kit press
T_PAL, T_NEW = (31.6, 40.8), (46.0, 55.0)
def cycle(t, cfg='tug'):
    tot = sum(d for _, d in PHASES); u = (t % 1.0)*tot
    for name, dur in PHASES:
        if u <= dur: f = u/dur; break
        u -= dur
    names = [n for n, _ in PHASES]
    idx = names.index(name)
    ease = lambda x: 0.5 - 0.5*np.cos(np.pi*np.clip(x, 0, 1)); g = ease(f)
    if name in names[:names.index('drive')]:
        st = line2.cycle(sum(d for _, d in PHASES[:idx]) / sum(d for _, d in line2.PHASES) + f*dict(PHASES)[name]/sum(d for _, d in line2.PHASES), CFG[cfg]['kcfg'])
    else:
        st = line2.cycle(0.0 + (sum(d for _, d in line2.PHASES[:-2]) + 1e-6)/sum(d for _, d in line2.PHASES))      # state at the start of 'drive'
        st.update(px=PXE, belt_m=-RUNK - PXK + PXE, a=np.pi/2, free=True, seated=True, d=0.0, kdone=True,
                  tcart={sd: line2.s_station(sd) + RUN for sd in 'AB'}, kcart={sd: line2.S_WAIT for sd in 'AB'})
        if name == 'drive': st.update(drive=D_STOP*g)
        else: st.update(drive=D_STOP)
        if name == 'lower': st.update(a=np.pi/2*(1 - g))
        if idx > names.index('lower'): st.update(a=0.0)
    st.update(phase=name, cfg=cfg, ucart=U_WAIT, utheta=np.pi, ue=shoulder.TR, umod='wagon', hook=mods.SH_UP)
    ta = (t % 1.0)*tot
    st['tl'] = tline.state(ta, tot)
    st['tcart'] = {sd: tline.track_cart(ta, line2.s_station(sd), RUN) for sd in 'AB'}
    if CFG[cfg]['kcfg']:                                            # kit wagons: port station -> kit press -> waiting place on the curve
        w = ta - T_KBACK; ks = {sd: kitst.state(k, w, tot) for sd, k in CFG[cfg]['kcfg'].items()}; st['ks'] = ks
        for sd in ks:
            port = line2.s_station('K' + sd)
            s = kitst.S_STOP + ks[sd]['ahead']
            if name == 'karrive': s = kitst.S_WAITK
            elif name == 'kfeed': s = kitst.S_WAITK + (port - kitst.S_WAITK)*g
            elif name in ('kpush', 'kretract'): s = port
            elif 8.2 < ta < T_KBACK: s = port + (kitst.S_WAITK + rails.path('K' + sd).L - port)*ease((ta - 8.2)/(T_KBACK - 8.2))      # round the oval, past the press while its parts train is away
            st['kcart'][sd] = s
    kind = CFG[cfg]['tool']; arm = kind in shoulder.ARMS; S0 = shoulder.s_station(kind); sx = lambda x: rails.s_of_x('UA', x); st['umod'] = 'wagon'; wait = U_WAIT
    if arm:                                                         # the arm is ready only just in time: the wagon comes straight from the press
        st['tp'] = armst.state(ta, kind, tot); wait = sx(st['tp']['ux'])
        st['ucart'] = wait
        st['tool_parts'] = armst.names(kind, st['tp']['done'])
    else:                                                           # every robot gets its tool
        st['tp'] = toolst.state(ta, tot)
        # empty wagon: on from the tool station to the tool press, gets its next tool, back past the station before the next robot comes
        if ta < 2.2: st['ucart'] = S0 + RUN + (sx(toolst.XP) - S0 - RUN)*ease(ta/2.2)
        elif ta < toolst.T_END + .3: st['ucart'] = sx(st['tp']['ux'])
        else: st['ucart'] = sx(toolst.XP + 80) + (U_WAIT - sx(toolst.XP + 80))*ease((ta - toolst.T_END - .3)/4.5)
        st['tool_parts'] = toolst.names(CFG[cfg]['tool'], st['tp']['done']); st['umod'] = 'wagon'
    if name == 'ufeed': st['ucart'] = wait + (S0 - wait)*g
    if idx > names.index('ufeed'): st['ucart'] = S0
    if name == 'upush':
        th = np.pi*(1 - g); st.update(utheta=th, ue=shoulder.e_of(th))
    if name == 'uretract':
        th = -np.pi*g; st.update(utheta=th, ue=shoulder.e_of(th), umod='robot')
    PX_GATE = PXK + 1540.0                                          # pallet wholly behind the gate
    if idx > names.index('lower'):                                 # empty pallet: back over the three belts and out through the gate, then in with the next body
        gp = ease((ta - T_PAL[0])/(T_PAL[1] - T_PAL[0])); gn = ease((ta - T_NEW[0])/(T_NEW[1] - T_NEW[0]))
        x = PXE + (PX_GATE - PXE)*gp + (PXK + RUNK - PX_GATE)*gn; st.update(pal_x=x, belt_m=-RUNK - PXK + PXE + (x - PXE), new_in=ta >= T_NEW[0])
    if name == 'swap': st['out'] = f; g = 1.0
    if name in ('uleave', 'swap'): st.update(ucart=S0 + RUN*g if not (arm and name == 'swap') else S0 + RUN + (wait - S0 - RUN)*ease((ta - 41.0)/3.6), ue=shoulder.TR, umod='wagon' if arm and name == 'swap' else 'robot', ta=90.0 + 35.0*g if arm else tools.FWD[kind]*g)      # the robot tries its new arm
    return st

if __name__ == '__main__':
    import sys, io, contextlib
    cfg = sys.argv[2] if len(sys.argv) > 2 else 'tug'
    st = cycle(float(sys.argv[1]), cfg)
    build(st)
    with contextlib.redirect_stdout(io.StringIO()): rep = lcheck.run(P, verbose=False)
    print(len(P), 'parts', st['phase'], 'clash', rep['clashes'][:10]); print('bad', rep['bad_fits'][:6])
    print('unc', [u for u in rep['unconnected'] if 'trk' not in u and 'frame falls apart' not in u][:10])
