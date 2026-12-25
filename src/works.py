"""Wagon works: the bench (layer_wagon.py) and the wheel station (wheelst.py) as one line that never stops. Frame: wheelst.py's.

  bench    : at XB the bricklayer lays a chassis with its walls. Its parts come on trains of three wagons, one after the other (TRIPS), through gate V
  row      : a geared car with a long nose (rack beside the track) pushes the finished chassis out; NQ of them wait on the smooth rail, touching each other. The push moves the whole row on by one:
             the front one enters the wheel station, the wagon finished there rolls on along the elevated track and out through gate W
  wheels   : tool trains on both sides, coming in and leaving through gate W: pins, L-beams, wheels
  python3 works.py N [k0 k1]: clash check at N times; python3 flow.py works 0.2: does anything appear or vanish?"""
import sys, numpy as np
import asm2, rails, lcheck, layer, layer_wagon as lw, wheelst as ws, gate
from asm2 import T, R, add, P, LBG, DBG, ORG
NQ = 6                                          # waiting chassis between bench and wheel station
XB = -320.0*(NQ - 1) - 320.0 - 340.0; OB = T(XB, 0, -lw.Z0)                  # bench centre; bench frame -> this frame
PLAT = (0.0, -360.0, -720.0, -1080.0, -1440.0, -1800.0, XB)               # platform wagons under the smooth rail
XW, XV = gate.WORKS['W'][1], gate.WORKS['V'][1]; OUTW = XW + 200.0
def hidden(x, z, m=0.0): return x > XW + m or (x < XV - m and z > 150)
rails.STRAIGHT['WS'] = ((3360.0, ws.ZL), (-1.0, 0.0), 14*320.0); rails.LANE_DEF['WS'] = (ws.ZL, -1.0)
rails.STRAIGHT['WT'] = ((3360.0, -ws.ZL), (-1.0, 0.0), 14*320.0); rails.LANE_DEF['WT'] = (-ws.ZL, -1.0)
for L in ('WS', 'WT'): rails._PATHS.pop(L, None)
E = ws.E
# ---------------------------------------------------------------- bench: three-wagon trains
rails.LANE_DEF['LS'] = (310.0, 1.0)              # couplers on the same side of both wagon ends
TX_OUT, TX_IN = 3.2, 3.0                         # a train drives out, the next one comes in
XHID = (XV - 200.0) - XB                         # wagon 0 of a hidden train, bench frame
_W = {}
def plan():
    if _W: return _W
    lw.setup(); S = layer._S['steps']                                                       # (sets the bricklayer's short foot)
    for st in S:
        if 'trip' not in st: w, q = st['slot']; st['trip'], st['slot'] = w//3, (w % 3, q)
    K, Tr, done = layer.timeline(S, 0.0); K = [list(k) for k in K]; Tr = [list(t) for t in Tr]; trains = []
    lift = lambda n: next(k[0] for k in K if k[4] == n) + 0.6
    for n in range(1, len(S)):
        if S[n]['trip'] != S[n - 1]['trip']:                                                # the bricklayer waits until the next train stands there
            t0 = Tr[n + 1][0]; w = max(0.0, lift(n - 1) + TX_OUT + TX_IN + 0.3 - t0 - 0.5)
            i0 = next(i for i, k in enumerate(K) if k[0] > t0 + 1e-9)
            K.insert(i0, [t0 + w] + K[i0 - 1][1:]); [k.__setitem__(0, k[0] + w) for k in K[i0 + 1:]]; [q.__setitem__(0, q[0] + w) for q in Tr[n + 1:]]; done = done[:n] + [d + w for d in done[n:]]
    K.append([K[-1][0] + 1.6] + K[0][1:])                                                  # back to where it started
    for j in range(S[-1]['trip'] + 1):
        ns = [n for n in range(len(S)) if S[n]['trip'] == j]; keys = []
        for n in ns: t0, x = Tr[n + 1]; keys += [(t0 if n > ns[0] else None, x), (lift(n), x)]
        trains.append((ns, keys))
    _W.update(S=S, K=K, done=done, trains=trains, D=K[-1][0]); return _W
def train_at(t, TW):
    """(trip, x of its wagon 0) at time t"""
    W = plan(); tr = W['trains']; n = len(tr); smooth = lambda a, b, u: a + (b - a)*(0.5 - 0.5*np.cos(np.pi*np.clip(u, 0, 1)))
    end = [k[-1][0] for _, k in tr]
    for j, (ns, keys) in enumerate(tr):
        if t < end[j] + TX_OUT + 0.15:
            if t > end[j]: return j, smooth(keys[-1][1], XHID, (t - end[j])/TX_OUT)
            ta = (end[j - 1] + TX_OUT + 0.3) if j else -9.0
            if t < ta + TX_IN: return j, smooth(XHID, keys[0][1], (t - ta)/TX_IN)
            x = keys[0][1]
            for a, b in zip(keys[1:], keys[2:] + [None]):
                if b is None or t < a[0]: return j, x
                if t < b[0]: return j, smooth(a[1], b[1], (t - a[0])/max(b[0] - a[0], .4))
                x = b[1]
            return j, x
    return 0, smooth(XHID, tr[0][1][0][1], (t - end[-1] - TX_OUT - 0.5)/TX_IN)
# ---------------------------------------------------------------- cycle
T_PUSH, T_NOSE = 3.6, 2.4
def cycle_time(): return plan()['D'] + 0.4 + T_PUSH + T_NOSE
def wheel_state(t):
    """tool trains and pushers: t from the moment the new chassis stands in the station"""
    t = t - 0.4; s = dict(theta=np.pi, k=0, train=0.0, stage=0)
    if t < 0: return s
    for k in range(3):
        if t < ws.T_GO + ws.T_BACK:
            s.update(theta=np.pi*(1 - E(t/ws.T_GO)) if t < ws.T_GO else np.pi*E((t - ws.T_GO)/ws.T_BACK), k=k, train=k*ws.PITCH, stage=k if t < ws.T_GO else k + 1); return s
        t -= ws.T_GO + ws.T_BACK
        if k < 2:
            if t < ws.T_STEP: s.update(train=(k + E(t/ws.T_STEP))*ws.PITCH, k=k + 1, stage=k + 1); return s
            t -= ws.T_STEP
    s.update(k=2, stage=3, full=t > 5.3, train=2*ws.PITCH - (2*ws.PITCH + OUTW)*E(t/5.0) + OUTW*E((t - 6.0)/4.5)); return s
def tool_trains(st):
    done = st['stage']; full = st.get('full', False)
    for side in 'AB':
        lane = 'WS' if side == 'A' else 'WT'; n0 = len(P); ws.pusher(st['theta'], side)
        if side == 'B':
            for p in P[n0:]: p['M'] = ws.RY @ p['M']
        s0 = 3360.0 + st['train']
        for k in range(3):
            act = st['theta'] < np.pi - 1e-9 and st['k'] == k; e = ws.e_of(st['theta'], k) if act else ws.TR[k]
            def bld(sx0, k=k, e=e):
                n1 = len(P); ws.tool(k, 0.0, e, f'{side}t{k}', f'{side}wag{k}', f'{side}plg{k}')
                if full or k >= done: ws.held(k, 0.0, e, side, f'{side}{k}')
                if side == 'B':
                    for p in P[n1:]: p['M'] = ws.RY @ p['M']
            s = s0 - k*ws.PITCH; rails.cart(lane, s, bld, 0.0, f'{side}wag{k}', f'{side}w{k}')
            if k: couple(lane, s, s + ws.PITCH, f'{side}c{k}', f'{side}wag{k}', f'{side}wag{k - 1}')
        rails.loco_at(lane, s0 - 2*ws.PITCH, f'{side}loco', f'{side}loco', f'{side}w2', f'{side}wag2')
def couple(lane, s, s_ahead, n, b, b_ahead):
    front = (rails.cart_frame(lane, s) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud(lane, s_ahead); d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
    rails.coupler_at(front, d, n + 'f', b); rails.coupler_at(rear, -d, n + 'r', b_ahead)
def bench(t, TW, moved):
    """bricklayer, its parts train and what lies on the bench (bench frame)"""
    W = plan(); S = W['S']; n0 = len(P); lw.gantry_tracks((-2880.0, 12), False); lw.lips()
    for p in P[n0:]:
        if p['name'].startswith('lp_'): p['body'] = 'plat'
    xg, zc, r, h = layer.at([tuple(k) for k in W['K']], min(t, W['D'])); th = xg*360/64 + layer.PHX; layer.bogie(xg, 'L', th); layer.bogie(xg, 'R', th); layer.legs_beams(xg); layer.carriage(xg, zc, r)
    j, x0 = train_at(t, TW); ns = W['trains'][j][0]; keep = layer._S['steps']; layer._S['steps'] = [S[n] for n in ns]
    try:
        for w in range(3):
            x = x0 - w*layer.WPIT; layer.wagon(w, x, t)
            if w: couple('LS', x + 2880.0, x + 2880.0 + layer.WPIT, f'lc{w}', f'pw{w}', f'pw{w - 1}')
        rails.loco_at('LS', x0 - 2*layer.WPIT + 2880.0, 'lloco', 'lloco', 'pw2', 'pw2')
    finally: layer._S['steps'] = keep
    fx, fz = xg + layer.XC + layer.FOOT[0], zc + layer.FOOT[1]; fy = layer.FY + r
    for n, st in enumerate(S):
        q = dict(st['p']); c = (st['lo'] + st['hi'])/2
        if h == n: D = (fx - st['grip'][0], fy - st['lo'][1], fz - st['grip'][1]); q['body'] = 'held'
        elif t < W['D'] + 1 and t >= W['done'][n] - 1e-6 or t >= W['D']: D = (moved, 0, 0)
        elif n in ns:
            w, k = st['slot']; cx, cz = layer.nest(st, k); D = (x0 - w*layer.WPIT + cx - c[0], layer.Y_NEST - st['hi'][1], layer.ZS + cz - c[2]); q['body'] = f'load{n}'; lcheck.RESTING[q['body']] = 'lies loose in its nest'
        else: continue
        q['M'] = T(*D) @ st['p']['M']; P.append(q)
    if j == 0 and t > W['trains'][-1][1][-1][0]:                                          # the first train for the next chassis is already on its way, loaded
        for n in ns:
            st = S[n]; q = dict(st['p']); c = (st['lo'] + st['hi'])/2; w, k = st['slot']; cx, cz = layer.nest(st, k); q['name'] = 'n' + q['name']; q['body'] = f'load{n}'; lcheck.RESTING[q['body']] = 'lies loose in its nest'
            q['M'] = T(x0 - w*layer.WPIT + cx - c[0], layer.Y_NEST - st['hi'][1], layer.ZS + cz - c[2]) @ st['p']['M']; P.append(q)
    lcheck.RESTING['chassis'] = 'lies on the smooth rail'
    for p in P[n0:]: p['M'] = OB @ p['M']
def platform():
    a = lambda n, p, c, x, y, z, M=np.eye(4): add(f'pl_{n}', p, c, T(x, y, z) @ M, 'plat'); lcheck.RESTING['plat'] = 'stands on the rails against the first pillar'
    for k, x in enumerate(PLAT): rails.wagon_wheels(x, 0.0, 'plat', f'pl{k}'); a(f'deck{k}', '92438', DBG, x, -92, 0)
    ws.rail(a, XB - 180, 240, PLAT)
    for sx in (-1, 1):
        for sz in (-1, 1):
            for i in range(4): a(f'lip{sx}{sz}_{i}', '3004', asm2.RED if i == 3 else (DBG if i % 2 else LBG), 140*sx, -116 - 24*i, 70*sz)
def ground():
    ws.viaduct(6)
    def trk(n, x, z):
        add(f'trk{n}', '53401', DBG, T(x, rails.Y_TRK, z))
        for i, (u, v) in enumerate(((-90, -70), (-90, 70), (90, -70), (90, 70))): add(f'jp{n}_{i}', '3024', DBG, T(x + u, -8, z + v))
    for i in range(12): trk(f'W{i}', -320.0*i, 0.0)
    for s in (-1, 1):
        for i in range(14): trk(f'S{s}{i}', 3200.0 - 320.0*i, ws.ZL*s)
    for ix in range(-8, 6):
        for iz in (-1, 0, 1): add(f'bp{ix}_{iz}', '3811', 74 if iz else LBG, T(640.0*ix, 0, 640.0*iz))
    for i in range(3):                                                                   # rack for the pushing loco, half a stud off the grid
        x = XB - 520.0 + 160*i
        for u in (-70, -30, 30, 70): add(f'xk{i}_j{u}', '3794b', DBG, T(x + u, -8, 100) @ R('y', 90))
        add(f'xk{i}_b', '3008', LBG, T(x, -32, 100))
        for d in (-40, 40): add(f'xk{i}_r{d}', '3743', asm2.YEL, T(x + d, -40, 100))
    gate.build(['W', 'V'])
def build(t):
    W = plan(); TW = cycle_time(); P.clear(); D = W['D'] + 0.4
    g, b = E((t - D)/T_PUSH), E((t - D - T_PUSH)/T_NOSE); tip = -190.0 + 370.0*g - 370.0*b; dx = max(0.0, -190.0 + 370.0*g + 160.0) if t > D else 0.0; q = max(0.0, dx - 20.0)
    platform(); ground(); bench(t, TW, dx); ws.push_loco(XB + tip, True)
    for i in range(NQ): ws.chassis(-320.0*(i + 1) + q, 0, f'q{i}', f'q{i}'); lcheck.RESTING[f'q{i}'] = 'lies on the smooth rail'
    st = wheel_state(t); ws.chassis(q, st['stage'], 'new', 'nw'); lcheck.RESTING['new'] = 'lies on the tiles between the lips'
    for i in range(1, 6): ws.chassis(320.0*i + q, 3, f'f{i}', f'f{i}'); lcheck.RESTING[f'f{i}'] = 'rolls on the elevated track'
    tool_trains(st); return P
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 12; k0, k1 = (int(x) for x in sys.argv[2:4]) if len(sys.argv) > 3 else (0, N); D = cycle_time(); bad = 0
    print('cycle %.1f s, trains' % D, [len(n) for n, _ in plan()['trains']])
    for i in range(k0, k1):
        t = D*(i + .5)/N; q = lcheck.run(build(t), verbose=False); c = [a[:3] for a in q['clashes']]; u = [str(x) for x in q['unconnected']]
        u = [x for x in u if not any(k in x for k in ('frame', 'load', ' trk', '53401', '3811'))]; bad += bool(c or q['bad_fits'] or u)
        if c or q['bad_fits'] or u or i % 10 == 0: print(f'{t:.2f}', len(P), len(c), c[:9], q['bad_fits'][:3], [x[:80] for x in u[:3]], flush=True)
    print('time points with a fault:', bad, 'of', k1 - k0)
