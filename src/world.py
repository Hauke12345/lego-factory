"""The whole factory running: every station in its own rhythm (one beat = 55 s = one robot and one wagon), every train on its real way between the yard halls and its station.
build(t) -> list of parts at world time t (seconds, any t >= 0).

  stations : line3 (robot line), works (wagon works without walls), site_wagon (brick press), layer (bricklayer) run unchanged, each in a process of its own. The shorter cycles wait for the beat.
  trains   : between the moment a train leaves its station and the moment the full one stands there again, the station's own train is taken out and replaced by trains that run along factory.LINES:
             out: the empty train, exactly as it left; in: the full train, exactly as it will arrive. Speed: trapezoid with the acceleration the locos can give (sim/trains.py)
  halls    : dark boxes (`HALLS`). Parts come into the world at the far (east) end and are put on the trains in there. How is NOT modelled. A train is only drawn while it is outside.
  robots   : drive on their own tracks from the line to the building site, over the bridge (bridge.py)
python3 world.py audit dt t0 t1 : continuity (flow.py), nothing may appear or vanish outside the halls;  clash t ... : clash check"""
import sys, re, pickle, collections, multiprocessing as mp, numpy as np
sys.path.insert(0, '/home/claude/scripts')
import asm2, rails, lcheck, factory as F, robot_out, variants
from asm2 import T, R, P
BEAT = 55.0
# ---------------------------------------------------------------- stations in processes of their own
def _serve(kind, conn):
    import asm2
    if kind == 'line': import line3; f = lambda t: line3.build(line3.cycle((t % BEAT)/BEAT, 'placer'))
    if kind == 'works':
        import wheelst, layer_wagon; wheelst.WALLS = layer_wagon.WALLS = False; import works; D = works.cycle_time(); f = lambda t: works.build((t % BEAT) if t % BEAT < D else 0.0)
    if kind == 'press': import site_wagon as w; f = lambda t: w.build((t % BEAT) if t % BEAT < w.DUR else 0.0)
    if kind == 'layer':
        import layer, inspect; exec(inspect.getsource(layer.build).replace('< 620', '< 1e9').replace('> 620', '> 1e9'), layer.__dict__)              # the whole train, not only the wagons near the gantry
        def f(t):
            rails.JUMP.clear(); rails.LANE_DEF['LS'] = (240.0, 1.0); layer.build(t); x0 = layer.train_x(t); n = max(layer.slot(q, i)[0] for i, q in enumerate(layer._S['steps'])); s = lambda w: x0 - w*layer.WPIT + 960.0
            for w in range(1, n + 1):
                front = (rails.cart_frame('LS', s(w)) @ np.array([150, -84, 10, 1.0]))[:3]; rear = rails.cart_stud('LS', s(w - 1)); d = (rear - front)[[0, 2]]; d /= np.linalg.norm(d)
                rails.coupler_at(front, d, f'lc{w}f', f'pw{w}'); rails.coupler_at(rear, -d, f'lc{w}r', f'pw{w - 1}')
            rails.loco_at('LS', s(n), 'sloco', 'sloco', f'pw{n}', f'pw{n}'); return P
    while True:
        t = conn.recv()
        if t is None: return
        try: L = f(t); conn.send(([(p['name'], p['part'], p['col'], p['body']) for p in L], np.array([p['M'] for p in L], float), {b: lcheck.RESTING[b] for b in {p['body'] for p in L} if b in lcheck.RESTING}))
        except Exception as e: conn.send(e)
class Scene:
    def __init__(s, kind): s.c, d = mp.get_context('fork').Pipe(); s.p = mp.get_context('fork').Process(target=_serve, args=(kind, d), daemon=True); s.p.start(); s.last = {}
    def ask(s, t): s.c.send(t)
    def get(s):
        r = s.c.recv()
        if isinstance(r, Exception): raise r
        return r
    def at(s, t): s.ask(t); return s.get()
SC = {}
def scenes():
    if not SC: SC.update({k: Scene(k) for k in ('line', 'works', 'press', 'layer')})
    return SC
# ---------------------------------------------------------------- ways
class Way:
    """polyline through dense points; at(s) -> (point, heading)"""
    def __init__(s, *pts):
        q = np.concatenate([np.asarray(p, float).reshape(-1, 2) for p in pts]); d = np.r_[1, np.linalg.norm(np.diff(q, axis=0), axis=1)]; s.X = q[d > .01]; s.S = np.r_[0, np.cumsum(np.linalg.norm(np.diff(s.X, axis=0), axis=1))]; s.L = s.S[-1]
    def xy(s, u): return np.array([np.interp(u, s.S, s.X[:, 0]), np.interp(u, s.S, s.X[:, 1])])
    def pose(s, u, half=rails.WAX):
        a, b = s.xy(u - half), s.xy(u + half); return .5*(a + b), (b - a)/np.linalg.norm(b - a)
    def find(s, p): return float(s.S[np.linalg.norm(s.X - np.asarray(p, float), axis=1).argmin()]) if False else s._proj(np.asarray(p, float))
    def _proj(s, p):
        a, b = s.X[:-1], s.X[1:]; d = b - a; u = np.clip(((p - a)*d).sum(1)/(d*d).sum(1), 0, 1); q = a + u[:, None]*d; i = np.linalg.norm(q - p, axis=1).argmin(); return float(s.S[i] + u[i]*np.linalg.norm(d[i]))
def pts(n, rev=False):
    q = F.LINES[n]; x = np.array([q.at(s)[0] for s in np.append(np.arange(0, q.L, 8.0), q.L)]); return x[::-1] if rev else x
def branch(name, rev=False):
    """through the points by the branch, to the parallel track"""
    n, p, h, side = next(q for q in F.PTS if q[0] == name); w = np.array([-h[1], h[0]])*side; u = np.linspace(0, 1, 60); a, b = 654.0, 259.1; m = np.tan(np.radians(22.5))
    x = a*u; z = (3*u**2 - 2*u**3)*b + (u**3 - u**2)*a*m; th = np.radians(np.linspace(22.5, 0, 30)); x2 = 960.0 - 800*np.sin(th); z2 = 320.0 - 800*(1 - np.cos(th))
    q = np.r_[np.c_[x, z], np.c_[x2, z2]]; X = p + q[:, :1]*h + q[:, 1:]*w; return X[::-1] if rev else X
# ---------------------------------------------------------------- motion
def trap(D, v, a):
    """(duration, position(t)) of a run over D with top speed v and acceleration a"""
    v = min(v, np.sqrt(D*a)); ta = v/a; Tt = D/v + ta
    def x(t):
        t = float(np.clip(t, 0, Tt)); return .5*a*t*t if t < ta else D - .5*a*(Tt - t)**2 if t > Tt - ta else v*(t - .5*ta)
    return Tt, x
HW = lambda b: rails.LOCO_HALF if 'loco' in b else rails.WAX
class Train:
    """parts of a standing train cut into its rigid wagons, placed on a way"""
    def __init__(s, dump, rx, G, way):
        hdr, M, rest = dump; rx = re.compile(rx); g = collections.defaultdict(list); s.way = way; s.W = []; mid = {}
        for (n, pt, c, b), m in zip(hdr, M):
            if rx.match(b): g[b].append((n, pt, c, b, G @ m))
        for b, l in g.items():                                                   # what has wheels is a wagon, everything else rides on the nearest one
            w = [q[4][[0, 2], 3] for q in l if q[1].startswith(('u9241', '55423', '3749'))] if 'plg' not in b and 'plung' not in b else []
            if 'loco' in b: w = [q[4][[0, 2], 3] for q in l if re.search(r'wh', q[0])] or [q[4][[0, 2], 3] for q in l if q[1] == '26910']
            if len(w) >= 4 or 'loco' in b: w = np.array(w); mid[b] = way.find(.5*(w.min(0) + w.max(0)))
        grp = {b: list(g[b]) for b in mid}
        for b, l in g.items():
            if b not in mid: u = way.find(np.mean([q[4][[0, 2], 3] for q in l], 0)); grp[min(mid, key=lambda k: abs(mid[k] - u))] += l
        for b, l in grp.items(): p, h = way.pose(mid[b], HW(b)); I_ = np.linalg.inv(rails.frame(p, h)); s.W.append((mid[b], [(q[0], q[1], q[2], q[3], I_ @ q[4]) for q in l]))
        s.W.sort(key=lambda w: w[0]); s.E = []                                          # couplers: they swivel, so they are set anew in every position
        for i, (u, l) in enumerate(s.W):
            c = [q for q in l if q[1] == '2607']; s.E.append({(1 if q[4][0, 3] > 0 else -1): (q[4][:3, 3].copy(), q[0][:-3], q[3]) for q in c}); s.W[i] = (u, [q for q in l if q[1] not in ('2607', '2959c01')], [q for q in l if q[1] in ('2607', '2959c01')])
        s.u0 = s.W[0][0]; s.u1 = s.W[-1][0]; s.n = sum(len(w[1]) + len(w[2]) for w in s.W); assert s.u0 > 90, (rx, s.u0)          # the whole train stands on its way
    def stud(s, i, e, u, way):
        p, h = way.pose(u, HW(s.W[i][1][0][3])); return (rails.frame(p, h) @ np.r_[s.E[i][e][0], 1])[[0, 2]]
    def places(s, shift, way, anchor=0, goal=None):
        """way lengths of all wagons. In a curve the couplings would be too short at the same distance along the track: every wagon stays as far from the one before it as the two magnets hold it"""
        U = [w[0] + shift for w in s.W]; goal = shift if goal is None else goal
        if not hasattr(s, 'D'): s.D = [np.linalg.norm(s.stud(i, 1, 5e3, STR) - s.stud(i + 1, -1, 5e3 + s.W[i + 1][0] - s.W[i][0], STR)) if 1 in s.E[i] and -1 in s.E[i + 1] else None for i in range(len(s.W) - 1)]
        f = float(np.clip((abs(shift) - 60)/700, 0, 1)) if way is s.way else 1.0; f = f*f*(3 - 2*f); add = 0.0                    # at the station: exactly as the station's own scene has it
        for i, D in enumerate(s.D):
            if D is not None and f > 0:
                a = s.stud(i, 1, U[i], way); u = U[i + 1] + add; u0 = u
                for _ in range(4): u += D - np.linalg.norm(s.stud(i + 1, -1, u, way) - a)
                add += (u - u0)*f
            U[i + 1] += add
        if anchor:                                                                     # the wagon under the bricklayer stays where it is
            d = U[anchor] - s.W[anchor][0] - goal
            if abs(d) > .01: return s.places(shift - d, way, anchor, goal)
        return U
    def put(s, shift, pre, way=None, hide=None, only=None, anchor=0):
        way = way or s.way; B = []; U = s.places(shift, way, anchor)
        for i, (_, l, c) in enumerate(s.W):
            p, h = way.pose(U[i], HW(l[0][3])); ok = not (HIDE and hide and hide(p)) and (only is None or only(i)); B.append(rails.frame(p, h) if ok else None)
            if ok:
                for n, pt, col, b, m in l: asm2.add(pre + n, pt, col, B[i] @ m, pre + b)
        for i, F_ in enumerate(B):
            if F_ is None: continue
            for e, (q, n, b) in s.E[i].items():
                j = i + e; o = B[j] if 0 <= j < len(B) else None
                if o is None or -e not in s.E[j]: d = F_[[0, 2], 0]*e
                else: d = (o @ np.r_[s.E[j][-e][0], 1] - F_ @ np.r_[q, 1])[[0, 2]]; d = d/np.linalg.norm(d)
                rails.coupler_at((F_ @ np.r_[q, 1])[:3], d, pre + n, pre + b)
STR = Way([[0.0, 0.0], [9e4, 0.0]])
HIDE = True                                     # False: also draw what is in the halls (audit)
# ---------------------------------------------------------------- halls (film only): x0 .. x1, z0 .. z1, height
XF = 5790.0; XE = F.XEAST - 180.0
HALLS = [(XF, XE, z - w, z + w, h) for z, w, h in ((11240, 280, 480), (11840, 160, 300), (5960, 170, 480), (5180, 190, 360), (-11240, 280, 480), (-11840, 160, 300), (-5960, 170, 480), (-5180, 190, 360), (13100, 280, 744), (-12570, 260, 480), (-17360, 130, 300))]
HALLS += [(XF, XE, -16640.0, -15940.0, 480), (4560.0, XE, 13740 - 320, 13740 + 320, 744), (2624.0, XE, -210, 210, 480), (XF - 20, XE, F.ZW - 440, F.ZW - 190, 300)]           # arm parts; covered belt with the robots' bodies; bench parts
HALLS += [(-2030.0, -1700.0, 7760.0, 9300.0, 300), (-2030.0, -1700.0, -9300.0, -7760.0, 300)]                                          # links are put on the belts
HALLS += [(-3560.0, -2220.0, F.ZW - 130, F.ZW + 440, 480)]                                                                              # new wagons get their couplers
def inside(x, z, m=0.0): return any(a + m <= x <= b - m + 400*(b == XE) and c <= z <= d for a, b, c, d, _ in HALLS)
def covered(p): return inside(p[0], p[1], 190.0)
# ---------------------------------------------------------------- services
SV = []; ST = {}
def serve(name, scene, G, out, inn, t0, t1, wo, wi, v, a, hall_x, wait=None):
    """out / inn: which bodies leave at t0 / stand there again at t1 (beat time, t1 may lie in the next beat); hall_x: middle of the train in the hall"""
    sc = scenes()[scene]; A = Train(sc.at(t0), out, G, wo); B = Train(sc.at(t1 % BEAT + (BEAT if scene == 'layer' else 0)), inn, G, wi)
    # the middle of the train at hall_x on the last straight
    so = wo.L - (wo.X[-1][0] - hall_x) - .5*(A.u0 + A.u1); si = wi.L - (wi.X[-1][0] - hall_x) - .5*(B.u0 + B.u1); To, xo = trap(so, v, a); q = dict(name=name, scene=scene, rx=re.compile(f'{out}|{inn}'), t0=t0, t1=t1, A=A, B=B, To=To, xo=xo)
    if wait is None: Ti, xi = trap(si, v, a); q.update(Ti=Ti, legs=[(t1 - Ti, Ti, lambda t: si - xi(t))], dep=t1 - Ti)
    else:
        sw = wait - .5*(B.u0 + B.u1); T2, x2 = trap(sw, v, a); T1, x1 = trap(si - sw, v, a); dep = (t1 - T2) - 28.0; q.update(legs=[(dep, t1 - T2 - dep, lambda t: si - x1(t)), (t1 - T2, T2, lambda t: sw - x2(t))], Ti=T1 + T2, dep=dep)
    arr = t0 + To; n = 0
    while q['dep'] + n*BEAT < arr + 3.0: n += 1
    q['trains'] = n + 1; q['load'] = q['dep'] + n*BEAT - arr; SV.append(q); return q
def setup():
    if SV: return
    F.network(); I = np.eye(4); GW, GP = F.G_WORKS, F.G_PRESS
    for s, S in ((1, 'A'), (-1, 'B')):
        lane = np.array([[-1450.0, 2000*s], [-1450.0, 7880*s]]); n = 'S' + S
        wo = Way(lane, branch(n + 'a'), branch(n + 'a2'), pts(n + 'o'), branch(n + 'b2', True), branch(n + 'b', True), pts(n + 'y')); wi = Way(lane, pts(n + 'am'), pts(n + 'ae'), pts(n + 'i'), pts(n + 'be', True), pts(n + 'bm', True), pts(n + 'y'))
        serve(n, 'line', I, rf'^(s(wag|plung|part){S}[0-9X]|sloco{S})', rf'^(s(wag|plung|part){S}[0-9X]|sloco{S})', 16.9, 32.4, wo, wi, 1200.0, 400.0, 7850.0)
        lane = np.array([[2880.0, 700*s], [2880.0, 4200*s]]); n = 'N' + S
        wo = Way(lane, branch(n + 'a'), pts(n + 'o'), branch(n + 'b', True), pts(n + 'y')); wi = Way(lane, pts(n + 'am'), pts(n + 'i'), pts(n + 'bm', True), pts(n + 'y'))
        serve(n, 'line', I, rf'^(q(wag|part){S}|qloco{S})', rf'^(q(wag|part){S}|qloco{S})', 23.55 if s > 0 else 25.65, 37.4, wo, wi, 1200.0, 900.0, 7500.0, wait=6300.0)
        w = Way([[3060.0, 1500*s], [3060.0, F.PZ*s]], pts('P' + S)); serve('P' + S, 'line', I, rf'^pw({S}|loco{S})', rf'^pw({S}|loco{S})', 46.0, 90.35, w, w, 1300.0, 1000.0, 6650.0)        # goes home empty past the kit parts train, comes back loaded while that train is away
    g = rails.path('G') if 'G' in rails._PATHS else None
    import armst; U = np.array([armst.rails._PATHS['G'].at(s)[0] for s in np.arange(0, armst.rails._PATHS['G'].L, 8.0)]); U = U[(U[:, 1] > -4340) | ((U[:, 0] > -5000) & (U[:, 1] > -6260))]; Ui = U[::-1]; Ui = Ui[(Ui[:, 0] < -5000) | (Ui[:, 1] > -4340)]
    wo = Way(U[(U[:, 0] > -6499) | (U[:, 1] > -3000)], pts('Go'), branch('Gb2', True), branch('Gb', True), pts('Gy')); wi = Way(Ui, pts('Gi'), pts('Gbe', True), pts('Gbm', True), pts('Gy'))
    serve('G', 'line', I, r'^[GH](\d|loco)', r'^[GH](\d|loco)', 29.72, 45.6, wo, wi, 1200.0, 300.0, 7330.0)
    for s, S in ((1, 'A'), (-1, 'B')):                                              # tools of the wheel station
        w = Way([[3700.0, F.ZW - 220*s], [F.X0 - 2080, F.ZW - 220*s]], pts('T' + S)); serve('T' + S, 'works', GW, rf'^{S}(\d|t\d|wag|plg|loco)', rf'^{S}(\d|t\d|wag|plg|loco)', 11.7, 55.3, w, w, 1300.0, 700.0, 6900.0)
    lane = [[F.XP - 1500, F.ZW - 220], [F.XP + 3380, F.ZW - 220]]
    wo = Way(lane, branch('Wa'), pts('Wo'), branch('Wb', True), pts('Wy')); wi = Way(lane, pts('Wam'), pts('Wi'), pts('Wbm', True), pts('Wy'))
    serve('W', 'press', GP, r'^(Wwag|Wloco|wbr)', r'^(Wwag|Wloco|wbr)', 39.25, 55.3, wo, wi, 1400.0, 700.0, 7500.0)
    shunt_setup(); links_setup(); robots_setup(); layer_setup()
# ---------------------------------------------------------------- new wagons: two locos with a spacer wagon take turns
V = {}
def shunt_setup():
    sc = scenes()['press']; G = F.G_PRESS; x0 = F.XV0; end = F.LINES['Vs'].p; stub = [end, [x0, F.ZW + 320]]
    w1 = Way(stub, branch('Vb')[:0], [[x0 - 960, F.ZW + 320]], branch('Va', True), [[F.XP + 3380, F.ZW], [F.XP - 900, F.ZW]]); w2 = Way(stub, branch('Vb'), pts('Vw'))
    t0, t1 = 41.09, 59.35; full = Train(sc.at(t0), r'^(nwag|Vspc|Vloco)', G, w1); bare = Train(sc.at(t1 % BEAT), r'^(nwag|Vspc|Vloco)', G, w1)
    uw = full.u1; S = lambda x: end[0] - x; full.wag = bare.wag = len(full.W) - 1                            # the wagon is the foremost one; way length at plan x on the stub
    v, a = 1500.0, 1300.0; rev = S(x0 + 170.0); hall = S(-3300.0); hold = S(-1960.0)
    V.update(w1=w1, w2=w2, full=full, bare=bare, uw=uw, t0=t0, t1=t1, v=v, a=a, rev=rev, hall=hall, hold=hold)
def site_s(k): return V['w2'].L - 175.0 - 372.0*k
def shunt(t):
    """crew c takes the wagon of beat m = c (mod 2) out of the press at 55 m + t0"""
    v, a = V['v'], V['a']; m0 = int(np.floor((t - V['t0'])/BEAT)); done = []
    for m in range(m0 - 2, m0 + 1):
        tau = t - V['t0'] - BEAT*m; k = m + K0
        if tau < 0 or tau >= 2*BEAT: continue
        d1, x1 = trap(V['uw'] - V['rev'], v, a); d2, x2 = trap(site_s(k) - V['rev'], v, a); d3, x3 = trap(site_s(k) - V['hall'], v, a); d4, x4 = trap(V['hall'] - V['hold'], v, a); d5, x5 = trap(V['uw'] - V['hold'], v, a)
        e1 = d1 + .3; e2 = e1 + d2; e3 = e2 + .5 + d3; e4 = e3 + 2.0 + d4; go = BEAT + V['t1'] - V['t0'] - d5; assert e4 < go, (e4, go)
        if tau < d1: s, w, tr, wag = V['uw'] - x1(tau), 'w1', 'full', True
        elif tau < e2: s, w, tr, wag = V['rev'] + x2(tau - e1), 'w2', 'full', True
        elif tau < e3: s, w, tr, wag = site_s(k) - x3(tau - e2 - .5), 'w2', 'full', False
        elif tau < go: s, w, tr, wag = V['hall'] - x4(tau - e3 - 2.0), 'w1', 'bare', tau > e3 + 1.0
        elif tau < BEAT + V['t1'] - V['t0']: s, w, tr, wag = V['hold'] + x5(tau - go), 'w1', 'bare', True
        else: continue
        q = V[tr]; q.put(s - V['uw'], f'V{m % 2}_', V[w], hide=lambda p: covered(p), only=lambda i: i != q.wag or wag); V['e2'] = e2
    q = V['full']                                                                                           # wagons on the building site
    for k in range(0, 12):
        if t >= V['t0'] + BEAT*(k - K0) + V.get('e2', 14.0): q.put(site_s(k) - V['uw'], f'nw{k}_', V['w2'], only=lambda i: i == q.wag)
K0 = 2                                          # wagons already on the site at t = 0 (less the one under way)
# ---------------------------------------------------------------- chain links: a shuttle for each belt
def links_setup():
    """two hopper wagons with 12 links each, pushed by a loco"""
    n0 = len(P); rails.STRAIGHT['LT'] = ((0.0, 0.0), (1.0, 0.0), 20000.0); rails.LANE_DEF['LT'] = (0.0, 1.0); rails.DRIVE_SIDE['LT'] = 1; s0 = 9000.0
    for k in range(2):
        def bld(sx, k=k):
            a = lambda n, pt, c, M, b=f'L{k}': asm2.add(f'L{k}_{n}', pt, c, T(sx, 0, 0) @ M, b); a('deck', '3027', asm2.DBG, T(0, -92, 0))
            for z in (-50, 50): a(f'side{z}', '2465', asm2.YEL, T(0, -116, z))
            for x_ in (-150, 150): a(f'end{x_}', '3010', asm2.YEL, T(x_, -116, 0) @ R('y', 90))
            for i in range(12): a(f'lk{i}', '3873', 72, T(-110 + 20*i, -104, 0), f'lk{k}_{i}')
        rails.cart('LT', s0 - 368*k, bld, 0.0, f'L{k}', f'L{k}')
    front, rear = (rails.cart_frame('LT', s0 - 368) @ np.array([150, -84, 10, 1.0]))[:3], rails.cart_stud('LT', s0); rails.coupler_at(front, (1.0, 0.0), 'Lcf', 'L1'); rails.coupler_at(rear, (-1.0, 0.0), 'Lcr', 'L0')
    rails.loco_at('LT', s0 - 368, 'Lloco', 'Lloco', 'L1', 'L1'); L = [dict(p) for p in P[n0:]]; del P[n0:]; way = Way([[18000.0, 0.0], [0.0, 0.0]])
    d = lambda full: ([(p['name'], p['part'], p['col'], p['body']) for p in L if full or not p['body'].startswith('lk')], np.array([p['M'] for p in L if full or not p['body'].startswith('lk')]), {})
    V['Lfull'], V['Lempty'] = (Train(d(f), r'^(L|lk)', np.eye(4), way) for f in (True, False))
    for S in 'AB': V['L' + S] = Way(pts('L' + S))
def link_train(S, t):
    w = V['L' + S]; t = (t + 20.0) % BEAT; s0 = 330.0; s1 = w.L - (w.X[-1][0] - 6800.0); D, x = trap(s1 - s0, 1300.0, 600.0); full = t < D + 4.0; s = s1 - x(t) if t < D + 8 else s0 + x(t - D - 8)      # front wagon
    q = V['Lfull' if full else 'Lempty']; n0 = len(P); q.put(s - q.u0, f'L{S}_', w, hide=covered)
    for p in P[n0:]: lcheck.RESTING[p['body']] = 'lies in the wagon' if 'lk' in p['body'] else 'rolls on the rails'
# ---------------------------------------------------------------- robots
import bridge
def robots_setup(): V['rob'] = None
def slot(k): return (-10050.0 + 400*(k//2), (-7750.0, -8300.0)[k % 2])
def itinerary(k):
    """moves of a robot from the line to its place: ('go', distance, forwards) / ('turn', degrees). Up the bridge nose first, down tail first (balance)"""
    x, z = slot(k); zb = bridge.ZB; xb = bridge.XB; return [('go', -1300.0 - ROB_Z0 + ROB_Z0 - ROB_ZE(zb), 1), ('turn', 90.0), ('go', robot_out.XC - xb, 1), ('turn', 180.0), ('go', xb - x, -1), ('turn', -90.0), ('go', z - zb, 1)]
ROB_Z0 = -1300.0
def ROB_ZE(zb): return zb
VR, AR, WR, AW = 260.0, 220.0, 45.0, 90.0       # LDU/s, LDU/s2, deg/s, deg/s2
def walk(k, t):
    """(x, z, yaw, travelled) after t seconds"""
    x, z, yaw, ph = robot_out.XC, ROB_Z0, 0.0, 0.0
    for m in itinerary(k):
        if m[0] == 'go': D, f = trap(abs(m[1]), VR, AR)
        else: D, f = trap(abs(m[1]), WR, AW)
        u = f(t)
        if m[0] == 'go': h = (R('y', yaw) @ np.array([0, 0, -1.0, 0]))[[0, 2]]*m[2]; x += h[0]*u; z += h[1]*u; ph += m[2]*u
        else: yaw += np.sign(m[1])*u
        if t < D: break
        t -= D
    return x, z, yaw, ph
R0 = 2                                          # robots already on the site at t = 0
def robot(k, t, pre):
    x, z, yaw, ph = walk(k, t); h = (R('y', yaw) @ np.array([0, 0, -1.0, 0]))[[0, 2]]; f = bridge.height
    a, b = f(x + 80*h[0], z + 80*h[1]), f(x - 80*h[0], z - 80*h[1]); m = f(x, z); y = max(.5*(a + b), m if abs(a - b) < 1 else 0); pitch = np.arctan2(a - b, 160.0)
    M = T(x, -y, z) @ R('y', yaw) @ R('x', np.degrees(pitch)*bridge.SGN) @ T(0, variants.ground(ph) + 4.0, 0); variants.robot('placer', M, ARM, ph, body=pre + 'rb', tag=pre); lcheck.RESTING[pre + 'rb'] = 'stands on its tracks'
ARM = 125.0
def robots(t):
    for k in range(0, 40):
        t0 = BEAT*(k - R0 + 1)
        if t >= t0: robot(k, t - t0 if k >= R0 - 1 else 1e6, f'R{k}_')
# ---------------------------------------------------------------- bricklayer
LAY0 = 2.0
def layer_setup():
    V['lay'] = Way(pts('se', True), pts('si')) if False else Way(pts('se', True), [[F.SX - 960, F.SZ + 240]], pts('si')); V['lay0'] = Way([[V['lay'].X[0][0], F.SZ + 240]]) if False else None
def layer_parts(d):
    hdr, M, rest = d; way = V['lay']; u0 = way.find([F.SX + 960, F.SZ + 240]); far = [[F.SX + 960 + u0, F.SZ + 240], [F.SX + 960 + u0 - way.L - 4000, F.SZ + 240]]; tr = Train(d, r'^(pw|load|sloco)', F.G_SITE, Way(far)); xg = float(np.mean([F.G_SITE[0, 3] + m[0, 3] for (n, pt, c, b), m in zip(hdr, M) if b == 'carL' and pt == '26910'])); tr.put(0.0, 's_', way, anchor=int(np.argmin([abs(u - way.find([xg, F.SZ + 240])) for u, _, _ in tr.W])))
    lcheck.RESTING.update({'s_' + b: r for b, r in rest.items()})
    for (n, pt, c, b), m in zip(hdr, M):
        if pt != '3811' and not re.match(r'^(pw|load|sloco)', b): asm2.add('s_' + n, pt, c, F.G_SITE @ m, 's_' + b)
# ---------------------------------------------------------------- everything
STATIC = []
def static():
    if not STATIC:
        P.clear(); F.floor(); F.tracks(True); F.road(); bridge.build(); F.joint(); halls_front()
        STATIC.extend(P)
    return STATIC
def halls_front():
    import gate
    for i, (a, b, c, d, h) in enumerate(HALLS):
        if b != XE: continue
        for e, x in (('f', a - 24.0), ('e', F.XEAST - 160.0)):
            c_, d_ = (c, d) if e == 'f' or d - c > 680 else (c + 60, d - 60)
            if e == 'f' and a < 3000: x = 2600.0
            z0, z1 = 20*np.floor(c_/20) + 0.0, 20*np.ceil(d_/20); nm = f'I{i}{e}'; x = 20*round(x/20); gate.GATES[nm] = ('x', x, z0, z1, 24*np.ceil(h/24)); gate.gate(nm)
def drop(scene, body, ph):
    for q in SV:
        if q['scene'] == scene and q['rx'].match(body) and (q['t0'] <= ph < q['t1'] or q['t0'] <= ph + BEAT < q['t1']): return True
    if scene == 'press' and body.startswith(('nwag', 'Vspc', 'Vloco')) and (V['t0'] <= ph or ph + BEAT < V['t1']): return True
    return False
_KEEP = {}
def build(t, static_too=True):
    setup(); S = scenes(); ph = t % BEAT
    for k in S: S[k].ask(t + LAY0 if k == 'layer' else t)
    D = {k: S[k].get() for k in S}; st = static() if static_too else []; P[:] = [dict(p, M=p['M'].copy()) for p in st]
    for k, nm, G, pre in (('line', 'line', None, 'l_'), ('works', 'works', F.G_WORKS, 'w_'), ('press', 'press', F.G_PRESS, 'p_')):
        hdr, M, rest = D[k]; lcheck.RESTING.update({pre + b: r for b, r in rest.items()}); dr = {}
        for (n, pt, c, b), m in zip(hdr, M):
            kk = (k, n)
            if kk not in _KEEP: _KEEP[kk] = F.keep(k, (n, pt, c, m, b)) and not (k == 'works' and re.match(r'(jp_)?trkLS_s0_(1[0-9]|[0-9])(_|$)', n) is not None and (G @ m)[0, 3] > XF + 100)
            if not _KEEP[kk]: continue
            if b not in dr: dr[b] = drop(k, b, ph)
            if dr[b] or k == 'works' and (re.match(r'f[345]$', b) or re.match(r'v[tp][345]', n)): continue
            if k == 'works' and b == 'f2' and pt == '3027': V['c2'] = (G @ m)[0, 3]
            if G is not None: m = G @ m
            if HIDE and b not in ('frame', 'plat') and k != 'press' and inside(m[0, 3], m[2, 3]): continue
            asm2.add(pre + n, pt, c, m, pre + b)
    for q in SV:
        for m in range(int(np.floor((t - 200)/BEAT)), int(np.floor((t + 200)/BEAT)) + 1):
            u = t - BEAT*m
            if q['t0'] <= u < q['t0'] + q['To']: q['A'].put(q['xo'](u - q['t0']), f'{q["name"]}{m % q["trains"]}o_', hide=covered)
            for a, d, f in q['legs']:
                if a <= u < a + d: q['B'].put(f(u - a), f'{q["name"]}{m % q["trains"]}i_', hide=covered)
    row(t); shunt(t); [link_train(s, t) for s in 'AB']; robots(t); layer_parts(D['layer']); return P
def row(t):
    """finished chassis roll down the ramp in a row, each pushed by the next"""
    import wheelst as ws
    ws.WALLS = False
    x = F.X0 - V['c2']
    if 'ramp' not in V:
        n0 = len(P); ws.ramp(x0=1140.6); V['ramp'] = [dict(p, name='wr_' + p['name'], M=F.G_WORKS @ p['M'], body='wr_frame') for p in P[n0:]]; del P[n0:]
    P.extend(dict(p) for p in V['ramp'])
    for i in range(3, 18):
        c = x + 320.0*(i - 2) + max(0.0, min(i - 3, 11))*1.0
        if HIDE and covered((F.X0 - c, F.ZW)): continue
        n0 = len(P); ws.chassis(0.0, 3, f'w_f{i}', f'w_f{i}', up=0.0); lcheck.RESTING[f'w_f{i}'] = 'rolls on the ramp'; G = F.G_WORKS @ ws.on_ramp(c, 1140.0)
        for p in P[n0:]: p['M'] = G @ p['M']
if __name__ == '__main__':
    if sys.argv[1] == 'info':
        setup()
        for q in SV: print(q['name'], 'leaves %.1f, back %.1f; way out %.1f s, way in %.1f s; %d trains; loading %.0f s; parts %d / %d' % (q['t0'], q['t1'], q['To'], q['Ti'], q['trains'], q['load'], q['A'].n, q['B'].n))
    if sys.argv[1] == 'audit':
        import flow, gate; gate.hidden = lambda x, z, m=0.0: inside(x, z); globals().update(HIDE=False); setup(); dt, t0, t1 = map(float, sys.argv[2:5]); old = None; tot = collections.Counter(); wh = collections.defaultdict(list)
        for i in range(int(round((t1 - t0)/dt)) + 1):
            t = t0 + i*dt; cur = flow.snap([p for p in build(t, False)])
            if old is not None:
                g, n = flow.diff(old, cur, dt)
                for kind, l in (('gone', g), ('new', n)):
                    for q in l:
                        if not inside(q[3][0, 3], q[3][2, 3]): tot[kind] += 1; wh[kind, flow.stem(q[2])].append((round(t, 2), q[1], q[3][[0, 2], 3].round().astype(int).tolist()))
            old = cur
        for k, l in sorted(wh.items(), key=lambda q: -len(q[1]))[:40]: print(k, len(l), l[:3])
        print('audit', t0, t1, dict(tot))
    if sys.argv[1] == 'clash':                                                      # everything that moves in the open, against all parts near it
        import contextlib, io; from scipy.spatial import cKDTree
        setup(); MOV = re.compile(r'^([SN][AB]\d|P[AB]\d|G\d|T[AB]\d|W\d|V\d|nw|L[AB]|R\d+_|w_f|s_(pw|load|sloco))'); bad = 0
        for t in map(float, sys.argv[2:]):
            A = [p for p in build(t) if not p['part'].startswith('~') and p['part'] != '3811' and not p['name'].startswith('pt_')]; X = np.array([p['M'][[0, 2], 3] for p in A]); mv = np.array([bool(MOV.match(p['body'])) for p in A])
            near = np.array([len(i) > 0 for i in cKDTree(X[mv]).query_ball_point(X, 230)]); K = [p for p, a, b in zip(A, mv, near) if a or b]; moving = {p['name'] for p, a in zip(A, mv) if a}
            keep_ = list(P); P[:] = K; r = lcheck.run(K, verbose=False); P[:] = keep_; c = [x[:3] for x in r['clashes'] if (x[0] in moving or x[1] in moving) and not re.search(r'trk\w*[ab]2?m_', x[0] + ' ' + x[1])]; nm = {p['name']: p for p in K}; bad += bool(c)
            print(f'{t:.2f}', len(K), 'parts', len(c), 'clashes', len(r['bad_fits']), 'bad fits', [(x, nm[x[0]]['M'][[0, 2], 3].round().astype(int).tolist()) for x in c[:6]], r['bad_fits'][:2], flush=True)
        print('time points with a clash:', bad)
