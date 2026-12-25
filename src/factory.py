"""The whole factory in one world. Construction parts come in on ONE side only (the east edge, x = XEAST) and nothing ever leaves: trains commute between the loading yard behind that edge
and the stations, finished wagons and robots go to the building site in the south-west.
  plan coordinates = those of the robot line (line3.py); works.py and site_wagon.py stand turned by 180 degrees, so that parts enter in the east and products leave in the west
  double lines : one track out, one track in between two sets of points; two or three trains take turns (one works, one is loaded in the yard, one waits before the station).
                 The points never need switching: a leaving train always takes the branch, a returning one trails through.
  points       : LEGO 53404 / 53407 (32 studs long, with a return curve 48 studs to a parallel track 16 studs beside). LDraw 2303 lacks them: orange stand-ins ('~PT')
usage: python3 factory_snap.py (once), python3 factory.py check | sum ; pictures: factory_view.py"""
import sys, re, numpy as np
import asm2, rails, lcheck, factory_snap, robot_out
from asm2 import T, R, add, P, LBG, DBG, ORG, YEL, BLK
Path, SEG, RC = rails.Path, 320.0, 800.0; Q90 = np.pi/2
XEAST = 10240.0; XWEST = -11840.0; ZN, ZS = 14730.0, -17590.0                          # edges of the world (ZN is the robot line's + side)
X0, ZW = 2240.0, -14390.0                        # wagon works: its origin
XP, ZP = -8920.0, -15690.0                      # brick press
SX, SZ = -8680.0, -10240.0                      # bricklayer on the building site
RY = R('y', 180); G_WORKS = T(X0, 0, ZW) @ RY; G_PRESS = T(XP, 0, ZP) @ RY; G_SITE = T(SX, 0, SZ)
LINES = {}; PTS = []; ROLE = {}
def line(name, p, h, role, *segs):
    """segs: number = straights, 'L' / 'R' = quarter curve (L: towards +z when heading +x)"""
    q = Path(p, h)
    for s in segs: q.S(s*SEG) if not isinstance(s, str) else q.A(Q90, 1 if s == 'L' else -1)
    LINES[name] = q; ROLE[name] = role; return q
def points(p, h, side, name, role):
    """straight leg from p along h (3 straights, the first two are the points), branch to side (+1: local +z); returns the ends of both legs"""
    p, h = np.array(p, float), np.array(h, float); w = np.array([-h[1], h[0]]); PTS.append((name, p, h, side)); line(name + 'm', p, h, role, 3)
    return p + 960*h, p + 960*h + 320*side*w
def double(name, p, h, side, role, main, branch, tail, wide=False):
    """from the station's track end p: points, two parallel tracks, points, siding in the yard. main / branch: segments of the two tracks.
    wide: a second set of points on the parallel track brings it 32 studs away: trains with tools are up to 25 studs wide"""
    a, b = leads(p, h, side, name + 'a', role, wide); m = line(name + 'i', a, h, role, *main); o = line(name + 'o', b, h, role, *branch); return yard(name, m, o, role, tail, wide)
def leads(p, h, side, name, role, wide):
    a, b = points(p, h, side, name, role)
    if wide: h = np.array(h, float); a = line(name + 'e', a, h, role, 3).p; b = points(b, h, side, name + '2', role)[1]
    return a, b
def yard(name, m, o, role, tail, wide):
    d = o.p - m.p; hh = m.h; D = 640 if wide else 320; assert abs(d @ hh) < 1 and abs(np.linalg.norm(d) - D) < 1 and hh[0] > .99, (name, m.p, o.p)
    e = m.p + (1920 if wide else 960)*hh; leads(e, -hh, int(np.sign(np.array([hh[1], -hh[0]]) @ d)), name + 'b', role, wide); return line(name + 'y', e, hh, role, tail)
def network():
    LINES.clear(); PTS.clear(); ROLE.clear()
    for s, S in ((1, 'A'), (-1, 'B')):                                                        # s = -1: mirrored side
        t = lambda c: c if s > 0 else {'L': 'R', 'R': 'L'}[c]
        double('S' + S, (-1450, 7880*s), (0, s), -s, 'units', (2, t('R'), 14), (t('R'), 12), 14, True)                   # supply trains of the track-unit lines
        double('N' + S, (2880, 4200*s), (0, s), s, 'kits', (t('R'), 3), (1, t('R'), 4), 14)                              # kit parts   (branch on the -x side)
        line('P' + S, (3060, PZ*s), (0, s), 'kits', t('R'), 19)                                                         # pins
        line('L' + S, (-1870, 8480*s), (0, s), 'units', 8, t('R'), 35)                                                  # chain links for the link belt
    double('E', (-6760, -20), (-1, 0), -1, 'tools', (2, 'R', 36, 'R', 42), ('R', 32, 'R', 40), 13, True)               # tool parts (north about)
    q = line('Gi', (-6500, -4340), (0, -1), 'arms', 'R', 8, 'R', 54, 'R', 39); o = line('Go', (-3620, -6260), (0, -1), 'arms', 'R', 19, 'R', 62, 'R', 41)      # arm parts drive through: in at G, out at H
    yard('G', q, o, 'arms', 17, True)
    line('TA', (X0 - 2080, ZW - 220), (-1, 0), 'works', 'L', 0, 'L', 31); line('TB', (X0 - 2080, ZW + 220), (-1, 0), 'works', 'R', 0, 'R', 31)     # wheel tools
    double('W', (XP + 3380, ZW - 220), (1, 0), -1, 'press', (1, 'R', 1, 'L', 20), ('R', 1, 'L', 21), 17)              # bricks for the press
    line('si', (-9640, -10000), (-1, 0), 'site', 'L', 18, 'L', 61)                                                     # bricks for the site
    line('se', (-7720, -10000), (1, 0), 'site', 'R', 8)                                                                # its empty wagons go on ahead
    # new wagons: stub 'Vs' (they get their couplers in the hall at its west end), points to the press (V) or to the building site (Vw)
    line('Vs', (XV0, ZW + 320), (1, 0), 'wagons', 8); points((XV0, ZW + 320), (-1, 0), -1, 'Vb', 'wagons'); points((XP + 3380, ZW), (1, 0), 1, 'Va', 'wagons'); line('Vr', (X0 - 4660, ZW), (-1, 0), 'wagons', 3); line('Vw', (XV0 - 960, ZW + 640), (-1, 0), 'wagons', 3, 'R', 16)
XV0 = XP + 3380 + 1920.0                        # west end of the stub
PZ = 4380.0
# ---------------------------------------------------------------- stand-in for the points' branch
import ldr
_op = ldr.part
def _branch(side):
    u = np.linspace(0, 1, 25); a = 654.0; b = 259.0*side; m = np.tan(np.radians(22.5))*side
    x = a*u; z = (3*u**2 - 2*u**3)*b + (u**3 - u**2)*a*m; d = np.gradient(np.stack([x, z], 1), axis=0); d /= np.linalg.norm(d, axis=1)[:, None]; n = np.stack([-d[:, 1], d[:, 0]], 1); C = np.stack([x, z], 1); tr = []
    def quad(p, q, r, s): tr.extend([[p, q, r], [p, r, s]])
    def bar(c0, c1, w, y0, y1):
        c0, c1 = np.array(c0), np.array(c1); t = (c1 - c0)/np.linalg.norm(c1 - c0); v = np.array([-t[1], t[0]])*w; k = [c0 - v, c0 + v, c1 + v, c1 - v]; lo = [np.array([p[0], y1, p[1]]) for p in k]; hi = [np.array([p[0], y0, p[1]]) for p in k]
        quad(*hi)
        for i in range(4): quad(lo[i], lo[(i + 1) % 4], hi[(i + 1) % 4], hi[i])
    for i in range(24):
        for s in (-50, 50): bar(C[i] + s*n[i], C[i + 1] + s*n[i + 1], 5, -16, 0)
    for i in range(5, 25, 2): bar(C[i] - 78*n[i], C[i] + 78*n[i], 18, 0, 8)
    return np.array(tr)
def part(n):
    if n in ('~PT+', '~PT-'): t = _branch(1 if n[-1] == '+' else -1); return dict(tris=t, cols=np.full(len(t), 16), snaps=[], title='stand-in for LEGO 53404 / 53407')
    return _op(n)
ldr.part = part
# ---------------------------------------------------------------- the stations, from the snapshots
def _lane_piece(nm):
    m = re.search(r'trk([A-Z]+)_[sc]\d+_\d+', nm); return m.group(1) if m else None
def keep(k, q):
    nm, pt, col, M, body = q; x, z = M[0, 3], M[2, 3]
    if pt == '3811' or nm.startswith('gt'): return False                                     # the world has its own floor; inner gates are gone
    if k == 'line':
        L = _lane_piece(nm)
        if L in ('SA', 'SB'): return abs(z) < 7880
        if L in ('NA', 'NB'): return abs(z) < 4200
        if L in ('PA', 'PB'): return abs(z) < PZ
        if L == 'G': return z > (-4340 if x < -5000 else -6260)
    if k == 'works':
        if nm.startswith(('trkS', 'jpS')): return x < 2080
        if _lane_piece(nm) == 'LS': return x > 960 - 4500
        if nm.startswith('ploco'): return True
    if k == 'press' and _lane_piece(nm): return x < 1100
    return True
def put(L, G, pre, k=None):
    for q in L:
        if k is None or keep(k, q): add(pre + q[0], q[1], q[2], G @ q[3], pre + q[4])
def group_key(b):
    m = re.search(r'loco[f]?', b)
    if m: return m.group(0)
    m = re.search(r'(\d+|X)', b.split('_')[0]); return m.group(1) if m else '0'
def train_on(L, lane_pt, lane_h, name, s_mid, pre, rev=False):
    """lane_pt, lane_h: a point and the heading of the straight lane the snapshot train stands on"""
    lane_pt, h = np.array(lane_pt, float), np.array(lane_h, float); F = rails.frame(lane_pt, h); I = np.linalg.inv(F); path = LINES[name]; grp = {}
    for q in L: grp.setdefault(group_key(q[4]), []).append((I @ q[3], q))
    # middle of each wagon: from its wheels
    mid = {}
    for g, l in grp.items():
        w = [m[0, 3] for m, q in l if q[1].startswith(('u9241', '55423', '3749'))]
        mid[g] = .5*(min(w) + max(w)) if w else np.mean([m[0, 3] for m, q in l])
    s0 = .5*(min(mid.values()) + max(mid.values()))
    for g, l in grp.items():
        s = s_mid + (mid[g] - s0)*(-1 if rev else 1); p, hd = path.pose(float(s), rails.WAX); W = rails.frame(p, -hd if rev else hd) @ T(-mid[g], 0, 0)
        for m, q in l: add(pre + q[0], q[1], q[2], W @ m, pre + q[4])
# ---------------------------------------------------------------- floor, road for the robots, portals in the east
def zone(x, z):
    """area of a baseplate with its centre at (x, z); every area has a colour of its own"""
    a = abs(z)
    if x > 5700: return 'yard'
    if -10900 < x < -3300 and -12800 < z < -7500: return 'site'
    if z < -11900: return 'press' if x < -5100 else 'wagons'
    if -3840 < x < 5700 and a < 640 or (-3200 < x < -2560 and -8000 < z < 0): return 'line'
    if -2560 < x < 0 and a < 9400: return 'units'
    if x > 0 and a < 6500: return 'kits'
    if -7050 < x < -3200 and -2900 < z < 1400: return 'arms'
    return 'hall'
ZCOL = {'yard': 19, 'site': 10, 'hall': LBG, 'units': 73, 'kits': 378, 'line': 15, 'arms': 335, 'wagons': 31, 'press': 226}       # tan, green, grey, blue, sand green, white, sand red, lavender, yellow
def floor():
    isl = (XP - 1720, XP + 3680, ZP - 660, ZP + 1920)                                      # the press stands half a stud off the grid: baseplates of its own
    for ix in range(int(np.ceil((XWEST - 320)/640)), int(np.floor((XEAST - 320)/640)) + 1):
        for iz in range(int(np.ceil((ZS - 330)/640)), int(np.floor((ZN - 330)/640)) + 1):
            x, z = 640*ix + 320, 640*iz + 330; add(f'bp_{ix}_{iz}', '3811', ZCOL[zone(x, z)], T(x, 0, z), 'floor')
def road():
    """from the exit rails of the line down to the ground, one plate every 160 LDU, then over the baseplates"""
    z0 = -1430.0; n = 0
    for k in range(14):
        h = 120 - 8*(k + 1); z = z0 - 80 - 160*k
        for s in (-140, 140):
            for j, dz in enumerate((-40, 40)):
                y = 0.0; i = 0
                while h + y > 8 + 23.9: y -= 24; add(f'rd{k}_{s}_{j}_{i}', '3001', DBG if (k + i) % 2 else LBG, T(XC + s, y, z + dz) @ R('y', 90), 'frame'); i += 1
                while h + y > 8.1: y -= 8; add(f'rd{k}_{s}_{j}_{i}', '3020', DBG if (k + i) % 2 else LBG, T(XC + s, y, z + dz) @ R('y', 90), 'frame'); i += 1
                add(f'rd{k}_{s}_{j}_t', '87079', BLK, T(XC + s, y - 8, z + dz) @ R('y', 90), 'frame')
XC = robot_out.XC
def portals():
    """goods-in: one brick portal per siding, all on the east edge"""
    import gate
    for i, (z, w) in enumerate(INLET()):
        nm = f'I{i}'; gate.GATES[nm] = ('x', XEAST - 160.0, z - w/2, z + w/2, 408); gate.gate(nm)
def INLET():
    Z = sorted([q.p[1] for n, q in LINES.items() if n.endswith('y') or n in ('PA', 'PB', 'LA', 'LB', 'TA', 'TB', 'si')] + [0.0, ZW - 310]); out = []
    g = [[Z[0]]]
    for z in Z[1:]:
        if z - g[-1][-1] < 440 and z - g[-1][0] < 440: g[-1].append(z)
        else: g.append([z])
    return [(20*round((l[0] + l[-1])/40), 40*round((l[-1] - l[0] + 360)/40)) for l in g]
DROP = {'pad_trkEo_c0_0_0'}                        # in the way of a return curve; five others carry that piece
def tracks(supports=True):
    rails.JUMP.clear(); taken = {'jumpers'}
    for n, q in LINES.items():
        rails._PATHS[n] = q; rails.track(n)
        if supports: rails.tiles(n, taken)
    P[:] = [e for e in P if e['name'] not in DROP]
    for n, p, h, side in PTS:
        for e in P:
            if e['name'] in (f'trk{n}m_s0_0', f'trk{n}m_s0_1'): e['col'] = ORG
        F = rails.frame(p, h, rails.Y_TRK); add('pt_' + n, '~PT' + ('+' if side > 0 else '-'), ORG, F, 'frame')
        q = Path(p + 960*h + 320*side*np.array([-h[1], h[0]]), -h); q.A(rails.ARC, side)       # return curve, seen from the parallel track
        for nm, pt, M in q.pieces('rc' + n): add(nm, pt, DBG, M, 'frame')
def joint():
    """sketch only: where the tool-parts track and the arm-parts siding meet beside the tool / arm press (they were alternatives of one place so far; the siding must move 100 LDU to fit real points)"""
    for i in range(3): add(f'pt_J{i}', '53401', ORG if i else DBG, T(-6600 + 320*i, rails.Y_TRK, -20), 'frame')
    for e in P:
        if e['name'] in ('l_trkG_c1_3', 'l_trkG_c1_2'): e['col'] = ORG
def robots(S):
    G = lambda x, z, a: T(x, 0, z) @ R('y', a)
    for i, (k, x, z, a) in enumerate((('builder', XC, -4300, 0), ('tug', XC, -6100, 0), ('lifter', XC - 300, -8900, 90), ('placer', -5000, -9300, 90), ('builder', -6900, -9250, 180), ('tug', -7600, -8900, 90), ('placer', -5300, -10300, 90))): put(S['rb_' + k], G(x, z, a), f'rb{i}_')
def build(supports=True, extra=True):
    S = factory_snap.load(); P.clear(); network(); floor(); tracks(supports); road(); portals()
    put(S['line'], np.eye(4), 'l_', 'line'); put(S['works'], G_WORKS, 'w_', 'works'); put(S['ramp'], G_WORKS, 'wr_'); put(S['press'], G_PRESS, 'p_', 'press'); put(S['layer'], G_SITE, 's_', 'layer')
    joint()
    if extra: trains(S); robots(S)
    return P
def trains(S):
    for s, X in ((1, 'A'), (-1, 'B')):
        train_on(S['trS'], (-1450, 0), (0, -1), f'S{X}i', 4100.0, f'xS{X}1', rev=False); train_on(S['trS'], (-1450, 0), (0, -1), f'S{X}y', 1920.0, f'xS{X}2')
        train_on(S['trN'], (2880, 0), (0, -1), f'N{X}y', 1500.0, f'xN{X}1')
    train_on(S['trE'], (0, -20), (1, 0), 'Ei', 4500.0, 'xE1', rev=True); train_on(S['trE'], (0, -20), (1, 0), 'Ey', 1500.0, 'xE2', rev=True)
    train_on(S['trG'], (-6500, 0), (0, 1), 'Gy', 2700.0, 'xG1', rev=True); train_on(S['trG'], (-6500, 0), (0, 1), 'Gi', 8000.0, 'xG2', rev=True)
HALF = dict(units=245, kits=110, hubs=110, tools=230, arms=275, works=215, press=80, site=80, wagons=80)      # widest part of the trains, from the lane's middle
HALF_L = dict(PA=155, PB=155, LA=80, LB=80)
def grp(n): return 'V' if n[0] == 'V' else re.sub(r'(a2?m|b2?m|[ab]e|[iyo])$', '', n) if n not in ('si',) else n
KNOWN = [{'NAam', 'PA'}, {'NBam', 'PB'}, {'TA', 'TB'}]
def clearance():
    """trains on different tracks, and trains and the stations, must not touch: plan distance of the tracks against the half widths (20 LDU more for curves)"""
    from scipy.spatial import cKDTree
    W = {n: HALF_L.get(n, HALF[ROLE[n]]) + 10 for n in LINES}; X = {n: np.array([q.at(s)[0] for s in np.arange(0, q.L + 1, 40.0)]) for n, q in LINES.items()}; bad = 0; N = list(LINES)
    for i, a in enumerate(N):
        for b in N[i + 1:]:
            if grp(a) == grp(b) and not {a[-1], b[-1]} == {'i', 'o'}: continue
            d = cKDTree(X[a]).query(X[b])[0]; k = int(d.argmin())
            if {a, b} in KNOWN: continue
            if d[k] < W[a] + W[b]: bad += 1; print('tracks', a, b, 'distance', round(d[k]), 'need', W[a] + W[b], 'at', X[b][k].round())
    # (tracks that run side by side inside a station already, 180 and 440 LDU apart, were checked there: there trains pass at different times)
    S = [p for p in P if p['name'][:2] in ('l_', 'w_', 'p_', 's_', 'rd') and p['M'][1, 3] < -20 and not re.search('trk|jp|pad_', p['name'])]; Q = np.array([p['M'][[0, 2], 3] for p in S])
    for n in N:
        d, j = cKDTree(X[n]).query(Q); h = d < W[n]
        if h.any(): bad += 1; import collections; print('station', n, int(h.sum()), 'parts, nearest', round(d.min()), collections.Counter(S[i]['body'] for i in np.nonzero(h)[0]).most_common(4), Q[d.argmin()].round())
    print('clearance problems:', bad)
def clashes():
    """the new tracks with their supports, the road, the portals and the standing trains against each other and against every station part near them"""
    from scipy.spatial import cKDTree
    A = [p for p in P if not p['part'].startswith('~') and p['part'] != '3811']; old = [p['name'][:2] in ('l_', 'w_', 'p_', 's_') or p['name'].startswith('wr_') for p in A]
    X = np.array([p['M'][[0, 2], 3] for p in A]); new = ~np.array(old); near = np.array([len(i) > 0 for i in cKDTree(X[new]).query_ball_point(X, 420)]); K = [p for p, a, b in zip(A, new, near) if a or b]
    keep = list(P); P[:] = K; r = lcheck.run(K, verbose=False); P[:] = keep; nm = {p['name']: p for p in K}; isnew = {p['name'] for p, a in zip(A, new) if a}
    c = [x for x in r['clashes'] if (x[0] in isnew or x[1] in isnew) and not ('pt_' in x[0] + x[1])]
    # a point's straight leg and its return curve run into the neighbouring pieces only where the stand-in is
    print(len(K), 'parts checked,', len(c), 'clashes'); return c, nm
if __name__ == '__main__':
    if sys.argv[1] == 'clash':
        build(True, True); c, nm = clashes()
        for x in c[:60]: print(x[:3], nm[x[0]]['M'][[0, 2], 3].round())
    if sys.argv[1] == 'clear': build(False, False); clearance()
    if sys.argv[1] == 'sum':
        network()
        for n, q in LINES.items(): print(n, ROLE[n], q.p0.round(), '->', q.p.round(), 'L', round(q.L), round(q.L*.0004, 1), 'm')
        print('total track', round(sum(q.L for q in LINES.values())*.0004), 'm', INLET())
