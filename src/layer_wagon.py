"""The bricklayer lays the chassis of a new wagon (plate 4x6, four Technic bricks 1x4, plate 6x16) on the smooth rail that leads to the wheel station (wheelst.py).
Nothing on a smooth rail would hold a part when the foot goes up again. So the first plate is put down in front of two lips and pushed under them, the foot
still on it; the lips hold it down by its outer studs, everything else is pressed onto it. The lips leave 40 LDU open for the bricks and end below the deck: the
finished chassis slides out forwards, pushed by the loco with the long nose, and pushes the row of waiting chassis on.
usage: python3 layer_wagon.py N [k0 k1]"""
import sys, numpy as np
import layer, wheelst, rails, asm2, lcheck
from asm2 import T, R, add, P, LBG, DBG, RED, YEL, ORG, BLU, BLK
Z0, UP = -70.0, wheelst.UP                       # centre line of the rail in the bricklayer's frame
SLIDE, PUSH = 110.0, 340.0
WALLS = True                                     # also the two brick walls of a supply wagon (wheelst.tool): the lips hold the wagon down for them too
def walls():
    """the walls of the wheel station's own tool wagon, in the wagon's frame"""
    import tunit
    keep = list(P); P.clear(); tunit.wall_holes(20.0, 'x', [(0, wheelst.Y1), (0, -106.0)], 'x', zs=(-10.0, 50.0)); W = [dict(p) for p in P]; P.clear(); P.extend(keep); return W
def target():
    out = [dict(p, name='ch_' + p['name'], M=T(0, -UP, Z0) @ p['M'], body='chassis') for p in walls()] if WALLS else []
    for n, p, c, M, g in [('deck', '3027', BLU, T(0, -92, 0), 'brick')] + rails.wheel_parts(0.0, 0.0):
        if g == 'brick': out.append(dict(name=f'ch_{n}', part=p, col=c if n == 'deck' else 19 if n != 'pl' else 14, M=T(0, -UP, Z0) @ M, body='chassis'))
    return out
def steps():
    W = target()
    B = [layer.wbox(p) for p in W]; low = max(b[1][1] for b in B)
    q = [dict(p, M=T(0, -low, 0) @ p['M']) for p in W]                                     # plan() wants the lowest part on the baseplate
    s = layer.plan(q)
    for st in s:
        nm = st['p']['name']; st['p'] = next(p for p in W if p['name'] == nm)
        for k in ('lo', 'hi'): st[k] = st[k] + np.array([0, low, 0])
    s[0]['slide'] = SLIDE; s[0]['press'] = []; g = min(layer.wbox(s[0]['p'])[2], key=lambda u: abs(u[0] - 10) + abs(u[1] - Z0 - 10)); c = (s[0]['lo'] + s[0]['hi'])/2
    s[0]['grip'] = (float(g[0]), float(g[1])); s[0]['dg'] = (float(g[0] - c[0]), float(g[1] - c[2]))
    w, row = 0, 0
    for st in s:                                                                           # nests: small parts two to a wagon, long walls in two rows, the deck alone
        dx, _, dz = st['hi'] - st['lo']
        if dz > 100: w += bool(row); st['slot'] = (w, 2); w += 1; row = 0
        elif dx > 100: st['slot'] = (w, 2); st['nz'] = -40.0 if row == 0 else 20.0; row += 1
        else: st['slot'] = (w, row); row += 1
        if row == 2: w += 1; row = 0
    for st in s:
        for sg in (-1, 1):
            if st['p']['name'].endswith(f'_{sg}b'): st['lim'][2, sg] = 0.0                      # no search towards the lip
    return s
def setup():
    if layer._S.get('job') == 'wagon': return
    layer.SHORT = 24.0; layer.FY = layer.YO - layer.RY + 272.0
    layer._S.clear(); S = layer._S; S['job'] = 'wagon'; s = S['steps'] = steps(); S['K'], S['Tr'], S['done'] = layer.timeline(s, 0.0); K = S['K']
    lift = [next(k[0] for k in K if k[4] == n) + 0.6 for n in range(len(s))]; tk = [(0.0, S['Tr'][1][1])]
    for n in range(len(s)): t0, x = S['Tr'][n + 1]; tk += [(max(t0, tk[-1][0] + .01), x), (max(lift[n], tk[-1][0] + .02), x)]
    S['tk'] = tk; S['DUR'] = K[-1][0]
def lips():
    a = lambda n, p, c, x, y, z: add(f'lp_{n}', p, c, T(x, y, z), 'plat')
    for s in (-1, 1):
        for i in range(2): a(f'c{s}{i}', '3001', LBG if i else DBG, 0, -116 - 24*i, Z0 + 60*s); a(f'd{s}{i}', '3062b', YEL, -50, -116 - 24*i, Z0 + 50*s)
        for i in range(2): a(f'p{s}{i}', '3020', DBG if i else LBG, 0, -148 - 8*i, Z0 + 60*s); a(f'q{s}{i}', '6141', YEL, -50, -148 - 8*i, Z0 + 50*s)     # round posts: the way in for the plate
        a(f'lip{s}', '3031', RED, 0, -164, Z0 + 60*s)                                           # 4x4: hangs on both stud rows of its column (sim/bench_forces.py)
def gantry_tracks(parts=(-960.0, 6), lp=True):
    """the bricklayer's own two tracks with their racks and the parts lane; parts: (start x, straights) of that lane"""
    import stops
    rails.STRAIGHT['LS'] = ((parts[0], layer.ZS), (1.0, 0.0), parts[1]*rails.SEG); rails.LANE_DEF['LS'] = (layer.ZS, 1.0); L_ = ['LL', 'LR', 'LS']
    for z, L in ((-layer.ZT, 'LL'), (layer.ZT, 'LR')): rails.STRAIGHT[L] = ((-960.0, z), (1.0, 0.0), 6*rails.SEG)
    if lp: rails.STRAIGHT['LP'] = ((-960.0, Z0), (1.0, 0.0), 6*rails.SEG); L_.append('LP')
    for L in L_: rails._PATHS.pop(L, None)
    taken = set(); rails.JUMP.clear()
    for s in (-1, 1): stops.reserve(taken, -1000, 1000, s*500 - 10, s*500 + 10)
    for L in L_: rails.track(L); rails.tiles(L, taken)
    for s in (-1, 1):
        for i in range(-3, 3):
            x = 160.0*i + 80
            add(f'rk{s}_{i}b', '3008', LBG, T(x, -24, s*500)); add(f'rk{s}_{i}p', '3460', DBG, T(x, -32, s*500))
            for d in (-40, 40): add(f'rk{s}_{i}r{d}', '3743', YEL, T(x + d, -40, s*500))
def static():
    gantry_tracks()
    for i in range(-2, 2):
        for j in range(-1, 1): add(f'bp{i}_{j}', '3811', LBG, T(640*i + 320, 0, 640*j + 330))
    a = lambda n, p, c, x, y, z: add(f'pl_{n}', p, c, T(x, y, Z0 + z), 'plat'); lcheck.RESTING['plat'] = 'stands on the rails against the first pillar of the elevated track'
    for k, x in enumerate((0.0, 360.0, 720.0)): rails.wagon_wheels(x, Z0, 'plat', f'pl{k}'); a(f'deck{k}', '92438', DBG, x, -92, 0)
    wheelst.rail(a, -160, 800, (0.0, 360.0, 720.0)); lips()
T_PUSH = 3.0
def dur(): setup(); return layer._S['DUR'] + 0.6 + T_PUSH
def build(t):
    setup(); S = layer._S; td = S['DUR']; st0 = layer.static; layer.static = static
    try: layer.build(min(t, td))
    finally: layer.static = st0
    g = 0.5 - 0.5*np.cos(np.pi*np.clip((t - td - .3)/T_PUSH, 0, 1)); tip = -190.0 + (PUSH + 30)*g; dx = max(0.0, tip + 160)
    if dx > 0:
        for p in P:
            if p['name'].startswith('ch_'): p['M'] = T(dx, 0, 0) @ p['M']; p['body'] = 'chassis'
    lcheck.RESTING['chassis'] = 'lies on the smooth rail'
    n0 = len(P); wheelst.chassis(340.0 + max(0.0, dx - 20.0), 0, 'chw', 'cw'); lcheck.RESTING['chw'] = 'lies on the smooth rail'                      # the one before it
    wheelst.push_loco(tip)
    for p in P[n0:]: p['M'] = T(0, 0, Z0) @ p['M']
    return P
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 12; k0, k1 = (int(x) for x in sys.argv[2:4]) if len(sys.argv) > 3 else (0, N); D = dur(); bad = 0
    print('steps', [(s['p']['name'], s['grip'], len(s['press'])) for s in layer._S['steps']], 'duration %.0f s' % D)
    for i in range(k0, k1):
        t = D*(i + .5)/N; q = lcheck.run(build(t), verbose=False); c = [a[:3] for a in q['clashes']]; u = [str(x) for x in q['unconnected']]
        u = [x for x in u if 'frame' not in x and 'load' not in x and ' trk' not in x]
        bad += bool(c or q['bad_fits'] or u)
        if c or q['bad_fits'] or u or i % 10 == 0: print(f'{t:.2f}', len(P), len(c), c[:9], q['bad_fits'][:3], [x[:80] for x in u[:3]], flush=True)
    print('time points with a fault:', bad, 'of', k1 - k0)
