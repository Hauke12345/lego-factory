"""How far is the factory from copying itself? Sorts every part of the line by the way it could be put in place, and by who does it today.
usage: python3 closure.py [cfg]        prints the table, writes ../bom/closure.json

  floor   baseplates
  lay     upright part (studs up) with something under it: can be put down from above, course by course
  hang    upright, but nothing under it: only holds on to a part above it
  side    bricks, plates, tiles that sit sideways (on side studs)
  push    pins, axles, bushes, gears, beams, blocks: pushed on along an axis
  chain   tread links, chain links, rubber bands, cables
  bought  hub, motor, sensor, magnets, wheels with rubber: come from outside in one piece, like every single part"""
import sys, os, re, json, collections, functools
import numpy as np, asm2
LIB = '/usr/share/ldraw/parts/'
@functools.lru_cache(None)
def title(k):
    for d in (LIB, '/home/claude/ldraw/lib/complete/ldraw/parts/'):
        try: t = open(d + k + '.dat', errors='ignore').readline()[2:].strip()
        except OSError: continue
        m = re.match(r'~Moved to (\S+)', t, re.I)
        return title(m[1]) if m else t.lstrip('~_= ')
    return ''
def kind(k):
    t = title(k).lower()
    if '-l' in k or re.search(r'tread|chain link|cable|belt', t) or k in ('3873', '3711'): return 'chain'
    if re.search(r'electric|magnet|boost|sensor', t) and 'holder' not in t or k in ('26910', '26913', '26912'): return 'bought'
    if 'baseplate' in t: return 'floor'
    if re.match(r'(technic )?(brick|plate|tile|slope|train track|train wheel holder|magnet holder|panel|door|bracket|wedge|cone|turntable)', t) or 'track' in t or k == '2607': return 'stack'
    return 'push'
def classify(P):
    import lcheck
    B = []
    for p in P:
        V = lcheck.world_tris(p).reshape(-1, 3) if True else None
        B.append((V.min(0), V.max(0)) if len(V) else (p['M'][:3, 3] - 5, p['M'][:3, 3] + 5))
    lo = np.array([b[0] for b in B]); hi = np.array([b[1] for b in B]); out = [None]*len(P); K = [kind(p['part'].replace('.dat', '')) for p in P]
    st = [i for i, k in enumerate(K) if k in ('stack', 'floor')]; cell = collections.defaultdict(list)
    for i in st:
        if P[i]['M'][1, 1] < 0.99: continue
        for x in range(int(lo[i, 0]//80), int(hi[i, 0]//80) + 1):
            for z in range(int(lo[i, 2]//80), int(hi[i, 2]//80) + 1): cell[x, z].append(i)
    for i, k in enumerate(K):
        if k != 'stack': out[i] = k; continue
        if P[i]['M'][1, 1] < 0.99: out[i] = 'side'; continue
        ok = False; c = {j for x in range(int(lo[i, 0]//80), int(hi[i, 0]//80) + 1) for z in range(int(lo[i, 2]//80), int(hi[i, 2]//80) + 1) for j in cell[x, z]}
        for j in c:
            if j == i or P[j]['body'] != P[i]['body']: continue
            top = P[j]['M'][1, 3]                                                             # origin = top face
            if abs(top - hi[i, 1]) < 5 and min(hi[i, 0], hi[j, 0]) - max(lo[i, 0], lo[j, 0]) > 8 and min(hi[i, 2], hi[j, 2]) - max(lo[i, 2], lo[j, 2]) > 8: ok = True; break
        out[i] = 'lay' if ok else 'hang'
    return out
GROUPS = [('floor tiles under the tracks', lambda p: p['name'].startswith('tile_')), ('tracks', lambda p: p['part'].startswith(('5340', '5342'))),
          ('baseplates', lambda p: p['part'].startswith('3811')),
          ('robots and robot modules', lambda p: re.match(r'(robot|unit|bunit|spart|part|link[KMN]|Epart|utool|qkit|kit|head|track|core|arm)', p['body'])),
          ('wagons and locos', lambda p: re.search(r'wag|sled|loco|coupl|plung|plg', p['body']) and not p['body'].startswith('push')),
          ('fixed brick structures', lambda p: p['body'] == 'frame'), ('moving parts of the presses and stations', lambda p: True)]
def table(P):
    C = classify(P); T = collections.OrderedDict((g, collections.Counter()) for g, _ in GROUPS)
    for p, c in zip(P, C):
        for g, f in GROUPS:
            if f(p): T[g][c] += 1; break
    return T, C
if __name__ == '__main__':
    import line3
    P = line3.build(line3.cycle(14/41, sys.argv[1] if len(sys.argv) > 1 else 'builder')); T, C = table(P)
    cols = ['floor', 'lay', 'hang', 'side', 'push', 'chain', 'bought']
    print(f'{"":44s}' + ''.join(f'{c:>8s}' for c in cols) + '     all')
    S = collections.Counter()
    for g, t in T.items(): print(f'{g:44s}' + ''.join(f'{t[c]:8d}' for c in cols) + f'{sum(t.values()):8d}'); S.update(t)
    print(f'{"all":44s}' + ''.join(f'{S[c]:8d}' for c in cols) + f'{sum(S.values()):8d}')
    q = collections.Counter(p['part'].replace('.dat', '') for p, c in zip(P, C) if c == 'lay'); print('laid from above, by part:', ', '.join(f'{n} {k}' for k, n in q.most_common(24)))
    lay = [p for p, c in zip(P, C) if c == 'lay']; top = np.array([-p['M'][1, 3] for p in lay]); fr = np.array([p['body'] == 'frame' for p in lay])
    import layer
    stud = np.array([len(layer.box(p['part'])[2]) > 1 or np.abs(layer.box(p['part'])[2]).sum() > 0 or 'Tile' not in title(p['part'].replace('.dat', '')) for p in lay]); carpet = np.array([p['name'].startswith('tile_') for p in lay])
    ok = fr & (top <= 240.5) & stud
    print(f'laid parts: {len(lay)}; on the ground {fr.sum()}; of them tiles (no stud to grip) {(fr & ~stud).sum()}, {(fr & ~stud & carpet).sum()} of these under the tracks; higher than ten bricks {(fr & stud & (top > 240.5)).sum()}')
    print(f'the bricklayer (layer.py) can lay {ok.sum()} of {len(P)} parts = {100*ok.sum()/len(P):.0f} %, without the floor tiles {100*ok.sum()/(len(P) - carpet.sum()):.0f} %; on wagons and machines another {(~fr).sum()} (brick press, site_wagon.py)')
    wh = [p for p in P if re.search(r'_wh(pl|-?\d+_-?1(b|L|pin\d|a|w))$', p['name'])]; nl = sum(p['name'].endswith(('pl', 'b')) for p in wh); nw = sum(p['name'].endswith('_whpl') for p in wh)
    print(f'wagon undercarriages: {nw} with {len(wh) + nw} parts: laid by the bricklayer (layer_wagon.py) {nl + nw}, pushed on at the wheel station (wheelst.py) {len(wh) - nl}')
    onw = {p['body'] for p in P if p['name'].endswith('_whpl')}
    nb = sum(c == 'lay' and p['body'] in onw and p['part'] != '3027' and -p['M'][1, 3] <= 176.5 and not re.search(r'_wh', p['name']) and (len(layer.box(p['part'])[2]) > 1 or 'Tile' not in title(p['part'].replace('.dat', ''))) for p, c in zip(P, C))
    print(f'lower part of the walls on these wagons, up to 84 LDU above the deck: {nb} (layer_wagon.py)')
    n = ok.sum() + len(wh) + nw + nb; print(f'together {n} of {len(P)} parts = {100*n/len(P):.0f} %')
    asm2.P.clear(); layer.bogie(0, 'L', 0); layer.bogie(0, 'R', 0); layer.legs_beams(0); layer.carriage(0, 0, 0); Q = list(asm2.P); q = collections.Counter(classify(Q)); print('the bricklayer itself:', len(Q), 'parts:', dict(q))
    json.dump(dict(table={g: dict(t) for g, t in T.items()}, bodies=dict(collections.Counter(p['body'] for p in P))), open('../bom/closure.json', 'w'), indent=1)
