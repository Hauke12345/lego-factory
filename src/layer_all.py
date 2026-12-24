"""Runs the bricklayer's planner (layer.plan / timeline) over every brick structure that stands on the ground of the line.
usage: python3 layer_all.py    prints what can be planned, what not and why, and the time it takes"""
import collections, re, numpy as np
import line3, layer, closure
from asm2 import T, R
SITE = 420.0                                                        # width between the machine's track and the parts lane
def structures(P):
    C = closure.classify(P); F = [p for p, c in zip(P, C) if c in ('lay', 'hang') and p['body'] == 'frame' and not p['name'].startswith('tile_')]
    B = [layer.wbox(p) for p in F]; par = list(range(len(F)))
    def root(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    top = collections.defaultdict(list)
    for i, b in enumerate(B): top[round(b[0][1])].append(i)
    for i, b in enumerate(B):
        for y in range(round(b[1][1]) - 2, round(b[1][1]) + 3):
            for j in top.get(y, ()):
                if min(b[1][0], B[j][1][0]) - max(b[0][0], B[j][0][0]) > 8 and min(b[1][2], B[j][1][2]) - max(b[0][2], B[j][0][2]) > 8: par[root(i)] = root(j)
    G = collections.defaultdict(list)
    for i in range(len(F)): G[root(i)].append(i)
    return [[F[i] for i in g] for g in G.values()], [[B[i] for i in g] for g in G.values()]
def main():
    P = line3.build(line3.cycle(14/41, 'builder')); S, BB = structures(P); ok = 0; t = 0.0; why = collections.Counter(); n = 0
    for g, b in zip(S, BB):
        lo = np.min([q[0] for q in b], 0); hi = np.max([q[1] for q in b], 0); n += len(g)
        keep = []; bad = collections.Counter()
        for p, q in sorted(zip(g, b), key=lambda v: -v[1][1][1]):
            st = layer.box(p['part'])[2]
            if len(st) <= 1 and np.abs(st).sum() == 0 and 'Tile' in closure.title(p['part'].replace('.dat', '')): bad['tile, no stud to grip'] += 1; continue
            if q[0][1] < -240.5: bad['higher than ten bricks'] += 1; continue
            if q[1][1] < -1 and not any(abs(k['q'][0][1] - q[1][1]) < 3 and min(q[1][0], k['q'][1][0]) - max(q[0][0], k['q'][0][0]) > 8 and min(q[1][2], k['q'][1][2]) - max(q[0][2], k['q'][0][2]) > 8 for k in keep):
                bad['rests on something the bricklayer does not make'] += 1; continue
            keep.append(dict(p=p, q=q))
        for k, v in bad.items(): why[k] += v
        if not keep: continue
        if min(hi[0] - lo[0], hi[2] - lo[2]) > SITE: why['structure wider than the site (would need two passes)'] += len(keep)
        G = np.eye(4) if hi[2] - lo[2] <= hi[0] - lo[0] else R('y', 90)
        L = [dict(k['p'], M=G @ k['p']['M']) for k in keep]; c = np.mean([layer.wbox(q)[0] + layer.wbox(q)[1] for q in L], 0)/2; D = T(-round(c[0]/20)*20, 0, -80 - round(c[2]/20)*20); L = [dict(q, M=D @ q['M']) for q in L]
        try: s = layer.plan(L); K, _, _ = layer.timeline(s, 0.0)
        except ValueError as e: why[re.sub(r'[-\d.]+\S*', '', str(e))] += len(keep); continue
        ok += len(s); t += K[-1][0]
    print(f'{len(S)} structures, {n} parts; planned {ok} parts, {t/3600:.1f} h for one machine ({t/ok:.1f} s a part, without moving house)')
    for k, v in why.most_common(): print(f'  {v:5d} {k}')
if __name__ == '__main__': main()
