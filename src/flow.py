"""Continuity check: does every part really travel through the factory, or does it appear, vanish or jump somewhere?
Two neighbouring time points of a scene are compared. Parts are matched by type and place, not by name (a part changes its name when a tool hands it over).
Whatever finds no partner within VMAX*dt is reported: 'new' (appears), 'gone' (vanishes). Pairs further apart than normal show up as both.
usage: python3 flow.py SCENE dt [t0 t1]     SCENE: builder tug placer lifter (whole line, one cycle, run over the seam) | works (wagon works) | press (brick press)"""
import sys, re, collections, numpy as np
import gate
VMAX = 1700.0                                   # LDU/s = 68 cm/s, above the fastest wagon
_ID = lambda p: re.match(r'^(8554\d)', p).group(1) if re.match(r'^8554\d', p) else p    # rubber bands: one part, whatever its stretch
def snap(P): return [(_ID(p['part']), p['name'], p['body'], np.array(p['M'], float)) for p in P]
def diff(A, B, dt):
    """A, B: snapshots. Returns ([gone], [new])"""
    lim = VMAX*dt + 8; a, b = collections.defaultdict(list), collections.defaultdict(list)
    for q in A: a[q[0]].append(q)
    for q in B: b[q[0]].append(q)
    gone, new = [], []
    for p in set(a) | set(b):
        U, V = a[p], b[p]; nu = {q[1]: i for i, q in enumerate(U)}; mu, mv = [-1]*len(U), [-1]*len(V)          # partner of U[i], of V[j]
        for j, q in enumerate(V):                                       # same name and close by
            i = nu.get(q[1], -1)
            if i >= 0 and mu[i] < 0 and np.linalg.norm(q[3][:3, 3] - U[i][3][:3, 3]) < lim: mu[i], mv[j] = j, i
        XU = np.array([q[3][:3, 3] for q in U]).reshape(-1, 3); XV = np.array([q[3][:3, 3] for q in V]).reshape(-1, 3); H = lambda X: [gate.hidden(x[0], x[2]) for x in X]
        for X, Y, hy, mx, my in ((XU, XV, H(XV), mu, mv), (XV, XU, H(XU), mv, mu)):          # handed over or moved up in a row: a chain of partners that ends at a part without one, or behind a gate
            for j0 in [j for j in range(len(Y)) if my[j] < 0]:
                if hy[j0] or not len(X): continue
                back, todo, seen, end = {}, [j0], set(), None
                while todo and end is None:
                    j = todo.pop(0); d = np.linalg.norm(X - Y[j], axis=1)
                    for i in np.argsort(d):
                        if d[i] >= lim: break
                        if i in seen: continue
                        seen.add(i); back[i] = j
                        if mx[i] < 0 or hy[mx[i]]: end = i; break
                        todo.append(mx[i])
                if end is not None and mx[end] >= 0: my[mx[end]] = -1                          # that one came in (went out) through the gate
                while end is not None:
                    j = back[end]; nxt = my[j]; mx[end], my[j] = j, end; end = nxt if nxt >= 0 else None
        gone += [U[i] for i in range(len(U)) if mu[i] < 0]; new += [V[j] for j in range(len(V)) if mv[j] < 0]
    return gone, new
def stem(n): return re.sub(r'\d+(\.\d+)?', '#', n)
def scene(name):
    """-> (build(t), length of one cycle)"""
    if name == 'works': import works; gate.hidden = works.hidden; return (lambda t: works.build(t % works.cycle_time())), works.cycle_time()
    if name == 'press': import site_wagon as w; gate.hidden = w.hidden; return (lambda t: w.build(t % w.DUR)), w.DUR
    import line3; tot = sum(d for _, d in line3.PHASES)
    return (lambda t: line3.build(line3.cycle((t % tot)/tot, name))), tot
def audit(name, dt, t0=None, t1=None, verbose=True):
    f, L = scene(name); t0 = 0.0 if t0 is None else t0; t1 = L if t1 is None else t1; n = int(round((t1 - t0)/dt)); old = snap(f(t0)); tot = collections.Counter(); where = {}
    for i in range(1, n + 1):
        t = t0 + i*dt; cur = snap(f(t % L)); g, w = diff(old, cur, dt); old = cur; g, w = ([q for q in l if not gate.hidden(q[3][0, 3], q[3][2, 3])] for l in (g, w))
        for kind, q in (('gone', g), ('new', w)):
            by = collections.defaultdict(list)
            for p in q: by[p[2]].append(p)
            for b, l in by.items():
                c = np.mean([p[3][:3, 3] for p in l], 0); tot[kind] += len(l)
                where.setdefault((kind, stem(b)), []).append((round(t % L, 2), len(l), c.round().astype(int).tolist(), sorted({stem(p[1]) for p in l})[:3]))
                if verbose: print(f'{t:6.2f} {kind:4s} {len(l):3d} {b:12s} at {c[0]:6.0f} {c[1]:5.0f} {c[2]:6.0f}  {", ".join(sorted({stem(p[1]) for p in l})[:4])[:110]}', flush=True)
    for (kind, b), l in sorted(where.items(), key=lambda q: -sum(x[1] for x in q[1])): print(f'SUM {kind:4s} {b:14s} {sum(x[1] for x in l):4d} parts at {len(l):3d} times {[x[0] for x in l][:5]} near {l[0][2]} {",".join(l[0][3])[:70]}')
    print(name, 'parts that appear:', tot['new'], ' vanish:', tot['gone']); return tot
if __name__ == '__main__':
    audit(sys.argv[1], float(sys.argv[2]), *(float(x) for x in sys.argv[3:5]))
