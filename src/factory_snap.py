"""Snapshots of all stations for factory.py (each scene in its own process: some modules change shared lanes). python3 factory_snap.py -> /home/claude/work/snap.pkl"""
import sys, pickle, re, subprocess, collections, numpy as np
OUT = '/home/claude/work/snap_%s.pkl'
def dump(P): return [(p['name'], p['part'], p['col'], np.array(p['M'], float), p['body']) for p in P]
def main(k):
    import asm2
    if k == 'line':
        import line3; S = {}; best = {}
        S['line'] = dump(line3.build(line3.cycle(48.0/line3.TOT, 'placer')))
        for cfg in ('builder', 'placer'):                                   # full trains: the time with most parts on them while they stand on the straight
            for t in np.arange(1.0, 55.0, 3.0):
                L = dump(line3.build(line3.cycle(t/line3.TOT, cfg)))
                for tr, rx, ax in (('S', r'^(s(wag|plung|part)A[0-9X]|slocoA)', 2), ('N', r'^(q\w*A\d?|qlocoA)$', 2), ('P', r'^pw(A|locoA)', 2), ('E', r'^(E\d(wag|plg)|Eloco)', 0), ('G', r'^(G\d+(wag|plg)|Glocof?)', 0)):
                    Q = [q for q in L if re.match(rx, q[4]) and not q[4].startswith('qram')]
                    if tr == 'G':
                        X = np.array([q[3][[0, 2], 3] for q in Q if 'loco' in q[4] or 'wag' in q[4]]).reshape(-1, 2)
                        if not len(X) or X[:, 1].max() > -900: continue      # the whole train on one leg
                    if len(Q) > len(best.get(tr, (0, []))[1]): best[tr] = (t, Q)
        for tr, (t, Q) in best.items(): S['tr' + tr] = Q; print(tr, 't', t, len(Q), sorted({q[4] for q in Q})[:40])
    if k == 'works':
        import works, wheelst; S = dict(works=dump(works.build(30.0))); asm2.P.clear(); wheelst.ramp(x0=2100.0); S['ramp'] = dump(asm2.P)
    if k == 'press': import site_wagon; S = dict(press=dump(site_wagon.build(22.0)))
    if k == 'layer': import layer; S = dict(layer=dump(layer.build(260.0)))
    if k == 'robots':
        import variants; S = {}
        for kind in ('builder', 'tug', 'placer', 'lifter'): asm2.P.clear(); variants.robot(kind, asm2.T(0, variants.ground(0.0), 0), {'placer': 60.0, 'lifter': 70.0}.get(kind, 20.0), 0.0, tag='rb'); S['rb_' + kind] = dump(asm2.P)
    pickle.dump(S, open(OUT % k, 'wb')); print(k, {a: len(b) for a, b in S.items()})
def load():
    S = {}
    for k in ('line', 'works', 'press', 'layer', 'robots'): S.update(pickle.load(open(OUT % k, 'rb')))
    return S
if __name__ == '__main__':
    if len(sys.argv) > 1: main(sys.argv[1])
    else:
        for k in ('line', 'works', 'press', 'layer', 'robots'): subprocess.run([sys.executable, __file__, k], check=True)
