"""Clash / fit check of one box of the full line: python3 sweep_box.py CFG x0 x1 z0 z1 t [t ...]   (plan coordinates in LDU, t in s of the line's cycle)"""
import sys; sys.path.insert(0, '/home/claude/scripts')
import line3, lcheck, time, numpy as np
cfg = sys.argv[1]; x0, x1, z0, z1 = map(float, sys.argv[2:6])
for t in map(float, sys.argv[6:]):
    t0 = time.time(); P = line3.build(line3.cycle(t/line3.TOT, cfg)); bodies = {}
    Q = [p for p in P if x0 < p['M'][0, 3] < x1 and z0 < p['M'][2, 3] < z1 and p['part'] not in ('53401', '53400')]
    r = lcheck.run(Q, verbose=False)
    print(f"{cfg} t {t}: n {len(Q)} CLASH {len(r['clashes'])} BAD {len(r['bad_fits'])} ({time.time() - t0:.0f} s)", flush=True)
    un = [u for u in r['unconnected'] if not any(k in u for k in ('frame falls', 'ug (238', '53', 'link', 'swag', 'splung', 'spart', 'part'))]
    for m in un[:6]: print('    U', m[:120])
    for m in r['clashes'][:10] + r['bad_fits'][:6]: print('   ', str(m)[:160], flush=True)
