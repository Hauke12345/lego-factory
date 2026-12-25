"""Can the locos pull their trains the way the timeline wants? For every train of the line: estimated mass, speed and acceleration taken from the model itself over one cycle,
force at the loco's coupling against what its tyres and the coupling magnets can take.   usage: python3 sim/trains.py [cfg]
Assumed: mass = bounding box x 0.65 filled x 1.05 g/cm3 (a 1x16 Technic brick weighs 7.7 g, a 6x16 plate 13 g: within 10 %), hub with batteries 215 g, rolling resistance 3 % of the weight,
tyres on ABS rails 0.45, coupling magnets 2 N."""
import sys, collections, numpy as np
sys.path.insert(0, '/home/claude/scripts')
import line3, ldr
W = {}
def mass(pt):
    if pt not in W:
        if pt == '26910': W[pt] = 215.0
        elif pt == '26913': W[pt] = 35.0
        else:
            V = ldr.part(pt)['tris'].reshape(-1, 3); d = V.max(0) - V.min(0); W[pt] = float(np.prod(d))*6.4e-5*1.05*(0.45 if min(d[1:]) <= 12.5 and d[0] > 30 else 0.65)
    return W[pt]
TR = {'supply train (unit line)': (r'swagA|splungA|spartA', 'slocoA'), 'build wagon': (r'bwagA|hplungA|bunitA|partA', 'blocoA'), 'parts train (kit press)': (r'qwagA|qpartA', 'qlocoA'), 'pin wagon': (r'pwA(wag|plg|part)', 'pwlocoA'),
      'tool parts': (r'E\d', 'Eloco'), 'kit wagon': (r'ksledA|forkA', 'klocoA'), 'track wagon': (r'sledA|unitA', 'tlocoA'), 'tool wagon': (r'usled|uplung|utool', 'uloco'), 'arm parts': (r'G\d', 'Gloco')}
import re
cfg = sys.argv[1] if len(sys.argv) > 1 else 'builder'; dt = 0.1; X = collections.defaultdict(list); M = {}; ML = {}
for i in range(int(line3.TOT/dt) + 1):
    P = line3.build(line3.cycle((i*dt/line3.TOT) % 1.0, cfg))
    for n, (rx, lo) in TR.items():
        L = [p for p in P if p['body'] == lo]
        if not L: continue
        h = next(p for p in L if p['part'] == '26910'); X[n].append(h['M'][[0, 2], 3])
        if n not in M or i % 50 == 0: M[n] = max(M.get(n, 0), sum(mass(p['part']) for p in P if re.match(rx, p['body']) and p['body'] != lo)); ML[n] = sum(mass(p['part']) for p in L)
for n, x in X.items():
    x = np.array(x); v = np.linalg.norm(np.diff(x, axis=0), axis=1)/dt*4e-4; v[v > 3] = 0; s = np.convolve(v, np.ones(3)/3, 'valid'); a = np.abs(np.diff(s)/dt).max()       # speed along the track, m/s
    k = 2 if n == 'arm parts' else 1; m, ml = M[n]/1000, k*ML[n]/1000; pull = m/k*(a + 0.03*9.81); grip = 0.45*ml*9.81; need = (m + ml)*(a + 0.03*9.81)          # arm parts: a loco at each end
    print(f'{n:26s} {1000*m:5.0f} g behind a loco of {1000*ml:4.0f} g   top speed {v.max():.2f} m/s, acceleration {a:.2f} m/s2   coupling {pull:.2f} N of 2   tyres {need:.2f} N of {grip:.2f}   {"" if pull < 2 and need < grip else "<-- TOO MUCH"}')
