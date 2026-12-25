"""Do the two lips of the wagon bench (src/layer_wagon.py) hold the wagon while the bricklayer presses parts on and pulls its foot off again?
The wagon under construction is a rigid body on the smooth rail (contact only upwards, at the edges of the plate 4x6 and where the rail ends), the lips only push down,
on the plate's outer studs. For every pick / press point of the program: smallest load on the worst lip stud row that keeps the wagon still (linear program).
Loads: press 5 N (weight limited: 6.5), foot coming off one stud 1 .. 3 N. usage: python3 sim/bench_forces.py"""
import sys, numpy as np
sys.path.insert(0, '/home/claude/scripts')
from scipy.optimize import linprog
import layer, layer_wagon as lw
lw.setup(); S = layer._S['steps']; Z0 = lw.Z0
UPW = [(x, z) for x in (-60, 60) for z in (-20, 20)]                          # rail under the plate (x +-60, rail z +-20): pushes up
LIP = [(x, z) for x in (-30, -10, 10, 30) for z in (-30, 30)]                 # lips over the outer studs: push down
W = lambda n: 0.10 + 0.045*n                                                   # N, weight of what lies there already (about 4.5 g a part)
def need(x, z, F, w):
    """F > 0: pressed down at (x, z); F < 0: pulled up. Returns the smallest possible largest force on one of the 8 lip studs, None if it tips anyway"""
    n, m = len(UPW), len(LIP); c = np.r_[np.zeros(n + m), 1.0]                  # minimise t, lip_i <= t
    A = np.zeros((3, n + m + 1)); b = np.zeros(3)
    for i, (px, pz) in enumerate(UPW): A[:, i] = (1, px, pz)
    for i, (px, pz) in enumerate(LIP): A[:, n + i] = (-1, -px, -pz)
    b[:] = (F + w, F*x, F*z)
    G = np.zeros((m, n + m + 1)); G[:, n:n + m] = np.eye(m); G[:, -1] = -1
    r = linprog(c, A_ub=G, b_ub=np.zeros(m), A_eq=A, b_eq=b, bounds=[(0, None)]*(n + m + 1)); return r.x[-1] if r.success else None
if __name__ == '__main__':
    P5, worst = 5.0, dict(press=(0, ''), pull=(0, ''))
    for k, st in enumerate(S):
        w = W(k); nm = st['p']['name']
        for x, z in st['press']:
            q = need(x, z - Z0, P5, w); worst['press'] = max(worst['press'], (9 if q is None else q, f'{nm} at {x:.0f} {z - Z0:.0f}'))
        q = need(st['grip'][0], st['grip'][1] - Z0, -3.0, w); worst['pull'] = max(worst['pull'], (9 if q is None else q, nm))
        print(f"{nm:20s} press points {len(st['press']):2d}  worst lip stud when pressed {max([need(x, z - Z0, P5, w) or 0 for x, z in st['press']] or [0]):.2f} N, foot off (3 N) {q:.2f} N")
    print('worst:', worst)
    f = max(worst['press'][0], worst['pull'][0])*4                              # one lip: the plate's 4 studs push at z 30; the lip turns about its column's edge at z 40 and hangs on 4 studs at z 50 and 4 at z 70
    print(f"one lip carries up to {f:.1f} N at z 30, that is {f*10/(4*(10 + 30**2/10))*1:.2f} N on each stud of its inner row and {f*10/(4*(10 + 30**2/10))*3:.2f} N on the outer row; a stud holds 1 .. 3 N")
