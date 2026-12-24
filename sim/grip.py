"""Who holds a part, who lets go, and is anything lifted that should stay? Companion of forces.py (pressing); this one is about pulling apart.
  1 robot arms   : force at the tool against what it would take to pull a clutch grip off its studs -> pegs and forks instead of studs
  2 parts trains : weight of the wagons against studs in their nests -> parts stand free between fences
  3 kit press    : the ram's grip against the weight of the hanging kit, the joints inside the kit and the stripper posts that push it off
Assumed: 1 .. 3 N to pull one stud (0.98 N in StableLego's model), motors as in forces.py. usage: python3 grip.py"""
import sys, os, collections, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..', 'src'))
import asm2, lcheck, arms, kitst, variants, periph, ldr
from asm2 import P, T
exec(open(os.path.join(HERE, 'balance.py')).read().split('for kind, load, rng')[0].split('import ldr, asm2')[1].split('\n', 2)[2])       # W, mass()
g = 9.81e-3; STUD = (1.0, 3.0)
def cg(ps):
    m = c = 0
    for p in ps:
        if p['part'].startswith('~') or not len(ldr.part(p['part'])['tris']): continue
        q = mass(p['part']); m += q[0]; c = c + q[0]*(p['M'] @ np.r_[q[1], 1])[:3]
    return m, c/m
print('1 robot arms (Boost motor: 4.1 N cm in use, 9.5 N cm stalled)')
for kind, end, load in (('placer', 'place', '3703'), ('lifter', 'fork', None)):
    P.clear(); arms.arm(lambda n, p, c, M: asm2.add(n, p, c, M, 'arm'), end, 90.0); m, c = cg(P); piv = arms.ZP
    fixed = [p for p in P if p['name'] in ('t_base', 't_ax', 't_bpin-20', 't_bpin20')]; mv = [p for p in P if p not in fixed]
    link = [p for p in mv if p['name'] in ('t_link', 't_fol', 't_crank')]; tool = [p for p in mv if p not in link]
    own = sum(cg([p])[0]*g*(piv - cg([p])[1][2])*.4e-3 for p in link) + cg(tool)[0]*g*arms.L*.4e-3                                    # level links: the tool's weight acts at the wrist
    ld = (mass(load)[0] if load else 11.0)*g; tq = own + ld*arms.L*.4e-3; free = (0.095 - tq)/(arms.L*.4e-3)
    P.clear(); variants.robot(kind, np.eye(4), 90.0); M_, C_ = cg(P); reach = 80 - arms.wrist(90)[1] + 30
    lift = M_*g*(80 - C_[2])/reach
    print(f'  {kind}: needs {tq*100:.1f} N cm to hold itself and {ld*1000/9.81:.0f} g; {free:.1f} N left at stall; pushing down harder than {lift:.1f} N would lift the robot ({M_:.0f} g) off its front')
print(f'  a clutch grip on 4 studs takes {4*STUD[0]:.0f} .. {4*STUD[1]:.0f} N to let go, seating 8 studs {8*STUD[0]:.0f} .. {8*STUD[1]:.0f} N: impossible. Pegs in holes and forks: only the weight of the part.')
print('2 parts trains')
for kind in ('motor', 'sensor'):
    for i in range(3):
        P.clear(); kitst.wagon('A', kind, i, 0.0, set(), True); m = cg(P)[0] + 4*3.0                                                     # + two bogies' wheels
        print(f'  {kind} wagon {i}: {m*g:.1f} N empty; two studs in a nest would pull {2*STUD[0]:.0f} .. {2*STUD[1]:.0f} N: it would leave the rails')
print('3 kit press')
for kind in ('motor', 'sensor'):
    P.clear(); st = dict(kind=kind, train=0, r=0.0, held=kitst.STAGES[kind], nests=set(), theta=kitst.TH_REST, gap=0.0); kitst.build_canon('A', st)
    kit = [p for p in P if p['body'] == 'qkitA']; ram = [p for p in P if p['body'] == 'qramA']; post = [p for p in P if '_sp' in p['name']]
    stage = {p['name']: p['name'].split('k_', 1)[1].split('_')[0] for p in kit}
    r = lcheck.run(kit + ram, verbose=False); rn = {p['name'] for p in ram}; J = collections.Counter(); pts = []
    for a, b, k, pt, u in r['joints']:
        if k != 'stud': continue
        if a in stage and b in rn: pts.append(pt)
        elif a in stage and b in stage: J[tuple(sorted((stage[a].rstrip('0123456789'), stage[b].rstrip('0123456789'))))] += 1
    m, c = cg(kit); n = len(pts); pts = np.array(pts)
    print(f'  {kind} kit {m*g:.2f} N hangs on {n} studs ({n*STUD[0]:.0f} .. {n*STUD[1]:.0f} N); joints in the kit:', ', '.join(f'{a}-{b} {q}' for (a, b), q in J.items()))
    ends = []
    for q in {p['name'].split('_sp')[1].split('_')[0] for p in post if not p['name'].endswith(('p', 'j'))}:
        e = max((p for p in post if f'_sp{q}_' in p['name']), key=lambda p: p['M'][1, 3]); ends.append((e['M'][0, 3], e['M'][2, 3]))
    from scipy.spatial import ConvexHull, Delaunay
    q = pts[:, [0, 2]].mean(0); ins = Delaunay(np.array(ends)).find_simplex(q) >= 0
    print(f'    pull of the ram at x {q[0]:.0f}, z {q[1]:.0f}; stripper posts at {sorted((round(a), round(b)) for a, b in ends)}: ' + ('between the posts, the kit stays level' if ins else 'OUTSIDE the posts, the kit would tilt'))
