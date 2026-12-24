"""Are the presses strong enough, and does anything tip over? Compares, for every pushing station,
  need   : force to push the joints together (range, because LEGO publishes none: see JOINT)
  crank  : force of the pusher's crank where the parts first touch and shortly before the end (motor data below), direct drive and 5:1
  tip    : side force that tips the pushed wagon / the standing robot over if nothing holds it from behind
  stop   : side force that the brick towers behind (stops.py, tline.guide_wall) and the pusher's own foundation can take before a course
           peels off, with 1 N per stud
Motor: Move Hub internal motor, stall 15.8 N cm at 9 V, 4.08 N cm at 264 rpm (philohome.com/motors/motorcomp.htm).
Stud: 0.98 N (value used by StableLego and arXiv 2608.09597). Pins and axles: my assumption, a range; only a real press test can settle it.
usage: python3 forces.py   -> table, and forces.json for the film/notes"""
import sys, os, json, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
import asm2, cell, stops, tline, shoulder, ldr
from asm2 import P
JOINT = dict(pin=(3.0, 8.0), frictionpin=(8.0, 25.0), axle=(2.0, 6.0), slide=(0.3, 1.0), stud=(1.0, 3.0), band=(2.0, 5.0))      # band: rubber band that brings the tool back (dock.band_force, stretched), also an assumption
STALL, HALF, EFF, G = 0.158, 0.079, 0.85, 9.81
def lever(rc, left, LK=cell.LK):
    """m of crank lever when the pusher still has `left` LDU to go"""
    th = np.linspace(0, np.pi, 20001); z = rc*(1 - np.cos(th)) + LK - np.sqrt(LK**2 - (rc*np.sin(th))**2)
    d = np.abs(np.gradient(z, th)); i = np.argmin(np.abs(z - left)); return d[i]*0.4e-3
def crank(rc, left, gear, sides): return HALF*gear*(EFF if gear > 1 else 1)*sides/lever(rc, left), STALL*gear*(EFF if gear > 1 else 1)*sides/lever(rc, left)
# station: (crank radius, joints made in one push, depth of the joint in LDU, working height above ground LDU, what is pushed on: weight N, half base mm)
ST = {'unit line, beam on 2 pins': (60, dict(pin=2, band=1), 20, 250, 0.95, 24), 'unit line, sprockets': (60, dict(axle=1, slide=2, band=1), 20, 250, 0.95, 24),
      'pin press, 3 pins into the brick': (60, dict(pin=3), 20, 114, 0.65, 24), 'tool press, cross axle': (60, dict(axle=1), 20, 682, 1.1, 24),
      'arm press, beam on 2 pins': (60, dict(pin=2), 20, 602, 1.4, 24), 'tool station, axle + 2 pins into the motor': (40, dict(axle=1, pin=2), 20, 522, 3.2, 45),
      'port station, kit with 3 pins on the hub (both sides at once)': (60, dict(pin=3), 20, 372, None, None),
      'final line, track unit (both sides at once)': (40, dict(pin=1, axle=1), 20, 250, None, None)}
_bb = {}
def bbox(p):
    if p['part'] not in _bb: v = ldr.part(p['part'])['tris'].reshape(-1, 3); _bb[p['part']] = np.array([[a, b, c] for a in (v[:, 0].min(), v[:, 0].max()) for b in (0.0, v[:, 1].max()) for c in (v[:, 2].min(), v[:, 2].max())])
    w = _bb[p['part']] @ p['M'][:3, :3].T + p['M'][:3, 3]; return w.min(0), w.max(0)
def tower(parts, out, H, share=1.0, s=1.0):
    """largest side force at height H (towards unit vector out, plan) before a course peels off its lower neighbour; s N per stud"""
    lev = {}
    for p in parts:
        if p['part'] == '2436b': continue
        a, b = bbox(p)
        if b[1] - a[1] < 30: lev.setdefault(int(round(-b[1])), set()).update((x, z) for x in np.arange(a[0] + 10, b[0], 20).round() for z in np.arange(a[2] + 10, b[2], 20).round())
    best = (1e9, 0)
    for h, c in lev.items():
        if h >= H - 20 or not c: continue
        d = np.array(sorted(c)) @ np.array(out); d = (d.max() + 10 - d)*0.4e-3; F = s*d.sum()/((H - h)*0.4e-3)
        if h < 0.7*H or len(c) > 7: best = min(best, (F, h))
    return best[0]*share, best[1]
if __name__ == '__main__':
    out = {}; print(f"{'station':62s} {'need N':>10s} | direct drive, one side  | 5:1, both sides (half load / stall, at the start and 4 LDU before the end) | tips at")
    for n, (rc, j, dep, h, W, hb) in ST.items():
        lo, hi = (sum(k*JOINT[a][i] for a, k in j.items()) for i in (0, 1)); a1, a2 = crank(rc, dep, 1, 1); b1, b2 = crank(rc, dep, asm2.GEAR, 2); c1, c2 = crank(rc, 4, asm2.GEAR, 2)
        tip = W*hb/(h*0.4) if W else None; ok = 'ok' if b2 > 2*hi else 'ok (>1x)' if b2 > hi else 'WEAK'
        print(f"{n:62s} {lo:4.0f}-{hi:3.0f}   | {a1:4.0f} / {a2:3.0f}              | {b1:4.0f} / {b2:4.0f}   {c1:4.0f} / {c2:4.0f}   {ok:9s} | {'balanced' if tip is None else f'{tip:.1f} N'}")
        out[n] = dict(need=[lo, hi], direct=[a1, a2], geared=[b1, b2], geared_end=[c1, c2], tips=tip)
    print()
    def grp(f, keep=lambda n: True): P.clear(); f(); return [dict(p) for p in P if keep(p['name'])]
    bays = grp(lambda: tline.guide_wall('A'), lambda n: any(n.startswith(f'Agw_{q}{i}_') for q in ('b', 'w', 'p0_', 'p1_', 'p2_', 'r', 's') for i in (7, 8, 9)))
    pr = grp(lambda: stops.press_stop(False)); rb = grp(stops.robot_stop)
    fd = lambda n: any(q in n for q in ('_pf', '_cf', 'fcol', 'bcol', '_jump')); up = lambda n: '_pfc' in n or '_pf_' in n      # above the ties only the bearing walls take the push
    low = grp(lambda: asm2.pusher('A', 3.0, XM=0, ZM=0, tag='X', rc=60), fd)
    high = grp(lambda: shoulder.pusher(3.0, 0, ZM=0), fd)
    for nm, q, d, H, need in (('guide wall of the unit line (3 of its bays)', bays, (-1, 0), 222, 16), ('stop behind the tool / arm press', pr, (0, 1), 602, 16), ('stop behind the robot', rb, (0, -1), 526, 22),
                              ('pusher foundation, low', low, (0, 1), 222, 24), ('pusher foundation, raised', high, (0, 1), 558, 22)):
        F, h = tower(q, d, H)
        if 'pusher' in nm: base = H - 222; F, h = min(tower([p for p in q if -bbox(p)[1][1] < base + 150], d, H), tower([p for p in q if up(p['name']) and -bbox(p)[1][1] >= base + 150], d, H))
        print(f'{nm:50s} holds {F:5.0f} N at 1 N per stud (weakest joint {h} LDU above ground); largest need {need} N'); out[nm] = dict(holds=F, need=need)
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'forces.json'), 'w'), indent=1)
