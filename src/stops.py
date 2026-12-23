"""Back stops: whatever a pusher presses on has to be held from the other side. A wagon weighs 2-3 N and the standing robot about 5 N, so a
push of only 1-2 N at working height would tip them over (sim/forces.py). Each stop is a buttressed brick tower with a smooth tiled face
that stands 2 LDU behind the passing wagon, plungers or robot.

  press_stop : behind the tool wagon at the tool / arm press; takes the tails of the wagon's rods, and (tools) the top of its bearing beam
  robot_stop : on the far side of the robot at the tool station, at the height of the motor output
  pin_stop   : behind the parts train at the pin press
The unit line's stop is a long wall: tline.guide_wall.

Local frame of a tower: a = along the lane, o = away from the lane (0 = front of the wall), y down, ground at 0."""
import numpy as np
from asm2 import T, R, col3, add, P, LBG, DBG, RED, YEL, ORG
Q = R('y', 90)
UPT = col3((1, 0, 0), (0, 0, 1), (0, -1, 0))                        # tile / bracket face upright, looking towards -o
BR = {8: '3007', 6: '2456', 4: '3001', 3: '3002', 2: '3003'}         # bricks two wide, by length in studs
def frame(a0, o0, ea, eo):
    """local (a, y, o) -> world; ea, eo: world directions (x, z) of a and o. Right-handed only: (ea x eo) must match x, z."""
    M = np.eye(4); M[:3, 0] = (ea[0], 0, ea[1]); M[:3, 2] = (eo[0], 0, eo[1]); M[:3, 3] = (a0[0], 0, a0[1]); M[:3, 3] += o0*M[:3, 2]
    assert np.linalg.det(M[:3, :3]) > 0; return M
def fill(L, first):
    out = []; n = first if first <= L else L
    while L > 0:
        n = max(k for k in BR if k <= min(n, L) and L - k != 1); out.append(n); L -= n; n = 8
    return out
class Tower:
    def __init__(s, name, G): s.n, s.G = name, G
    def a(s, n, part, col, M): add(f'{s.n}_{n}', part, col, s.G @ M, 'frame')
    def body(s, length, fins, depth, walls, courses):
        """courses of bricks: fins (two studs wide, depth(k) studs deep) and, in the courses listed in walls, a wall two studs deep."""
        edges = [0.0] + [e for f in fins for e in (f - 20, f + 20)] + [length]
        for k in range(courses):
            y = -24.0*(k + 1); col = DBG if k % 2 else LBG; w = k in walls; odd = k % 2 == 1; D = depth(k)
            for i, f in enumerate(fins):
                o = 40.0 if w and odd else 0.0; L = D - int(o/20)
                for j, n in enumerate(fill(L, 4 if odd else 8)): s.a(f'f{i}_{k}_{j}', BR[n], col, T(f, y, o + 10*n) @ Q); o += 20*n
            if w and odd: s.row(f'w{k}', length, y, col, BR, 20.0)
            elif w:
                for j in range(0, len(edges), 2):
                    L = edges[j + 1] - edges[j]; o = edges[j]
                    if L > 0:
                        for m, n in enumerate(fill(int(L/20), 8)): s.a(f'w{k}_{j}_{m}', BR[n], col, T(o + 10*n, y, 20)); o += 20*n
    def row(s, n, length, y, col, parts, o, first=8):
        x = 0.0
        L = int(length/20); m = first
        while L > 0:
            m = max(k for k in parts if k <= min(m, L)); s.a(f'{n}_{x:.0f}', parts[m], col, T(x + 10*m, y, o)); x += 20*m; L -= m; m = 8
P2 = {8: '3034', 6: '3795', 4: '3020', 2: '3022'}; P1 = {8: '3460', 6: '3666', 4: '3710', 2: '3023', 1: '3024'}; B1 = {8: '3008', 6: '3009', 4: '3010', 2: '3004', 1: '3005'}

XR0, LR = -5000.0, 480.0                                             # rail of the press stop: x -5000 .. -4520
def press_stop(tool):
    """rail face at z 598: the wagon's rods stick out to 596 while they are pulled back."""
    t = Tower('stE', frame((XR0, 610.0), 0.0, (1, 0), (0, 1)))
    t.body(LR, (80.0, 240.0, 400.0), lambda k: max(6, 2*int(round((20 - 14*k/23)/2))), {0, 1, 8, 9, 16, 17, 20, 21, 22, 23}, 24)
    t.row('p0', LR, -584, DBG, P2, 20.0, 4)
    for n, y in (('l', -592), ('u', -632)):
        for x in range(40, int(LR), 80): t.a(f'br{n}{x}', '2436b', LBG, T(x, y, 10))
        for x in range(80, int(LR), 80): t.a(f'bf{n}{x}', '3023', LBG, T(x, y, 10))
        for x in (10, LR - 10): t.a(f'be{n}{x:.0f}', '3024', LBG, T(x, y, 10))
        t.row(f'bb{n}', LR, y, LBG, P1, 30.0, 4)
    t.row('m', LR, -616, DBG, BR, 20.0); t.row('mp', LR, -624, DBG, P2, 20.0, 4); t.row('cap', LR, -656, LBG, BR, 20.0, 4)
    for x in range(40, int(LR), 80):
        t.a(f'tl{x}', '2431', YEL, T(x, -582, -12) @ UPT); t.a(f'tu{x}', '87079', YEL, T(x, -612, -12) @ UPT)
    if tool:                                                          # arm over the rods to the wagon's upright bearing beam (its back at z 420)
        x = 180.0
        t.a('ar0', '30414', DBG, T(x, -680, -170)); t.a('ar1', '3007', RED, T(x, -680, -80) @ Q); t.a('ar2', '3003', RED, T(x, -680, 20)); t.a('arp', '2445', DBG, T(x, -688, -60) @ Q)
        t.a('art', '2431', YEL, T(x, -670, -188) @ UPT)

XB = -3140.0                                                          # robot stop: x -3140 .. -3300
def robot_stop():
    """face at z -122 behind the sensor kit (its outermost studs run at -120), y -536 .. -516; the motor output is pushed at -522."""
    t = Tower('stR', frame((XB, -170.0), 0.0, (-1, 0), (0, -1)))
    t.body(160.0, (20.0, 140.0), lambda k: max(8, 2*int(round((18 - 10*k/20)/2))), {0, 1, 8, 9, 14, 15, 18, 19, 20}, 21)
    t.a('p0', '3035', DBG, T(80, -512, 0)); t.a('p0x', '3020', DBG, T(200, -512, -20)); t.a('p1', '3034', DBG, T(160, -544, -20)); t.a('p1b', '3020', DBG, T(40, -544, -20)); t.a('p1c', '3034', DBG, T(80, -544, 20))
    for x in (40, 120, 200): t.a(f's{x}', '30414', DBG, T(x, -536, -30)); t.a(f't{x}', '2431', YEL, T(x, -526, -48) @ UPT)      # the tray's edge and the cable clamps end up at x -3300 .. -3343
    t.row('r0', 240.0, -536, LBG, B1, -10.0); t.row('r1', 160.0, -536, LBG, BR, 20.0, 4)
    # low rail: the push is 40-70 beside that contact and would turn the robot; the near track leans here (its links at z -162, face -166)
    for k in range(2, 7): t.a(f'lo{k}', '3001', DBG if k % 2 else LBG, T(80, -24*(k + 1), 40))
    t.a('lo7', '30414', DBG, T(80, -192, 30)); t.a('lo7b', '3010', DBG, T(80, -192, 50))
    for k in range(2): t.a(f'lop{k}', '3710', LBG, T(80, -182, 12 - 8*k) @ UPT)
    t.a('lot', '2431', YEL, T(80, -182, -4) @ UPT)

def pin_stop(G, name):
    """G: tower frame -> world. Face 4 behind the edge of the resting brick wagon, y -120 .. -100."""
    t = Tower(name, G)
    for i in range(3): t.a(f'b0_{i}', '3007', DBG, T(80, -24, 20 + 40*i)); t.a(f'b2_{i}', '3007', DBG, T(80, -72, 20 + 40*i))
    for i in range(4): t.a(f'b1_{i}', '2456', LBG, T(20 + 40*i, -48, 60) @ Q); t.a(f'p1_{i}', '3795', LBG, T(20 + 40*i, -88, 60) @ Q)
    for i in range(3): t.a(f'p0_{i}', '3034', DBG, T(80, -80, 20 + 40*i)); t.a(f'p2_{i}', '3034', DBG, T(80, -96, 20 + 40*i))
    for x in (40, 120):
        t.a(f's{x}', '30414', DBG, T(x, -120, 10)); t.a(f't{x}', '2431', YEL, T(x, -110, -16) @ UPT)
    t.a('sp', '3460', LBG, T(80, -110, -8) @ UPT); t.a('r', '3008', LBG, T(80, -120, 30)); t.a('r2', '3007', LBG, T(80, -120, 60))

def reserve(taken, x0, x1, z0, z1):
    """keep the track tiles (rails.tiles, 80 x 40 cells) out of a tower's footprint."""
    for i in range(int(np.floor((x0 - 40)/80)), int(np.ceil((x1 + 40)/80)) + 1):
        for j in range(int(np.floor((z0 - 20)/40)) - 1, int(np.ceil((z1 + 20)/40)) + 2):
            x, z = 80.0*i, 40.0*j - 10
            if x + 40 > x0 and x - 40 < x1 and z + 20 > z0 and z - 20 < z1: taken.add((x, z))
ROBOT_FOOT = (XB - 160.0, XB, -530.0, -170.0)      # (the arm press siding turns off in front of it: armst._path)
