"""Tool station: the standing robot (already on its own tracks) gets its tool pushed onto the shoulder motor's output from the side.

After the stand-up flap the robot drives on along the exit rails and stops by its own motor encoders with the motor output in front
of the station. A train on lane UA brings the tool (tools.py: hook for the tug, stud gripper for the builder) hanging with its arm
upright on two plungers: the 16L axles go through two round holes of the arm, half bushes behind the arm push it. The cross axle passes
over the robot's head. A crank pusher on a tall pedestal presses the plungers 36 LDU: the tool's axle goes 20 deep into the motor's
cross hole; the plungers slide out of the round holes again and the train leaves.
The plunger bearings are 9L beams pinned to the carrier walls: brick heights alone (8 LDU steps) miss the arm's holes by 3.4 LDU, a beam
pinned 20 LDU lower lands 0.6 off.

World: LDraw LDU, -y up. Robot faces -x, its left side (and the station) towards +z.
"""
import numpy as np
import asm2, rails, mods, lcheck, worker2
from asm2 import T, R, col3, add, P, LBG, DBG, BLK, WHT, RED, YEL, BLU, ORG

RAIL = -120.0
TR = 36.0                                # stroke: 18 into the output, the rest to clear the motor on arrival
LZ = 360.0                               # lane UA
ZW = (LZ - 50, LZ + 10)                  # inner / outer wall centres (z)
ZB = (LZ - 30, LZ + 30)                  # bearing beams on the walls' outer faces
ZEND = 560.0                             # outer rod ends at full stroke
HR = (-582.0, -622.0)                    # plunger heights (arm holes 60 and 100 above the output axis)
DY_PUSH = 336.0                          # crank pusher raised fourteen bricks
XM_OFF = -60.0
ZM = ZEND + 190.0
lcheck.RESTING.update({'usled': 'rolls on the rails', 'utool': 'hangs on the plunger tips', 'uplung': 'slides in the bearing beams', 'upusherA': 'slides on the ledge'})
rails.LANE_DEF['UA'] = (LZ, -1.0); rails.NLANE['UA'] = 8      # runs on to the tool press (toolst.py)

# ---------------------------------------------------------------- robot height on the rails (rests on its lowest link edge)
_C = np.array([[x, -8, z, 1] for x in (-26, 26) for z in (-1, 11)], float).T
def lowest(phase):
    Q = []; worker2.build(M0=np.eye(4), tag='t', body='t', P=Q, modules={'trackL'}, track_phase=phase)
    return max((q['M'] @ _C)[1].max() for q in Q if q['part'] == '3873')
def robot_M(rx, phase):
    """robot frame -> world for the robot standing on the exit rails at x = rx."""
    return T(rx, RAIL - lowest(phase), 0) @ R('y', 90)

# ---------------------------------------------------------------- carrier (built at lane-straight x = sx = the arm's x)
def carrier(sx, e, body='usled', pb='uplung'):
    a = lambda n, p, c, M, b=body: add(f'uc_{n}', p, c, M, b)
    a('base', '3027', LBG, T(sx, -92, LZ))
    y = -92.0; hb = (-482.0, -562.0)                                                         # (the hole between, -522, lets the tool's axle end in)
    for k, (part, h) in enumerate([('3010', 24)]*8 + [('B', 8)]*2 + [('3010', 24)]*7 + ([('3701', 24)] + [('3710', 8)]*2)*2 + [('3701', 24)]):
        y -= h
        if part == 'B': a(f'br{k}', '3031', DBG, T(sx, y, LZ - 20))                                # 4x4 plate ties both walls
        else:
            for z in ZW: a(f'w{k}_{z:.0f}', part, (YEL if part == '3701' else (DBG if k % 2 else LBG)), T(sx, y, z))
    for z in ZB:
        a(f'bb{z:.0f}', *(('41239', RED, T(sx, -602, z) @ BEAMV) if z < LZ else ('40490', RED, T(sx, -562, z) @ BEAMV)))   # 13L / 9L upright, top hole -482
        for h in hb: a(f'bbp{z:.0f}_{h:.0f}', '2780', BLK, T(sx, h, z - 10) @ R('y', 90))
    # backstop for the tool press: an L-beam reaches out to a pin behind the arm's far hole, where the cross axle is pushed in
    a('bs', '32526', RED, T(sx, -682, 310) @ col3((0, 1, 0), (0, 0, 1), (1, 0, 0)) @ T(0, 0, -80))
    for x, h in ((0, -662), (0, -642), (-80, -682)): a(f'bsp{x}_{h}', '2780', BLK, T(sx + x, h, 320) @ R('y', 90))
    f = lambda n, p, c, M: a(n, p, c, M, pb)
    for i, h in enumerate(HR):
        f(f'rod{i}', '50451', BLK, T(sx, h, ZEND - 160 + e) @ R('y', 90))                           # tips flush with the arm's inner face; pulled back they leave the arm free to swing
        f(f'pad{i}', '32123a', RED, T(sx, h, 265 + e))
        for z in (520, 550): f(f'rb{i}_{z}', '32123a', YEL, T(sx, h, z + e))
    f('yoke', '32316', RED, T(sx, (HR[0] + HR[1])/2, 535 + e) @ BEAMV)
BEAMV = col3((1, 0, 0), (0, 0, 1), (0, -1, 0))                                                      # liftarm upright, holes along z

def tool(Mr, e, kind, body='utool', a=0.0, only=None):
    import tools, arms
    f = lambda n, p, c, M: add(f'ut_{n}', p, c, Mr @ T(-e, 0, 0) @ M, body) if only is None or n in only else None
    if kind in arms.HOME: arms.arm(f, kind, a or arms.FIT)
    else: tools.tool(f, kind, a)

# ---------------------------------------------------------------- raised crank pusher
def pusher(theta, XM, ZM=ZM, side='A', tag='U', rc=40, risers=2):
    n0 = len(P); asm2.pusher(side, theta, XM=XM, ZM=ZM, tag=tag, rc=rc)
    new = P[n0:]
    rs = next(p for p in new if p['name'].endswith('pb_riser')); [add(rs['name'] + str(k + 2), rs['part'], rs['col'], T(0, -24*(k + 1), 0) @ rs['M'], rs['body']) for k in range(risers)]; new = P[n0:]
    base = [p for p in new if p['body'] == 'frame' and abs(p['M'][1, 3] + 24) < 0.5 and p['part'] in ('2465', '3010')]
    for p in new: p['M'] = T(0, -DY_PUSH, 0) @ p['M']
    BY = {320: '2465', 160: '3008', 120: '3009', 80: '3010', 40: '3004'}
    for p in base:                                                    # pedestal: fourteen more courses underneath
        for k in range(int(DY_PUSH//24)):
            M, c = T(0, DY_PUSH - 24*k, 0) @ p['M'], DBG if k % 2 else LBG; nm = p['name'] + f'_ped{k}'
            if p['part'] != '2465': add(nm, p['part'], c, M, 'frame'); continue
            hub = '_pfw' in p['name']; z0, ext = (0, EXT[k]) if hub else (120, EXT[k] and EXT[k] - 40)          # a push of 20 N up there wants to tip the tower over backwards: the walls reach further back lower down
            if k % 4 == 2: seq = [(z0, 160)] + ([(160, 120)] if hub else []) + [(320, 120 if not hub else 0)]       # every fourth course ties the two walls together
            elif k % 2 and ext >= 80: seq = [(z0, 80), (z0 + 80, 320)]
            else: seq = [(z0, 320)]
            end = 320 if hub else 440; done = seq[-1][0] + seq[-1][1] if seq[-1][1] else 320
            seq.append((done, end + ext - done))
            for a_, L in seq:                                          # brick local x runs along the pusher's -z; the brick's own centre: z 160 (hub wall), 280 (bearing wall)
                if L: add(nm + f'_{a_}', BY[int(L)], c, M @ T((160 if hub else 280) - a_ - L/2, 0, 0), 'frame')
            if k % 4 == 2 and hub: sx = 1 if p['name'].endswith('_50') else -1; add(nm + 't', '3002', c, M @ T(-140, 0, 20*sx) @ R('y', 90), 'frame')
EXT = (160, 160, 160, 160, 160, 120, 120, 120, 80, 80, 80, 80, 40, 0)

def e_of(theta):
    return float(np.clip(asm2.face_z(theta, ZM) - ZEND, 0, TR))

# ---------------------------------------------------------------- layout: exit rails extended, lane UA, baseplates
D_STOP = 1309.5                                  # drive distance from the flap (track phase with the lowest link edge flat)
RX = -1892.0 - D_STOP                            # robot x at the station (line2: x = -1892 - drive)
SXT = RX - 64.0                                  # wagon stop: the motor output's x
XM = round((SXT)/20)*20
def rails_ext():
    """exit rails continued from x = -2480 to -3440 (same 2-wide walls as line1's)."""
    for s in (1, -1):
        z = 130*s
        for k in range(4):
            xs = [(-2560 - 160*i, '3007') for i in range(6)] if k % 2 == 0 else [(-2520, '3001')] + [(-2640 - 160*i, '3007') for i in range(5)] + [(-3400, '3001')]
            for xc, part in xs: add(f'urail{s}_{k}_{xc}', part, DBG if k % 2 else LBG, T(xc, -24 - 24*k, z))
        for k in range(2):
            xs = [(-2560 - 160*i, '3034') for i in range(6)] if k == 0 else [(-2520, '3020')] + [(-2640 - 160*i, '3034') for i in range(5)] + [(-3400, '3020')]
            for xc, part in xs: add(f'urailp{s}_{k}_{xc}', part, LBG, T(xc, -104 - 8*k, z))
        for xc in range(-2520, -3441, -80): add(f'urailt{s}_{xc}', '87079', BLK, T(xc, RAIL, z))

TAKEN0 = set()
def layout(taken=None, base_taken=frozenset()):
    rails_ext()
    tk = rails.TAKEN if taken is None else taken; tk |= {(80.0*k, 1550.0) for k in range(-29, -23)}      # the handover pusher's foundation stands behind the track's end
    rails.track('UA'); rails.tiles('UA', tk)
    cells = set(rails.baseplates('UA')) | {(x, z) for x in (-2880, -3520) for z in (330, -310)} | {(-3520, 970)}
    for cx, cz in sorted(cells - set(base_taken)): add(f'baseU{cx}_{cz}', '3811', LBG, T(cx, 0, cz))

ARMS = ('place', 'fork')                            # tools of armst.py: their wagon carries the arm off-centre
def sx_stop(kind=None): return SXT - (140.0 if kind in ARMS else 0.0)
def s_station(kind=None): return rails.s_of_x('UA', sx_stop(kind))
S_WAIT = 300.0
def station(st):
    """st: ucart (path parameter of the tool wagon), utheta, ue (plunger offset), tool_on_wagon, tool (kind), robot_M_station."""
    e = st['ue']; x0 = sx_stop(st['tool']); arm = st['tool'] in ARMS
    import stops; stops.robot_stop()
    def build(sx):
        if arm: import armst; armst.carrier(sx, e)
        else: carrier(sx, e)
        dy = -(st['robot_M_station'][1, 3] - 371.0  + 522.0)*e/TR        # the wagon's rods hold the arm on the 20 grid, 0.6 higher than the robot's motor: play of the pins takes that up during the push
        if st['tool_on_wagon']: tool(T(sx - x0, dy, 0) @ st['robot_M_station'], e, st['tool'], only=st.get('tool_parts'))
    sc = st['ucart']
    rails.cart('UA', sc, build, x0, 'usled', 'uw')
    rails.loco_at('UA', sc, 'uloco', 'uloco', 'uw', 'usled')
    pusher(st['utheta'], XM)
