"""Robot variants with a parallel-link arm on the same shoulder motor kit (robot frame: x right, y down, z back).
Two 15L links between a 5L beam on the motor face and an upright 9L beam: the tool stays level at every height, so one motor can
pick a part off a wagon and set it down on the ground. Every joint lies along the motor's output axis, like the simple tools.
  placer : an L-beam with a 1x4 Technic brick on it (clutch onto a row of four studs from above)
  lifter : two L-beams side by side as a fork
Built by the arm press (armst.py), one push per step, from the outer layer (links) inwards.
a = arm angle: 90 = links level, larger = lower. Usable range RANGE (the links would meet beyond it)."""
import numpy as np
from asm2 import T, R, col3, LBG, DBG, BLK, RED, YEL, ORG
from tools import YP, ZP
L, D = 280.0, 40.0                                  # link length, distance of the two pivots
RANGE = (35.0, 135.0)
DEEP = {'place': 174.0, 'fork': 169.0}                 # underside of the tool below the upper pivot
REACH = {'place': 40.0, 'fork': 52.0}                   # tool centre in front of the upright beam
FIT = 90.0                                          # arm angle while it is built and fitted: every hole on the 20 grid
HOME = {'place': 60.0, 'fork': 75.0}
def _bar(u, s=1):
    """liftarm in the y-z plane: holes along x, local z along u; s = -1 turns its other side out"""
    y = np.array([float(s), 0, 0]); z = np.array([0, u[0], u[1]]); return col3(np.cross(y, z), y, z)
def wrist(a):
    """pivot of the driven link at the tool beam (y, z)"""
    a = np.radians(a); return YP - L*np.cos(a), ZP - L*np.sin(a)
def tip(a, end='place'): return wrist(a)[0] + DEEP[end]          # lowest point of the tool
def angle_for(y, end='place'):
    """arm angle that brings the tool's underside to height y"""
    return float(np.degrees(np.arccos((YP + DEEP[end] - y)/L)))
def arm(add, end, a):
    """add(name, part, colour, M)"""
    ar = np.radians(a); u = (-np.cos(ar), -np.sin(ar)); at = lambda x, r, y0=YP: T(x, y0 + r*u[0], ZP + r*u[1])
    yw, zw = wrist(a); UPR = _bar((1.0, 0.0))
    add('t_base', '32316', DBG, T(-230, YP, ZP) @ UPR)                                          # on the motor face, output through its middle hole
    for d in (-20, 20): add(f't_bpin{d}', '3673', LBG, T(-220, YP + d, ZP))
    add('t_ax', '99008', LBG, T(-240, YP, ZP) @ R('x', a))                                       # 4L: motor, round middle, crank
    add('t_crank', '32271', RED, at(-250, 0) @ _bar(u, -1))                                       # cross hole on the axle: driven
    add('t_link', '32278', RED, at(-270, 160) @ _bar(u))                                          # holes 20 .. 300 from the axis
    for r in (40, 80): add(f't_lpin{r}', '3673', LBG, at(-260, r))
    add('t_fol', '32278', ORG, at(-270, 140, YP + D) @ _bar(u))                                   # holes 0 .. 280
    add('t_fpin', '32556', LBG, T(-250, YP + D, ZP))                                              # smooth pins at the pivots
    add('t_up', '40490', DBG, T(-250, yw + 80, zw) @ UPR)
    for d in (0, D): add(f't_wpin{d:.0f}', '3673', LBG, T(-260, yw + d, zw))
    L_ = T(0, yw + 160, zw - 80) @ col3((0, -1, 0), (1, 0, 0), (0, 0, 1))                       # 3x5 L-beam: short leg up the upright beam, long leg forward
    add('t_foot0', '32526', ORG, T(-230, 0, 0) @ L_)
    for d in (120, 160):
        if end == 'place': add(f't_epin{d}', '3673', LBG, T(-240, yw + d, zw))
        else: add(f't_epin{d}', '32556', LBG, T(-230, yw + d, zw) @ T(0, 0, 0))
    if end == 'place':
        for d in (20, 60): add(f't_gpin{d}', '3673', LBG, T(-220, yw + 160, zw - d))
        add('t_grip', '3701', ORG, T(-210, yw + 150, zw - 40) @ R('y', 90))
    else: add('t_foot1', '32526', ORG, T(-210, 0, 0) @ L_)
