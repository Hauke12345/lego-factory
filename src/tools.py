"""Robot tools on the kit motor's output (robot frame: x right, y down, z back). Both robots carry the same motor kit on the left
shoulder; one sideways push along the output axis fits the tool, so builder and tug differ only by the tool the station presses on.
  arm    : 32009 double-bent beam with a cross hole at each end: motor axle and cross axle are both really driven
  hook   : (tug) 2x4 L-beam on the cross axle, pointing down and back when the arm is forward
  grip   : (builder) two connectors with a moulded-on 1.5L axle: two smooth pegs that slide into the holes of a Technic brick and carry it.
           (A clutch onto studs cannot work: letting go takes 4 N and more, the arm motor can push 0.4 N and the robot weighs 3 N, sim/grip.py)
Every part goes on along the axles, so one line of pushes builds the tool (toolst.py)
angle a: 0 = straight part up (as fitted, the cross axle passes over the head), 90 = arm forward, more = down in front."""
import numpy as np
from asm2 import T, R, col3, LBG, DBG, BLK, RED, YEL, ORG
XA, YP, ZP = -250.0, -371.0, -64.0                 # arm plane, output axis
BASE = np.array([[0, 1, 0, 0], [0, 0, -1, 0], [-1, 0, 0, 0], [0, 0, 0, 1.0]]) @ T(0, 0, 160)
END = np.array([0, -160.0, -80.0])                 # cross axle from the output axis at a = 0
XE = -30.0                                         # end effector near the robot's centre line
UP = 0.0
FWD = {'hook': 100.0, 'grip': 90.0}
def frame(a): return T(0, YP, ZP) @ R('x', a)
def tool(add, kind, a=UP):
    """add(name, part, colour, M)"""
    A = frame(a); E = A @ T(0, END[1], END[2])
    add('t_ax', '99008', LBG, A @ T(-240, 0, 0))                                   # 4L with a round middle: 20 in the output, 20 round, 40 through the arm: stops both ways
    add('t_arm', '32009', RED, A @ T(XA, 0, 0) @ BASE)
    add('t_cross', '3708', BLK, E @ T(-140, 0, 0))                                 # 12L: -260 .. -20
    if kind == 'hook': add('t_hook', '32140', DBG, E @ T(XE, 0, 0) @ col3((0, 1, 0), (1, 0, 0), (0, 0, -1)))
    else:
        add('t_gripb', '3713', LBG, E @ T(XE - 20, 0, 0) @ R('y', 90))
        for k in range(2): add(f't_grip{k}', '6553', ORG, E @ T(XE - 40*k, 0, 0) @ R('x', 180))           # pegs straight up as fitted, forward with the arm forward
KIND = {'builder': 'grip', 'tug': 'hook'}
