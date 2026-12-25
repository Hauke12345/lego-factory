"""Bridge for the robots over the track of the new wagons. One plate of height every three studs (13 %). The robots' centre of gravity is 11 cm up and only 14 mm behind the front end of the flat part of
their tracks, 50 mm before the rear end (sim/balance.py): nose down they tip over at 12 %. So they climb nose first, turn on the deck and come down tail first."""
import numpy as np
import asm2
from asm2 import T, R, add, P, LBG, DBG, BLK, YEL, ORG
import robot_out
XB, ZB = -6340.0, -8890.0; TOPN = 45; STEP = 60.0; HALF = 240.0; H = 8.0*TOPN; GAP = 120.0; S = 140.0; SGN = -1.0       # deck height 360, opening +-120 for the track
ROADZ0 = -1430.0
def height(x, z):
    """top of what a robot stands on at plan point (x, z)"""
    XC = robot_out.XC
    if abs(z - ZB) < 260 and x < XC - 300:
        d = abs(x - XB) - HALF
        if d <= 0: return H
        return max(4.0, H - 8.0*(d/STEP)) if d < STEP*(TOPN - 1) + 30 else 4.0
    if z > ROADZ0: return 120.0
    return max(4.0, 120.0 - 8.0*(ROADZ0 - z)/160.0)
def _course(tag, y, x0, x1, zc, col, first):
    """a course of 2-wide bricks from x0 to x1 (whole studs), joints shifted by `first`"""
    n = int(round((x1 - x0)/20)); x = x0; i = 0; k = first
    while n > 0:
        w = max(s for s in (8, 6, 4, 3, 2) if s <= min(k, n) and n - s != 1) if n > 1 else None
        if w is None: raise ValueError('odd rest')
        add(f'br_{tag}_{i}', {8: '3007', 6: '2456', 4: '3001', 3: '3002', 2: '3003'}[w], col, T(x + 10*w, y, zc), 'frame'); x += 20*w; n -= w; i += 1; k = 8
def build():
    for sx in (-1, 1):
        for sz in (-1, 1):
            zc = ZB + S*sz; tag = f'{sx}{sz}'
            for j in range(1, TOPN):                                     # step j is 8 j high
                a = XB + sx*(HALF + STEP*(TOPN - j)); c = a - sx*STEP/2; q, r = divmod(j - 1, 3)       # q bricks, r plates, a tile
                for i in range(r): add(f'br_{tag}_p{j}_{i}', '3021', DBG if (i + j) % 2 else LBG, T(c, -24*q - 8*(i + 1), zc), 'frame')
                add(f'br_{tag}_t{j}', '26603', BLK if j % 3 else DBG, T(c, -8*j, zc), 'frame')
            for q in range(1, (TOPN - 2)//3 + 1):                       # brick course q lies under steps 3 q + 1 .. 44
                far = HALF + STEP*(TOPN - 3*q - 1); u = sorted((XB + sx*HALF, XB + sx*far)); _course(f'{tag}_c{q}', -24.0*q, u[0], u[1], zc, (LBG, DBG)[q % 2], (8, 4)[q % 2])
        # abutment under the deck
        for q in range(1, 15):
            hi = HALF; lo = GAP if q < 14 else GAP + 40.0                                          # the top course leaves room for the beams' ends
            for k in range(12):
                zz = ZB - 220 + 40*k
                if q % 2 or q == 14:
                    u = sorted((XB + sx*lo, XB + sx*hi)); n = int(round((u[1] - u[0])/20)); add(f'br_ab{sx}_{q}_{k}', {6: '2456', 4: '3001'}[n], LBG if q % 2 else DBG, T(.5*(u[0] + u[1]), -24.0*q, zz), 'frame')
            if not (q % 2 or q == 14):
                for i in range(3):
                    for k in range(3): add(f'br_ab{sx}_{q}_{i}_{k}', '3007', DBG, T(XB + sx*(lo + 20 + 40*i), -24.0*q, ZB - 160 + 160*k) @ R('y', 90), 'frame')
    for k in range(24): add(f'br_beam{k}', '3703', YEL if k in (0, 23) else LBG, T(XB, -24.0*14, ZB - 230 + 20*k), 'frame')
    for i, x in enumerate((-160.0, 0.0, 160.0)): 
        for k in range(3): add(f'br_d1{i}{k}', '3036', DBG, T(XB + x, -24.0*14 - 8, ZB - 180 + 180*k) @ np.eye(4), 'frame') if False else None
    # two layers of plates 4 x 12 / 8 x 8 crossing, then tiles
    for i in range(3):
        for k in range(3): add(f'br_d1{i}{k}', '41539', DBG, T(XB - 160 + 160*i, -24.0*14 - 8, ZB - 160 + 160*k), 'frame')
    for i in range(6):
        for k in range(2): add(f'br_d2{i}{k}', '3029', LBG, T(XB - 200 + 80*i, -24.0*14 - 16, ZB - 120 + 240*k) @ R('y', 90), 'frame')
    for i in range(6):
        for k in range(12): add(f'br_dt{i}_{k}', '87079', BLK, T(XB - 200 + 80*i, -H, ZB - 220 + 40*k), 'frame')
