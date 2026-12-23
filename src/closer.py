"""Chain station, ground-mounted tools at the slot mouth (canonical frame, table flat). No cables: both stand on their own hub.

  fork    : swinging lever on its own Move Hub (8T -> 24T, 3:1). Finger beam comes up through the table's notch inside the chain,
            jaw stands outside. run: jaw guides the chain; out: the finger bends the free head outward until the joints sit on
            their hard stops, the gap for link 34 is open; press: the jaw snaps the head's hooks over link 34's pins.
            When the table tilts it simply lifts off the finger.  (sim/closing/fork_sim.py, straight.py)
  ledge   : fixed tile floor from the table edge to the belt, plus a hook rail (top two plates higher = underside of a standing
            link's hooks) that carries the links across the belt's rounded end, plus the left queue guide
  feeder  : crank-driven slider over the queue with a 2x2 flag hanging on a bar as one-way pawl: its lower edge drops behind the
            front link's plate and pushes this link alone into the slot; on the way back it swings up over the next plate.
Heights H above ground = -y; robot y_r = -211 - x; robot z_r = z + 80.
"""
import numpy as np
import lcheck
from asm2 import T, R, col3, LBG, DBG, BLK, WHT, RED, YEL, ORG, BLU

XP, HP = -258.0, 54.0                             # fork pivot (robot y 47), height
HF = 103.0                                        # finger contact height above the pivot (fork position s = travel there)
S_RUN, S_OUT, S_PRESS, S_PARK = -7.5, 30.0, -9.4, 0.0          # fork positions (travel of the finger, + = outward)
VERT = col3((1, 0, 0), (0, 0, 1), (0, -1, 0))     # thin liftarm: length up, holes along z
HORZ = col3((0, 1, 0), (0, 0, 1), (1, 0, 0))      # thin liftarm: length along x, holes along z
PINZ, PINZB = R('y', -90), R('y', 90)             # pin local x -> +z / -z
AXZ = R('y', 90)                                  # axle along z

def fork_theta(s): return np.degrees(np.arcsin(s/HF))
def fork(a, s):
    """swinging fork at travel s; body 'cfork' turns about z through (XP, HP), 'cforkm' = motor axle + 8T."""
    th = fork_theta(s); F = T(XP, -HP, 0) @ R('z', -th); b = lambda n, p, c, M: a('fk_' + n, p, c, F @ M, 'cfork')
    b('shaft', '32073', BLK, T(0, 0, -120) @ AXZ)                                    # 5L: z -170 .. -70
    b('bushA', '3713', LBG, T(0, 0, -140)); b('bushB', '32123a', LBG, T(0, 0, -115))
    b('g24', '3648b', LBG, T(0, 0, -80))
    b('mid', '32449', RED, T(0, -30, -125) @ VERT)                                   # axle hole on the shaft
    b('finger', '32017', YEL, T(40, -60, -125) @ VERT)
    for v in (20, 40):
        b(f'x{v}', '32017', RED, T(0, -v, -115) @ HORZ)
        for x in (0, 40): b(f'p{v}_{x}', '32002', BLK, T(x, -v, -120) @ PINZ)
    b('jawA', '32065', RED, T(0, -80, -135) @ VERT)
    b('jawB', '32449', RED, T(0, -110, -125) @ VERT)
    for v in (100, 120): b(f'jp{v}', '32002', BLK, T(0, -v, -130) @ PINZB)
    m = lambda n, p, c, M: a('fk_' + n, p, c, T(XP - 40, -HP, 0) @ R('z', 3*th) @ M, 'cforkm')
    m('g8', '3647', LBG, T(0, 0, -80)); m('ax', '3704', BLK, T(0, 0, -70) @ AXZ)

def _stack(a, n, x, z, h0, h1, part24, part8, zc=0.0):
    """bricks + plates from height h0 to h1."""
    h = h0; k = 0
    while h1 - h >= 24: a(f'{n}_b{k}', part24, DBG if k % 2 else LBG, T(x, -(h + 24), z)); h += 24; k += 1
    while h1 - h >= 8 - 1e-6: a(f'{n}_p{k}', part8, DBG, T(x, -(h + 8), z)); h += 8; k += 1
FHUB = T(XP - 180, -HP - 66, -10) @ col3((0, 0, -1), (0, 1, 0), (1, 0, 0))            # output (local -60, 66, 140) at (XP - 40, HP, z -70)
FEEDX, FEEDH = -538.0, 254.0                                                         # feeder crank centre
PHUB = T(FEEDX - 140, -FEEDH - 66, -10) @ col3((0, 0, -1), (0, 1, 0), (1, 0, 0))
def fixed(a):
    # fork bearings (on jumpers: robot y 47 clears the tilting table) and the ledge on top of the first one
    for n, x, z in (('fA', XP, -160.0), ('fB', XP, -100.0), ('lg', XP - 40, -160.0), ('gl0', XP, -180.0), ('gl1', XP - 40, -180.0)):
        a(f'{n}_j', '3794b', DBG, T(x, -8, z))
    for n, z in (('fA', -160.0), ('fB', -100.0)):
        a(f'{n}_b', '3005', LBG, T(XP, -32, z)); a(f'{n}_p', '3024', DBG, T(XP, -40, z)); a(f'{n}_t', '6541', YEL, T(XP, -64, z))
    a('fB_top', '3070b', DBG, T(XP, -72, -100))
    _stack(a, 'fAu', XP, -160.0, 64, 144, '3005', '3024'); _stack(a, 'lgu', XP - 40, -160.0, 8, 144, '3005', '3024')
    a('ledge_p', '3710', DBG, T(XP - 30, -152, -160)); a('ledge_t', '2431', LBG, T(XP - 30, -160, -160))   # floor, robot y 37 .. 117
    _stack(a, 'gl0u', XP, -180.0, 8, 128, '3005', '3024'); _stack(a, 'gl1u', XP - 40, -180.0, 8, 128, '3005', '3024')
    for k in range(3): a(f'gl_w{k}', '3010', DBG if k % 2 else LBG, T(XP - 30, -152 - 24*k, -180))        # left guide wall, inner face z -170
    # hook rail over the belt's front end
    _stack(a, 'hr', -338.0, -120.0, 0, 160, '3004', '3023')
    a('hr_pl', '3623', DBG, T(-338, -168, -120)); a('hr_t', '26603', LBG, T(-338, -176, -130))
    # fork hub
    a('fhub', '26910', WHT, FHUB)
    for dx in (-120.0, 120.0): a(f'fhs{dx:.0f}', '3003', LBG, T(XP - 180 + dx, -24, -10))
    # feeder: portal with the sliding bearing, hub on top of the fork and belt hubs
    for z in (-220.0, -80.0): _stack(a, f'fp{z:.0f}', -358.0, z, 0, 224, '3004', '3023')
    for x in (-368.0, -348.0): a(f'fp_t{x:.0f}', '3702', YEL, T(x, -248, -150) @ R('y', 90))
    _stack(a, 'phf', XP - 300, -10.0, 120, 224, '3003', '3022'); _stack(a, 'phb', XP - 540, -10.0, 192, 224, '3003', '3022')
    a('phub', '26910', WHT, PHUB)

# ---------------------------------------------------------------- feeder slider
Z_ROD = (-190.0, -110.0); H_ROD = 238.0; YK0 = -279.8                                 # yoke x at full stroke
RCF, LCF = 20.0, 80.0; H_PIN = H_ROD + 20.0
def _px(ph):
    Q = np.array([FEEDX + RCF*np.cos(ph), FEEDH + RCF*np.sin(ph)]); dh = H_PIN - Q[1]
    return Q, Q[0] + np.sqrt(LCF**2 - dh*dh)
_PH0 = max(np.linspace(-.6, .6, 2401), key=lambda p: _px(p)[1])                      # forward dead centre
def feed_phi(q):
    """crank angle for the slider q behind its front position."""
    t = _px(_PH0)[1] - q; lo, hi = _PH0, _PH0 + np.pi*.9
    for _ in range(50):
        m = (lo + hi)/2
        if _px(m)[1] > t: lo = m
        else: hi = m
    return (lo + hi)/2
STROKE = 15.2
def feeder(a, q, flap):
    """slider q LDU behind the front position; flap: flag angle (deg, + = lower edge swung forward/up, stop at FLAP0)."""
    X = YK0 - q; b = lambda n, p, c, M: a('fd_' + n, p, c, M, 'cfeed')
    ph = feed_phi(q); Q, px = _px(ph)
    b('yoke', '3894', YEL, T(X, -248, -150) @ R('y', 90))
    for z in Z_ROD:
        b(f'rod{z:.0f}', '3708', LBG, T(X - 100, -H_ROD, z))                          # 12L: X + 20 .. X - 220
        for dx in (15, -15): b(f'rb{z:.0f}_{dx}', '32123a', RED, T(X + dx, -H_ROD, z) @ R('y', 90))
    for z in (-180.0, -120.0): b(f'cl{z:.0f}', '63868', DBG, T(X - 10, -256, z))
    b('bar', '30374', BLK, T(X + 20, -254, -150) @ BARZ)
    a('fd_flag', '2335', RED, T(X + 20, -254, -150) @ R('z', flap) @ FLAG, 'cflag')
    b('stop_p', '4274', BLK, T(X + 10, -H_ROD, -150)); b('stop', '6141', RED, T(X + 18, -H_ROD, -150) @ R('z', 90))
    b('block', '6536', DBG, T(px, -H_ROD, Z_ROD[1]) @ BLOCK)
    b('spin', '32002', BLK, T(px, -H_PIN, -100) @ PINZ)
    ang = np.arctan2(H_PIN - Q[1], px - Q[0])
    a('fd_con', '32017', ORG, T((px + Q[0])/2, -(H_PIN + Q[1])/2, -95) @ R('z', -np.degrees(ang)) @ HORZ, 'cfcon')
    c = lambda n, p, cc, M: a('fd_' + n, p, cc, T(FEEDX, -FEEDH, 0) @ R('z', -np.degrees(ph)) @ M, 'cfcrank')
    c('crank', '6632', ORG, T(0, 0, -85) @ HORZ); c('cpin', '32002', BLK, T(20, 0, -90) @ PINZ)
    c('cax', '3704', BLK, T(0, 0, -70) @ AXZ); c('csp', '32123a', LBG, T(0, 0, -75))
FLAG = col3((1, 0, 0), (0, 0, 1), (0, -1, 0)) @ np.eye(4)                            # set below
BARZ = np.eye(4); BLOCK = np.eye(4)
def _setup():
    global FLAG, BARZ, BLOCK
    FLAG = col3((-1, 0, 0), (0, 0, 1), (0, 1, 0)) @ T(0, -20, 0)                     # flag's bar axis (local y) along z, blade (local z) down
    import ldr
    v = np.asarray(ldr.part('30374')['tris'], float).reshape(-1, 3); lo, hi = v.min(0), v.max(0); k = int(np.argmax(hi - lo))
    C = T(*(-(lo + hi)/2)); BARZ = {0: R('y', 90), 1: R('x', 90), 2: np.eye(4)}[k] @ C
    BLOCK = col3((1, 0, 0), (0, -1, 0), (0, 0, -1))                                  # 6536: axle hole along x, pin hole 20 up, along z
_setup()
FLAP0 = -23.2                                     # flag against its stop (a stud on the yoke): lower edge 21.5 ahead of the bar
def flap_back(d, empty=False):
    """flag angle on the way back, d LDU behind the front position: it rides up over the waiting link's plate (front top edge at
    x -246, H 212) and drops behind it."""
    if empty: return FLAP0
    D = -246.0 - (YK0 + 20 - d); lo, hi = 0.0, np.radians(60)
    for _ in range(40):
        m = (lo + hi)/2
        if 42*np.tan(m) - 2/np.cos(m) < D + 0.3: lo = m
        else: hi = m
    if 50*np.cos(lo) + 2*np.sin(lo) < 41.4: return FLAP0                              # past the plate: dropped into the gap
    return min(FLAP0, -np.degrees(lo) - 0.6)
FLAP_REST = ((15.2, 16.0, 18.0, 21.0, 25.0, 26.0, 28.0), (23.2, 24.0, 25.7, 29.4, 33.6, 34.0, 35.0))   # flag angle lying on the next link's plate vs slider position
lcheck.RESTING.update({'cfork': 'turns in its two bearings', 'cforkm': 'on the fork hub output', 'cfeed': 'slides in the portal',
                       'cflag': 'swings on its bar', 'cfcon': 'conrod', 'cfcrank': 'on the feeder hub output'})
