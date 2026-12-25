"""The film in one take: from the plan of the factory down to the track-unit line, along with ONE track unit (side A) until its robot drives off the line.
cam(tau) -> world time, position, basis (right, up, back) in LDU coordinates with y down turned to y up = -y. tau: film time in seconds"""
import pickle, os, numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d
FPS = 24; HERE = os.path.dirname(os.path.abspath(__file__)); BEAT = 55.0
# film time -> world time. The unit's first part goes onto the build wagon at t = 33.7, handed over at 83, onto the robot at 125-128, the robot leaves the tool station at 151
CLOCK = [(0, 2), (4.5, 12), (10.5, 30), (17, 40), (27, 58), (35, 76), (39, 84), (42.5, 103), (49, 118), (56, 129), (62, 140), (68, 150), (74, 162), (80, 174)]
# film time, what the camera looks at, distance, azimuth (0: from +x, 90: from +z, 180: from -x), elevation, shift of the look-at point
KEYS = [(0.0, 'plan', 29800, 180, 89.9, (0, 0, 0)), (4.5, 'plan', 29800, 180, 89.9, (0, 0, 0)),
        (10.5, 'unit', 2300, 150, 38, (60, -200, 0)), (14.0, 'unit', 1150, 135, 30, (60, -250, 0)), (20.0, 'unit', 1000, 125, 28, (60, -250, 0)), (26.0, 'unit', 1250, 150, 30, (100, -230, 100)), (30.0, 'unit', 1500, 195, 34, (60, -230, 0)),
        (36.0, 'unit', 1150, 165, 34, (60, -250, 0)), (39.5, 'unit', 1300, 140, 34, (60, -250, 0)), (43.5, 'body', 1900, 115, 34, (0, -230, 0)), (49.0, 'body', 1500, 120, 30, (0, -250, 0)),
        (54.0, 'body', 1350, 130, 32, (0, -250, 0)), (59.0, 'body', 1650, 125, 36, (0, -250, 0)), (63.5, 'body', 1750, 98, 50, (0, -220, 0)), (67.0, 'body', 1650, 85, 46, (0, -230, 0)), (71.0, 'body', 1700, 68, 27, (-100, -230, -100)), (75.5, 'body', 2250, 58, 22, (-400, -170, -550)), (80.0, 'body', 3000, 54, 20, (-650, -170, -900))]
LENS = 26.0; PLAN = (-800.0, 0.0, -5000.0)     # the plan stands right of the middle: room for the title and the legend
def _tracks():
    f = os.path.join(HERE, 'one_take_tracks.npz')
    if not os.path.exists(f):
        import line3; T = np.arange(0, 55.0, .1); W, H, O = [], [], []; hub = lambda P, b: [p['M'][:3, 3] for p in P if p['part'] == '26910' and p['body'] == b]
        for t in T:
            P = line3.build(line3.cycle(t/55.0, 'placer')); W.append(np.mean([p['M'][:3, 3] for p in P if p['body'] == 'bwagA'], 0)); a, b = hub(P, 'robot'), hub(P, 'robotx'); H.append((a or b)[0]); O.append((b or a)[0])
        np.savez(f, T=T, W=np.array(W), H=np.array(H), O=np.array(O))
    d = np.load(f); return d['T'], d['W'], d['H'], d['O']
_T, _W, _H, _O = _tracks(); _at = lambda A, t: np.array([np.interp(t % BEAT, _T, A[:, i]) for i in range(3)])
def unit(t):
    """the track unit of beat 0: on the build wagon until 83, on the track wagon until 126"""
    if t < 83.0: w = _at(_W, max(t, 30.0)); return np.array([w[0] + 206, 0, w[2] + 132])
    return np.array([-1528.0, 0, 1658.0])
def body(t):
    """the robot it goes onto: comes in on its pallet at t = 101.5"""
    if t < 101.5: return np.array([2700.0, 0, 0])
    if t < 164.95: h = _at(_H if t < 150.5 else _O, t); return np.array([h[0], 0, h[2]])
    import world as W; x, z, yaw, ph = W.walk(3, t - 165.0); return np.array([x, 0, z])
NF = int(CLOCK[-1][0]*FPS) + 1; _tau = np.arange(NF)/FPS
clock = PchipInterpolator(*np.array(CLOCK, float).T)
def _path():
    k = np.array([q[0] for q in KEYS]); C = PchipInterpolator(k, np.array([[np.log(q[2]), q[3], q[4], *q[5]] for q in KEYS], float)); what = [q[1] for q in KEYS]; f = dict(plan=lambda t: np.array(PLAN), unit=unit, body=body); X = []
    for tau in _tau:
        i = min(np.searchsorted(k, tau, 'right') - 1, len(k) - 2); u = (tau - k[i])/(k[i + 1] - k[i]); u = u**3*(u*(6*u - 15) + 10); t = float(clock(tau)); a = f[what[i]](t)
        if what[i] != what[i + 1]: a = a*(1 - u) + f[what[i + 1]](t)*u
        X.append(a)
    X = gaussian_filter1d(np.array(X), 9, axis=0, mode='nearest'); c = C(_tau); return X + c[:, 3:6], np.exp(c[:, 0]), np.radians(c[:, 1]), np.radians(c[:, 2])
_X = None
def cam(f):
    global _X
    if _X is None: _X = _path()
    tgt, d, az, el = (q[f] for q in _X); o = np.array([np.cos(el)*np.cos(az), -np.sin(el), np.cos(el)*np.sin(az)]); right = np.array([-np.sin(az), 0, np.cos(az)])*-1.0; back = o; up = np.cross(back, right); up = up if up[1] < 0 or abs(up[1]) < 1e-9 else -up
    return float(clock(f/FPS)), tgt + o*d, right, up, back
STILL = 104                                     # so many frames the camera does not move
def project(X, f, res):
    """plan / space points (n, 3) -> pixels"""
    t, pos, r, u, b = cam(f); V = np.atleast_2d(X) - pos; z = -(V @ b); k = LENS/36.0*res[0]; return np.c_[res[0]/2 + k*(V @ r)/z, res[1]/2 - k*(V @ u)/z, z]
