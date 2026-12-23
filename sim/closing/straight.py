"""Closing the loop with a STRAIGHT insertion of link 34 (real LDraw meshes, erosion depth in LDU): the head is bent outward
A deg at NJ joints (hard stops), link 34 (X) is pushed straight in (robot +y -> 19) like every other link, then the head is
lowered: link 1's hooks snap over X's rear pins from outside. usage: straight.py NJ A [order]"""
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, path2 as p, depth2 as D, chainst as cs
from asm2 import T, R
P_ = cs.PITCH; S = p.S
def joint(k): return (cs.link_M(S - (k + 1)*P_) @ np.array([0, 0, 16, 1.0]))[:3]
def head(ang):
    """ang[k]: outward bend at joint k|k+1; world matrices of links 0..len-1."""
    Ms = {}; G = np.eye(4)
    for k in range(len(ang) - 1, -1, -1):
        J = (G @ np.r_[joint(k), 1])[:3]; G = T(*J) @ R('x', ang[k]) @ T(*(-J)) @ G
        Ms[f'l{k}'] = G @ cs.link_M(S - (k + 1)*P_)
    return Ms
X = cs.link_M(S); FIX = {'l32': p.NB['l32'], 'l31': p.NB['l31']}
def dep(M, ang, others=True):
    nb = dict(head(ang)); nb.update(FIX if others else {}); return {n: v for n, v in ((n, D.depth(M, Mn)) for n, Mn in nb.items()) if v >= 0}
def worst(L):
    w = {}
    for d in L:
        for n, v in d.items(): w[n] = max(w.get(n, 0), v)
    return w
if __name__ == '__main__':
    for NJ in (3, 4, 5):
        for A in (9., 10.5, 12.):
            a = [A]*NJ; tip = (head(a)['l0'] @ np.array([0, 0, 0, 1.0]))[1:3]
            ins = worst(dep(T(0, h, 0) @ X, a) for h in (50, 45, 40, 35, 30, 25, 20, 16, 13, 10, 8, 6, 4, 2, 1, 0))
            low = [(round(f, 2), dep(X, [A*f]*NJ).get('l0', -1)) for f in (1, .8, .6, .5, .4, .3, .25, .2, .15, .1, .05, 0)]
            print(NJ, A, 'tip y,z', tip.round(1), 'insert', ins, '| lower', low, flush=True)
