"""Bricklayer (src/layer.py): does its weight hold it down while it presses, and how exactly does the foot stand over a stud?
All forces in N, lengths in mm. Assumed: masses, 1-2 N to seat one stud, 3 deg play in a hub output, 0.1 mm play of a pin or axle in a hole."""
import sys, os, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
import layer, asm2, ldr, dock
U = 0.4; g = 9.81
RHO = 1.05e-3*0.42                                                  # ABS g/mm3 x share of a part's box that is plastic (a 2x4 brick: 2.3 g, box 9.7 x 16 x 32 mm)
def mass(p):
    if p['part'].startswith('26910'): return 170.0                   # Move Hub with six batteries
    V = ldr.part(p['part'])['tris'].reshape(-1, 3); return RHO*np.prod((V.max(0) - V.min(0))*U)
def cg(f):
    m = np.array([mass(p) for p in asm2.P if f(p)]); X = np.array([p['M'][:3, 3] for p in asm2.P if f(p)]); return m.sum(), (m[:, None]*X).sum(0)/m.sum()
asm2.P.clear(); xg = 0.0; layer.bogie(xg, 'L', 0); layer.bogie(xg, 'R', 0); layer.legs_beams(xg); m1, c1 = cg(lambda p: True)
asm2.P.clear(); layer.carriage(xg, 0.0, 100.0); m2, c2 = cg(lambda p: True); m3, _ = cg(lambda p: p['body'] == 'ramb')
print(f'gantry {m1:.0f} g, carriage {m2:.0f} g (ram {m3:.0f} g), together {(m1 + m2)*g/1000:.1f} N')
W1, W2 = m1*g/1000, m2*g/1000; wx = (60.0, -120.0); best = []
for zf in (-250, -150, -45, 60, 130, 240):                           # foot across the site
    zc = zf - layer.FOOT[1]; xf = layer.XC + layer.FOOT[0]
    # press F up at the foot: lifts first where the support reaction gets to zero (tipping about the line of the other wheels)
    F = []
    for s in (-1, 1):                                                # about the left / right track
        arm = abs(zf - s*layer.ZT); F.append((W1*abs(c1[2] - s*layer.ZT) + W2*abs(zc - s*layer.ZT))/arm)
    for x in wx:
        arm = xf - x; rest = W1*(c1[0] - x) + W2*(c2[0] - x)
        if arm*rest > 0: F.append(rest/arm)
    best.append(min(F)); print(f'  foot at z {zf:5.0f}: lifts off at {min(F):.1f} N')
print(f'press available everywhere: {min(best):.1f} N; two studs need 2 .. 4 N')
print(f'motor: ram {158/ (30*U)*.5:.0f} N at half load (24T pinion), hooks under the rails take it (carriage alone weighs {W2:.1f} N)')
b = 3.0/2
ex = b*24/40*0 + b*40/24*64/360*U; ez = b*64/360*U; play = 0.1
reach = (-24 - layer.YO)*U                                           # lowest foot below the lower fixed pin
print(f'foot, along the track +-{ex:.2f} mm (gears), across +-{ez:.2f} mm (gear); both half as large if always approached from one side')
print(f'ram leaning by 0.05 mm between its two fixed pins (32 mm apart) moves the foot {0.05/32*(reach + 32):.2f} mm at the floor')
D = 97.0; print(f'lever band: {dock.band_force(D, 6., 6.):.1f} N on the guide wheel: the ram gives way sideways above {dock.band_force(D,6.,6.)*16/(reach+16):.2f} N at the foot')
S = layer.scene()['steps']; n = [int(min(len(s['press'])*2, 99)) for s in S]; print('parts', len(S), 'studs under the gripped one: every part is held by at least', min(max(1, len(s['press'])*2) for s in S), 'studs below, one above')
