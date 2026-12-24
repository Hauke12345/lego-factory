"""Brick press (src/site_wagon.py): does a brick end up on the studs although the robot is never exact? MuJoCo, real brick size and weight.
The fork brings the brick with random errors, backs out from under it, the brick falls down the slot, the cap comes down over it.
usage: python3 drop_sim.py [N [scale]]   N random runs per course (1st, 4th, 7th); scale multiplies the errors
result: offset of the brick from its seat before the cap comes, and when the cap's pads touch it"""
import sys, os, numpy as np, mujoco
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
import site_wagon as S
U = 0.4                                                                     # mm per LDU; units mm, g, s. x along the lane, y towards the robot, z up
ERR = dict(x=4.0, z=2.0, y=2.0, yaw=2.0, px=2.0, pz=1.0, wag=0.3)           # +- mm / degrees: robot sideways, forward, fork height, heading; brick on the fork; wagon at its buffer
def slope(name, sx, sy):
    """convex lip: vertical edge at the brick, then 45 degrees outwards (3665 with a plate above), local origin at the inner top edge, height 0 .. -32 LDU"""
    pts = [(0, 0), (40, 0), (40, -32), (20, -32), (0, -12)]; v = []
    for a, h in pts:
        for w in (-10, 10): v.append((a*sx + w*abs(sy), a*sy + w*abs(sx), h))
    return f'<mesh name="{name}" vertex="' + ' '.join(f'{c*U:.3f}' for p in v for c in p) + '"/>'
def model(i, wag, ex, yaw):
    ax, ay = np.sin(np.radians(yaw)), np.cos(np.radians(yaw))              # slide axis along the lane-crossing direction, seen from the turned fork
    top = -(S.yb(i) + 24)*U                                                 # top face of the course below
    box = lambda c, h, extra='': f'<geom type="box" pos="{c[0]*U:.3f} {c[1]*U:.3f} {c[2]*U:.3f}" size="{h[0]*U:.3f} {h[1]*U:.3f} {h[2]*U:.3f}" {extra}/>'
    studs = ''.join(f'<geom type="cylinder" pos="{(-150 + 20*k)*U + wag:.3f} 0 {top + 2*U:.3f}" size="2.4 {2*U:.3f}"/>' for k in range(16))
    guides = ''.join(box((s*90, -16, 278), (10, 4, 170)) + box((s*120, 16, (-S.Y_LIP + 100)/2), (20, 4, (-S.Y_LIP - 100)/2)) for s in (-1, 1))
    lips = ''.join(f'<geom type="mesh" mesh="z{w}" pos="{70*s*U} {10*w*U} 0"/>' for s in (-1, 1) for w in (-1, 1)) + ''.join(f'<geom type="mesh" mesh="x{s}" pos="{160*s*U} 0 0"/>' for s in (-1, 1))
    return f"""<mujoco><option timestep="0.0002" gravity="0 0 -9810" cone="elliptic" impratio="5"/><size memory="50M"/>
<default><geom friction="0.25 0.005 0.0001" solref="0.002 1" solimp="0.95 0.99 0.02"/></default>
<asset>{slope('z-1', 0, -1)}{slope('z1', 0, 1)}{slope('x-1', -1, 0)}{slope('x1', 1, 0)}</asset><worldbody>
<geom type="box" pos="{wag} 0 {top - 5:.3f}" size="64 {4 if i else 40} 5"/>{studs}{guides}
<body name="fork" gravcomp="1" pos="{ex} 0 0" euler="0 0 {yaw}"><joint name="fy" type="slide" axis="{ax} {ay} 0"/><joint name="fz" type="slide" axis="0 0 1"/><geom type="box" mass="1e5" pos="0 {(-38 + 60)*U} {-9*U}" size="{20*U} {60*U} {9*U}"/></body>
<body name="cap" gravcomp="1"><joint name="cz" type="slide" axis="0 0 1"/><geom type="box" mass="1e5" pos="0 0 {(8 + 4)*U}" size="{60*U} {10*U} {4*U}"/><geom type="box" pos="0 0 {(8 + 20)*U}" size="{200*U} {10*U} {12*U}"/>{lips.replace(' 0"/>', f' {16*U}"/>')}</body>
<body name="brick" pos="0 0 0"><freejoint/><geom type="box" size="63.9 3.9 4.8" mass="6.4"/></body></worldbody></mujoco>"""
PADS_BELOW = 8                                                              # cap frame: pads' underside at +8 (the lips' plates start there)
def run(i, e, trace=None):
    m = mujoco.MjModel.from_xml_string(model(i, e['wag'], e['x'], e['yaw'])); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    ya = np.radians(e['yaw']); q = [np.cos(ya/2), 0, 0, np.sin(ya/2)]; back = 0.35 + 0.0
    zt = lambda y: -y*U + e['y']
    z0 = 30.0                                                               # starts 30 mm in front of the slot, above the lip
    J = [m.jnt_qposadr[m.joint(q_).id] for q_ in ('fy', 'fz', 'cz')]; B = m.jnt_qposadr[m.body('brick').jntadr[0]]; V = [m.jnt_dofadr[m.joint(q_).id] for q_ in ('fy', 'fz', 'cz')]
    p = np.array([e['x'], z0 + e['z'], zt(S.Y_OVER)]); zcap = (-(S.Y_HP + S.R_UP + S.FOOT) - PADS_BELOW)*U; d.qpos[J] = [p[1], p[2], zcap]
    c, s = np.cos(ya), np.sin(ya); o = np.array([e['px'], e['pz']]); d.qpos[B:B + 3] = [p[0] + c*o[0] - s*o[1], p[1] + s*o[0] + c*o[1], p[2] + 4.8 + 0.05]; d.qpos[B + 3:B + 7] = q
    T1 = 0.5; T2 = T1 + 0.35 + (S.y_in(i) - S.Y_OVER)/300; T3 = T2 + 0.6; T4 = T3 + 0.4; Tc = T4 + S.T_DN; before = None; t = 0.0
    zc0 = zcap; zc1 = (-(S.yb(i) - S.LOOSE) + 4)*U - PADS_BELOW*U                                      # pads just on the loose brick's studs (box model: its top + 4)
    # the box has no studs: the pads stop where its studs would touch, that is 4 LDU above the box
    n = int((Tc + 0.15)/m.opt.timestep)
    for k in range(n):
        t = k*m.opt.timestep; g = S._e
        y = z0 - (z0 + S.OVER*U)*g(min(t/T1, 1)) + S.BACK*U*g(np.clip((t - T2)/(T3 - T2), 0, 1)); h = zt(S.Y_OVER) + (zt(S.y_in(i)) - zt(S.Y_OVER))*g(np.clip((t - T1)/(T2 - T1), 0, 1))
        w = np.array([y + e['z'], h, zc0 + (zc1 - zc0)*g(np.clip((t - T4)/S.T_DN, 0, 1))])
        d.qvel[V] = 0 if k == 0 else (w - last)/m.opt.timestep; d.qpos[J] = w; last = w                             # fork and cap follow their path exactly
        if before is None and t >= T4: before = d.qpos[B:B + 7].copy()
        mujoco.mj_step(m, d)
        if trace is not None and k % 100 == 0: trace.append((t, d.qpos.copy()))
    def off(q_):
        yaw = 2*np.arctan2(q_[6], q_[3]); ends = [abs(q_[1] + s_*64*np.sin(yaw)) for s_ in (-1, 1)]; seat = -(S.yb(i) - S.LOOSE + 12)*U
        return q_[0], max(ends), q_[2] - seat, np.degrees(2*np.arcsin(min(1, np.hypot(q_[4], q_[5]))))
    return off(before), off(d.qpos[B:B + 7])
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 20; sc = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0; rng = np.random.default_rng(1); bad = 0
    print('errors +-', {k: round(v*(sc if k != 'wag' else 1), 2) for k, v in ERR.items()}, 'mm / deg')
    for i in (0, 3, 6):
        R = []
        for _ in range(N):
            e = {k: rng.uniform(-v, v)*(sc if k != 'wag' else 1) for k, v in ERR.items()}; b, a = run(i, e); ok = abs(a[0] - e['wag']) < 0.6 and a[1] < 0.4 and abs(a[2]) < 0.4 and a[3] < 0.5
            R.append((*np.abs(b), *np.abs(a), ok)); 
            if not ok: print('   miss', {k: round(v, 1) for k, v in e.items()}, 'before', np.round(b, 2), 'after', np.round(a, 2))
        R = np.array(R, float); print(f'course {i + 1}: {int(R[:, -1].sum())}/{N} seated; worst before the cap: x {R[:, 0].max():.1f}, across {R[:, 1].max():.2f} mm; under the cap: x {R[:, 4].max():.2f}, across {R[:, 5].max():.2f}, height {R[:, 6].max():.2f} mm, tilt {R[:, 7].max():.2f} deg', flush=True)
