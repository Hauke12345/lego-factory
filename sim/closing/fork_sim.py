"""MuJoCo test of the closing fork at the real slot (links' rear joint at robot z -67.7): one swinging lever with an inner blade
(finger) and an outer jaw. out: the blade bends the free chain head outward until the joints hit their stops; link 34 goes
straight in; press: the jaw swings back past the run position and snaps the head's hooks over link 34's pins.
X = robot z, Y = robot y, 1 LDU = 0.4 mm. Kinematic lever (motor with encoder); contact forces reported."""
import os, sys, numpy as np, mujoco
L = 0.0004; P = 16.13; Y0 = 19.0; TIP = -67.7
def run(BZ=(-59., -41.), JZ=(-63., -23.), PZ=0., STOP=12., MU=.25, JF=2e-4, XP=-50., YP=33., OUT=30., NF=8, GAP=2., BY=13., JY=29., PRESS=-2.2, render=None, BT=5., BTOP=12.5, REC=None):
    f = lambda v: ' '.join(f'{x:.6f}' for x in np.asarray(v, float)*L)
    fr = f'friction="{MU} 0.005 0.0001" solref="0.001 1" solimp="0.98 0.999 0.0002"'
    def geoms(k):
        c = ['.9 .3 .2 1', '.3 .4 .9 1'][min(k, 1)]
        return (f'<geom name="pl{k}" type="box" pos="{f([-P + 5, 5, 0])}" size="{f([6, 3, 25.6])}" mass="0.0004" {fr} contype="1" conaffinity="2" rgba="{c}"/>'
                f'<geom type="box" pos="{f([-P/2, -1.5, 0])}" size="{f([6.5, 3.5, 12])}" mass="0.0002" {fr} contype="1" conaffinity="2" rgba="{c}"/>')
    hook = f'<geom name="hook" type="box" pos="{f([-P, 3.5, 0])}" size="{f([3, 1.5, 9.5])}" mass="0.00005" {fr} contype="1" conaffinity="2" rgba="1 0 0 1"/>'
    def tree(k):
        if k < 0: return ''
        pos = [-P, 0, 0] if k < NF - 1 else [TIP + P*NF, Y0, 0]
        return (f'<body name="l{k}" pos="{f(pos)}"><joint name="j{k}" type="hinge" axis="0 0 1" limited="true" range="{-STOP} 60" damping="2e-7" frictionloss="{JF}" '
                f'armature="1e-9" solreflimit="0.002 1"/>{geoms(k)}{hook if k == 0 else ''}{tree(k - 1)}</body>')
    post = lambda x, y, n: f'<geom name="{n}" type="cylinder" pos="{f([x, y, 0])}" size="{f([10, 26])}" {fr} contype="2" conaffinity="1" rgba=".4 .4 .4 1"/>'
    posts = ''.join(post(x, 39., f'o{i}') for i, x in enumerate((PZ, 30., 60.))) + ''.join(post(x, -1., f'i{i}') for i, x in enumerate((-30., 0., 30.)))
    # lever pivots about Z-parallel... the swing axis is robot z (= X here); height (robot -x) = Z here: table at Z 0 (robot x -110)
    zc = 26.0                                              # links' centre height above the table; world Z 0 = link centre
    hp = -(XP + 110.0) - zc                                # pivot height relative to link centre
    blade = f'<geom name="blade" type="box" pos="{f([np.mean(BZ), BY - YP, -zc + BTOP - 6 - hp])}" size="{f([(BZ[1] - BZ[0])/2, BT, 6.0])}" mass="0.002" {fr} contype="2" conaffinity="1" rgba="1 .8 0 1"/>'
    jaw = f'<geom name="jaw" type="box" pos="{f([np.mean(JZ), JY + 5 - YP, -zc + 14 - hp])}" size="{f([(JZ[1] - JZ[0])/2, 5, 12])}" mass="0.002" {fr} contype="2" conaffinity="1" rgba=".2 .8 .3 1"/>'
    R0 = np.hypot(BY + BT - YP, 110 + XP + 6.5)
    xml = f'''<mujoco><option timestep="0.0001" gravity="0 0 0" cone="elliptic" impratio="10" integrator="implicitfast"/><visual><global offwidth="900" offheight="600"/></visual><worldbody><light pos="0 0 1" dir="0 0 -1"/>{posts}{tree(NF - 1)}
<body name="fork" mocap="true" pos="{f([0, YP, hp])}">{blade}{jaw}</body>
<body name="pin" mocap="true" pos="{f([TIP, Y0, 400])}"><geom type="cylinder" size="{f([2, 9.5])}" {fr} contype="2" conaffinity="1" rgba="0 .8 0 1"/></body></worldbody></mujoco>'''
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m); arm = -(XP + 110) - 0; h = 110 + XP + BTOP - 6
    ang = lambda: np.array([np.degrees(d.qpos[m.jnt_qposadr[m.joint(f'j{k}').id]]) for k in range(NF)])
    fk = lambda n: next(i for i in range(m.ngeom) if m.geom(i).name == n)
    gb, gj = m.geom('blade').id, m.geom('jaw').id; fmax = {'blade': 0., 'jaw': 0.}
    def setang(s):                                         # s: tip displacement in +Y (LDU)
        a = np.arcsin(np.clip(s/h, -1, 1)); d.mocap_quat[0] = [np.cos(a/2), -np.sin(a/2), 0, 0]
    tip = lambda: ((d.xpos[m.body('l0').id] + d.xmat[m.body('l0').id].reshape(3, 3) @ np.array([-P*L, 0, 0]))/L)[:2]
    def move(a, b, T):
        n = int(T/1e-4); w = np.zeros(6)
        for i in range(n):
            setang(a + (b - a)*(.5 - .5*np.cos(np.pi*(i + 1)/n))); mujoco.mj_step(m, d)
            if REC is not None and i % 100 == 0: REC.append(np.r_[a + (b - a)*(.5 - .5*np.cos(np.pi*(i + 1)/n)), -ang()])
            for c in range(d.ncon):
                g = {d.contact[c].geom1, d.contact[c].geom2}
                for nm, gi in (('blade', gb), ('jaw', gj)):
                    if gi in g: mujoco.mj_contactForce(m, d, c, w); fmax[nm] = max(fmax[nm], abs(w[0]))
    move(0, 0, .05); move(0, OUT, .5); move(OUT, OUT, .1); a_out, t_out = -ang(), tip()
    if render: snap(m, d, render + '_out.png')
    d.mocap_pos[1] = np.array([TIP, Y0, 0])*L; fmax['lift'] = fmax['blade']; fmax['blade'] = 0.; fmax['jaw'] = 0.
    move(OUT, PRESS, .5); move(PRESS, PRESS, .1); a_in, t_in = -ang(), tip()
    move(PRESS, 0, .15); move(0, 0, .05); t_rel = tip()
    return dict(out=a_out, tip=t_out, inn=a_in, tin=t_in - [TIP, Y0], rel=t_rel - [TIP, Y0], f=fmax)
def snap(m, d, fn):
    os.environ.setdefault('MUJOCO_GL', 'egl'); r = mujoco.Renderer(m, 600, 900); cam = mujoco.MjvCamera(); cam.lookat[:] = np.array([-15, 30, 0])*L
    cam.distance = .1; cam.elevation = -89; cam.azimuth = 90; r.update_scene(d, cam); from PIL import Image; Image.fromarray(r.render()).save(fn)
if __name__ == '__main__':
    pr = lambda t, r: print(f"{t:30s} out {r['out'].round(1)} tip {r['tip'].round(1)} | pressed {r['tin'].round(2)} released {r['rel'].round(2)} | force N {({k: round(v, 2) for k, v in r['f'].items()})}", flush=True)
    # the layout built in src/closer.py: pivot at robot (x -4, y 47), finger beam centre y 7, jaw inner face y 38
    LEGO = dict(BZ=(-50., -40.), JZ=(-60., -40.), OUT=30., JY=38., PRESS=-9.4, XP=-4., YP=47., BY=7., BT=9., BTOP=3.)
    rec = []; pr('LEGO layout', run(**LEGO, REC=rec)); np.savez(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fork_motion.npz'), rec=np.array(rec))
