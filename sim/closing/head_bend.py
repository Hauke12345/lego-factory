"""MuJoCo test (needs no LDraw library): bend the free chain head out against the joints' hard stops with ONE finger, then
press it back with ONE straight presser, for the 34th-link closing step.
Planar chain lying on the table: X = robot z, Y = robot y (outward +), 1 LDU = 0.4 mm. Links 0..NF-1 free, link NF fixed (it is
on the sprocket). Pitch line at Y 19; joint k|k+1 at X = -3 + 16(k+1). Known link data: plate z -1..11, y -8..-2 from the hook
axis (outward), joint bends outward STOP deg (12 on the LDraw meshes), inward 60.
env: STOP MU FF (finger force N) FP (presser force N) GAP (guide clearance LDU) JF (joint friction N m) FX (finger X) P1 P2 (post X)"""
import os, sys, numpy as np, mujoco
L = 0.0004; E = lambda k, d: float(os.environ.get(k, d))
P = 16.0; Y0 = 19.0
def run(STOP=12., MU=.25, FF=1.5, FP=3., GAP=1., JF=2e-4, FX=6., PAD=0., DMP=40., STK=30., OVER=0., P1=52., P2=70., NF=6, X0=-3., trace=False):
    f = lambda v: ' '.join(f'{x:.6f}' for x in np.asarray(v, float)*L)
    fr = f'friction="{MU} 0.005 0.0001" solref="0.001 1" solimp="0.98 0.999 0.0002"'
    # link body: origin at its rear joint (with the link behind, larger X), extends to -P (its front hooks)
    def geoms(k):
        return (f'<geom name="pl{k}" type="box" pos="{f([-P + 5, 5, 0])}" size="{f([6, 3, 24])}" mass="0.0004" {fr} contype="1" conaffinity="2"/>'
                f'<geom type="box" pos="{f([-P/2, -.5, 0])}" size="{f([6.5, 2.5, 12])}" mass="0.0002" {fr} contype="1" conaffinity="2"/>')
    def tree(k):
        if k < 0: return ''
        pos = [-P, 0, 0] if k < NF - 1 else [X0 + P*NF, Y0, 0]
        # hinge about Z; outward bend of the front (-X side) towards +Y is a negative angle
        return (f'<body name="l{k}" pos="{f(pos)}"><joint name="j{k}" type="hinge" axis="0 0 1" limited="true" range="{-STOP} 60" damping="1e-7" '
                f'frictionloss="{JF}" armature="1e-9" solreflimit="0.002 1"/>{geoms(k)}{tree(k - 1)}</body>')
    post = lambda x, y, r, n: f'<geom name="{n}" type="cylinder" pos="{f([x, y, 0])}" size="{f([r, 26])}" {fr} contype="2" conaffinity="1"/>'
    inner = f'<geom name="rail" type="box" pos="{f([45, Y0 - 3 - GAP - 6, 0])}" size="{f([45, 6, 8])}" {fr} contype="2" conaffinity="1"/>'
    outer = post(P1, Y0 + 8 + GAP + 8, 8, 'p1') + post(P2, Y0 + 8 + GAP + 8, 8, 'p2')
    pad = '' if PAD <= 0 else ''.join(f'<geom type="cylinder" pos="{f([q, 0, 19.5])}" size="{f([4, 6.5])}" mass="0.001" {fr} contype="2" conaffinity="1"/>' for q in (-PAD, PAD))
    xml = f'''<mujoco><option timestep="0.0001" gravity="0 0 0" cone="elliptic" impratio="10" integrator="implicitfast"/><worldbody>{inner}{outer}{tree(NF - 1)}
<body name="fin" pos="{f([FX, Y0 - 3, 0])}"><joint name="fj" type="slide" axis="0 1 0" range="{-6*L} {STK*L}" limited="true" damping="{DMP}"/>{pad}<geom type="cylinder" pos="{f([0, 0, 19.5])}" size="{f([4, 6.5])}" mass="0.005" {fr} contype="2" conaffinity="1"/></body>
<body name="prs" pos="{f([21, Y0 + 60, 0])}"><joint name="pj" type="slide" axis="0 1 0" range="{-(49 + OVER)*L} {0}" limited="true" damping="{DMP}"/><geom type="box" size="{f([23, 3, 20])}" mass="0.005" {fr} contype="2" conaffinity="1"/></body>
</worldbody><actuator><motor joint="fj"/><motor joint="pj"/></actuator></mujoco>'''
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m); tr = []
    fin = m.joint('fj').id; pj = m.joint('pj').id
    ang = lambda: np.array([np.degrees(d.qpos[m.jnt_qposadr[m.joint(f'j{k}').id]]) for k in range(NF)])
    def tip():
        b = m.body('l0').id; R = d.xmat[b].reshape(3, 3); return ((d.xpos[b] + R @ np.array([-P*L, 0, 0]))/L)[:2]
    def phase(T, ff, fp):
        for i in range(int(T/1e-4)):
            d.ctrl[:] = ff, fp; mujoco.mj_step(m, d)
            if trace and i % 200 == 0: tr.append((ang().copy(), d.qpos[m.jnt_qposadr[fin]]/L, d.qpos[m.jnt_qposadr[pj]]/L))
    phase(.1, 0, 1.); phase(.8, FF, 1.); out = tip(), ang()
    phase(.4, -FF, 1.); phase(1., -FF, -FP); back = tip(), ang()
    phase(.3, -FF, 1.); rel = tip()
    return dict(out=out, back=back, rel=rel, tr=tr, home=np.array([X0, Y0]))
def ideal(STOP, X0=-3.):
    p = np.array([X0 + 3*P, Y0]); a = 0
    for _ in range(3): a += np.radians(STOP); p = p + P*np.array([-np.cos(a), np.sin(a)])
    return p
if __name__ == '__main__':
    r = run(); print('ideal tip', ideal(12.).round(1), '| finger to stop: tip', r['out'][0].round(1), 'bends 0..5', r['out'][1].round(1))
    print('pressed back: tip error', (r['back'][0] - r['home']).round(2), 'bends', r['back'][1].round(1), '| after release', (r['rel'] - r['home']).round(2))
