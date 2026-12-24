"""Does a 2x2 brick held by the bricklayer's foot find its four studs when it comes down in the wrong place? MuJoCo, real sizes (mm, g, ms -> N).
The brick is lowered with a light force while the foot draws a small spiral; as soon as the ram's sensor feels it drop, the spiral stops.
Studs and brick have 0.04 mm of clearance here (the real joint clamps; that force is not part of this test) and sharp edges (real ones are slightly round).
usage: python3 stud_find.py [N]"""
import sys, numpy as np, mujoco
RS, HS, PIT = 2.36, 1.7, 8.0; IN, OUT, RT, HB = 6.4, 7.9, 3.21, 9.6            # stud, pitch; brick: inner / outer half width, tube, height
def run(dx, dz, yaw, tilt, mu, k, F, amp, T=2200.0, dt=0.05):
    studs = ''.join(f'<geom type="cylinder" size="{RS} {HS/2}" pos="{sx*PIT/2} {sz*PIT/2} {HS/2}"/>' for sx in (-1, 1) for sz in (-1, 1)); w = (OUT - IN)/2; m = (OUT + IN)/2
    walls = f'<geom type="box" size="{w} {OUT} {HB/2}" pos="{m} 0 0"/><geom type="box" size="{w} {OUT} {HB/2}" pos="{-m} 0 0"/><geom type="box" size="{IN} {w} {HB/2}" pos="0 {m} 0"/><geom type="box" size="{IN} {w} {HB/2}" pos="0 {-m} 0"/><geom type="cylinder" size="{RT} {HB/2}"/>'
    x = f'''<mujoco><compiler angle="radian"/><option timestep="{dt}" gravity="0 0 0" integrator="implicitfast" cone="elliptic"/><default><geom density="0" friction="{mu} 0 0" solref="0.2 1"/></default>
    <worldbody><geom type="box" size="20 20 1" pos="0 0 -1"/>{studs}
    <body name="f" mocap="true" pos="{dx} {dz} 0"/>
    <body name="b" pos="0 0 {HS + HB/2 + .3}" euler="0 0 {yaw}"><inertial pos="0 0 0" mass="3" diaginertia="40 40 40"/>
      <joint name="x" type="slide" axis="1 0 0" stiffness="{k}" damping="0.3"/><joint name="z" type="slide" axis="0 1 0" stiffness="{k}" damping="0.3"/><joint name="v" type="slide" axis="0 0 1" damping="0.5"/>
      <joint name="a" type="hinge" axis="1 0 0" stiffness="30" damping="20" springref="{tilt}"/><joint name="c" type="hinge" axis="0 1 0" stiffness="30" damping="20" springref="{tilt}"/><joint name="y" type="hinge" axis="0 0 1" stiffness="60" damping="20"/>{walls}</body></worldbody>
    <actuator><motor joint="v"/><motor joint="x"/><motor joint="z"/></actuator></mujoco>'''
    M = mujoco.MjModel.from_xml_string(x); d = mujoco.MjData(M); d.qpos[:2] = dx, dz; t = 0; v0 = HS + .3; drop = None
    while t < T:
        s = min(max(t - 150, 0)/1600, 1); r = amp*np.sqrt(s) if drop is None else 0; ph = 2*np.pi*4*np.sqrt(s)*1.5
        d.ctrl[:] = -F, k*(dx + r*np.cos(ph)), k*(dz + r*np.sin(ph)); mujoco.mj_step(M, d); t += dt
        if drop is None and d.qpos[2] < -(.3 + .5): drop = t
        if drop and t > drop + 250: break
    return d.qpos[2] < -(.3 + HS - .25), drop
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 40
    for amp in (0.0, 0.8):
        for lim in (.2, .4, .6, .8):
            rng = np.random.default_rng(5); ok = 0; tt = []
            for i in range(N):
                a = rng.uniform(0, 2*np.pi); r = lim*np.sqrt(rng.uniform(.3, 1))
                g, t = run(r*np.cos(a), r*np.sin(a), rng.uniform(-.015, .015), rng.uniform(-.02, .02), rng.uniform(.15, .3), rng.uniform(.8, 2.5), rng.uniform(.8, 1.5), amp); ok += bool(g); tt += [t] if t else []
            print(f'{"spiral 0.8 mm" if amp else "straight down"}, up to {lim} mm off: {ok}/{N} on the studs' + (f', after {np.median(tt)/1000:.1f} s (slowest {max(tt)/1000:.1f})' if tt else ''), flush=True)
