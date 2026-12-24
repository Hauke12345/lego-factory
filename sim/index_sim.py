"""Does a wagon train find its stop by feel? MuJoCo, side view of the index arm (src/dock.py): the loco has stopped a few mm off (its wheel sensor
knows no better), a wheel on the free hub motor's arm comes down between two round posts, the drive gives a few small nudges and lets go.
usage: python3 index_sim.py [N]. Random: train mass, stop error, drag of the coasting drive, wheel friction, arm force.
Prints how far from the exact spot the train ends up. Units mm, g, ms (so forces are N)."""
import sys, numpy as np, mujoco
U = 0.4
R_ROLL, R_POST, HALF, ARM = 14*U, 9*U, 20*U, 60*U
Y0 = np.sqrt((R_ROLL + R_POST)**2 - HALF**2)                     # wheel centre above post centres when it sits in the notch
def run(mass, drag, mu, F, start, nudge, T=700, dt=0.05):
    """nudge: force of the drive (N) in the to-and-fro after the arm is down; 0 = the drive just coasts"""
    x = f'''<mujoco><option timestep="{dt}" gravity="0 -0.00981 0" integrator="implicitfast" cone="elliptic" impratio="5"/><default><geom density="0" friction="{mu} 0 0" solref="0.3 1"/></default>
    <worldbody><geom type="cylinder" size="{R_POST} 2" pos="{-HALF} 0 0"/><geom type="cylinder" size="{R_POST} 2" pos="{HALF} 0 0"/>
    <body name="l"><inertial pos="0 0 0" mass="{mass}" diaginertia="1 1 1"/><joint name="x" type="slide" axis="1 0 0" frictionloss="{drag}"/>
     <body name="arm" pos="{-ARM} {Y0} 0"><inertial pos="{ARM/2} 0 0" mass="2" diaginertia="100 100 100"/><joint name="a" type="hinge" axis="0 0 1" damping="60"/>
      <body name="w" pos="{ARM} 0 0"><inertial pos="0 0 0" mass="1" diaginertia="8 8 15"/><joint name="r" type="hinge" axis="0 0 1" frictionloss="{0.05*F*2.4}"/><geom type="cylinder" size="{R_ROLL} 2"/></body></body></body></worldbody>
    <actuator><motor joint="x"/><motor joint="a"/></actuator></mujoco>'''
    m = mujoco.MjModel.from_xml_string(x); d = mujoco.MjData(m); d.qpos[0] = start; d.qpos[1] = 0.35; t = 0
    while t < T:
        d.ctrl[1] = -F*ARM; g = (t - 150)/400
        d.ctrl[0] = nudge*np.sign(np.sin(g*400*2*np.pi/80))*(1 - g) if 0 < g < 1 else 0
        mujoco.mj_step(m, d); t += dt
    return d.qpos[0]
if __name__ == '__main__':
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 60
    for off in (3, 5, 6):
        for name, mm, dr in (('build wagon + loco', (250, 330), (.1, .8)), ('supply train', (900, 1400), (.4, 1.5))):
            for nd in (0, 1):
                rng = np.random.default_rng(3); E = []
                for i in range(N):
                    drag = rng.uniform(*dr); E.append(abs(run(rng.uniform(*mm), drag, rng.uniform(.15, .3), rng.uniform(.45, .65), rng.uniform(-off, off), nd*(drag + .15))))
                E = np.array(E); ok = E < 0.8
                print(f'stopped up to {off} mm off, {name:20s} {"nudged  " if nd else "coasting"}: within 0.8 mm {ok.sum()}/{N}, median {np.median(E):.2f}, 95 % under {np.percentile(E, 95):.2f} mm', flush=True)
