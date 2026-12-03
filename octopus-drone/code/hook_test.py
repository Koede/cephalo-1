"""Bench: two fh4 fiddlehead tentacles crossed at right angles, pads facing, 25 mm from each root.  Both cables pulled:
do they hook each other, and what does the hook hold?   python3 hook_test.py [gap_mm] [xs_mm]"""
import sys, numpy as np, mujoco
import grab4 as G
MM = 1e-3; FH = G.FH
gap = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
xs = float(sys.argv[2]) if len(sys.argv) > 2 else 25.0
DELAY = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
xs2 = float(sys.argv[4]) if len(sys.argv) > 4 else xs
PAD = 0.019
def tent(name, cls):
    x, ten = G.tentacle_xml(name)
    return x.replace('class="tent"', f'class="{cls}"'), ten
t1, c1 = tent("t1", "tA"); t2, c2 = tent("t2", "tB")
z2 = -(2 * PAD + gap * MM)
xml = f'''<mujoco><option timestep="0.0002" integrator="implicitfast" cone="elliptic" gravity="0 0 0"/>
<default>
 <default class="tA"><geom contype="1" conaffinity="10" friction="0.9 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" priority="1"/></default>
 <default class="tB"><geom contype="2" conaffinity="5" friction="0.9 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" priority="1"/></default>
</default>
<worldbody>
 <body name="w1" pos="0 0 0"><site name="anchor_t1" pos="-0.004 0 {-(FH["h0"]-1)*MM}"/>{t1}</body>
 <body name="w2" pos="{xs*MM} {-xs2*MM} {z2}" xyaxes="0 1 0 1 0 0">
   <joint name="s0" type="slide" axis="1 0 0" damping="4"/><joint name="s1" type="slide" axis="0 1 0" damping="4"/><joint name="s2" type="slide" axis="0 0 1" damping="4"/>
   <joint name="r0" type="hinge" axis="1 0 0" damping="0.05" stiffness="30"/><joint name="r1" type="hinge" axis="0 1 0" damping="0.05" stiffness="30"/><joint name="r2" type="hinge" axis="0 0 1" damping="0.05" stiffness="30"/>
   <inertial pos="0 0 0" mass="0.25" diaginertia="2e-4 2e-4 2e-4"/>
   <site name="anchor_t2" pos="-0.004 0 {-(FH["h0"]-1)*MM}"/>{t2}</body>
</worldbody>
<tendon>{c1}{c2}</tendon>
<actuator><position joint="s0" kp="800" kv="40" forcerange="-6 6"/><position joint="s1" kp="800" kv="40" forcerange="-6 6"/><position joint="s2" kp="800" kv="40" forcerange="-6 6"/><motor name="p1" tendon="t1cable" gear="-1" ctrlrange="0 100" ctrllimited="true"/><motor name="p2" tendon="t2cable" gear="-1" ctrlrange="0 100" ctrllimited="true"/></actuator>
</mujoco>'''
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
b2 = m.body("w2").id
QI = [m.joint(n).qposadr[0] for n in ('s0','s1','s2','r0','r1','r2')]
cq = {n: [m.joint(f"{n}j{i}").qposadr[0] for i in range(1, FH["N"])] for n in ("t1", "t2")}
def run(T, F=np.zeros(3), M=np.zeros(3), ten=100.0):
    n = int(T / 0.0002)
    for k in range(n):
        tt = d.time
        for a, dl in ((3, 0.0), (4, DELAY)):
            tgt = ten if tt >= dl or ten == 0 else 0.0
            d.ctrl[a] = min(tgt, d.ctrl[a] + 100 * 0.0002) if tgt > d.ctrl[a] else max(tgt, d.ctrl[a] - 250 * 0.0002)
        d.xfrc_applied[b2, :3] = F * min(1.0, k / (0.3 * n)); d.xfrc_applied[b2, 3:] = M * min(1.0, k / (0.3 * n))
        mujoco.mj_step(m, d)
    return d.qpos[QI].copy()
q0 = run(2.0 + DELAY)
print("curl deg", {n: round(float(np.degrees(sum(d.qpos[a] for a in cq[n])))) for n in cq}, "w2 moved mm", (q0[:3] * 1e3).round(1), "rot deg", np.degrees(q0[3:]).round(1), "contacts", d.ncon)
# world axes: w2 slides are in w2's frame: s0 = world y, s1 = world x, s2 = world -z
for name, F in (("apart 5 N", (0, 0, 5)), ("apart 10 N", (0, 0, 10)), ("apart 20 N", (0, 0, 20)), ("along t1 +5", (0, 5, 0)), ("along t1 -5", (0, -5, 0)), ("along t2 +5", (5, 0, 0)), ("along t2 -5", (-5, 0, 0)),
                ("along t1 +10", (0, 10, 0)), ("along t2 +10", (10, 0, 0)), ("along t1 -10", (0, -10, 0)), ("along t2 -10", (-10, 0, 0))):
    Fw = np.array([F[1], F[0], -F[2]])       # (s0,s1,s2) -> world
    q = run(1.2, Fw)
    print(f"{name:14s} shift mm {((q[:3]-q0[:3])*1e3).round(1)}  rot {np.degrees(q[3:]-q0[3:]).round(1)}")
    run(0.6)
for name, M in (("twist z 0.2 Nm", (0, 0, 0.2)), ("twist z -0.2", (0, 0, -0.2))):
    q = run(1.2, M=np.array(M)); print(f"{name:14s} shift mm {((q[:3]-q0[:3])*1e3).round(1)}  rot {np.degrees(q[3:]-q0[3:]).round(1)}"); run(0.6)
q = run(1.5, ten=0.0)
print("released: curl", {n: round(float(np.degrees(sum(d.qpos[a] for a in cq[n])))) for n in cq})
q = run(1.0, np.array([0, 0, 1.0]), ten=0.0); print("after release, 1 N apart: shift mm", ((q[:3]-q0[:3])*1e3).round(1))

def snap(fn):
    import mesh3d as M3
    sc = M3.Scene()
    for g in range(m.ngeom):
        if m.geom_type[g] != 6: continue
        nm = m.body(m.geom_bodyid[g]).name
        sc.add(M3.box(d.geom_xpos[g] + np.array([0, 0, 0.15]), d.geom_xmat[g].reshape(3, 3), m.geom_size[g]), (0.93, 0.60, 0.25) if nm.startswith("t1") else (0.30, 0.55, 0.85))
    c = np.array([0.02, -0.01, 0.13])
    ims = [sc.render(M3.Camera(c + 0.22 * np.array(e), c, 40, 640, 480), tile=0.05) for e in ((1, -1, 0.5), (-1, -1, 0.4), (0.3, 1, 0.6), (0.2, -0.3, -1.0))]
    from PIL import Image
    im = Image.new("RGB", (1280, 960))
    for k, i in enumerate(ims): im.paste(i, (640 * (k % 2), 480 * (k // 2)))
    im.save(fn)
if len(sys.argv) > 5:
    d.ctrl[:] = 0; mujoco.mj_resetData(m, d); run(2.0 + DELAY); snap(sys.argv[5])
