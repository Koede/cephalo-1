"""Bench: two XL claw-props face to face (60 deg apart so the fingers interleave), both close: do they hold each other?
python3 claw_test.py [gap_mm between hub mid-planes] [u_pre] [png]"""
import sys, numpy as np, mujoco
import claw as CL
gap = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
u_pre = float(sys.argv[2]) if len(sys.argv) > 2 else 0.35
png = sys.argv[3] if len(sys.argv) > 3 else None
GAP0 = 0.085
bA, tA, aA = CL.claw_xml("A", "cA"); bB, tB, aB = CL.claw_xml("B", "cB")
cc = 'friction="0.6 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" margin="0.0002"'
xml = f'''<mujoco><option timestep="0.0002" integrator="implicitfast" cone="elliptic" gravity="0 0 0"/>
<default><default class="cA"><geom contype="1" conaffinity="2" {cc}/></default><default class="cB"><geom contype="2" conaffinity="1" {cc}/></default></default>
<worldbody>
 <body name="pA" pos="0 0 0" quat="0 1 0 0">{bA}</body>
 <body name="pB" pos="0 0 {-GAP0}" euler="0 0 60">
  <joint name="s0" type="slide" axis="1 0 0" damping="4"/><joint name="s1" type="slide" axis="0 1 0" damping="4"/><joint name="s2" type="slide" axis="0 0 1" damping="4"/>
  <joint name="r0" type="hinge" axis="1 0 0" damping="0.05" stiffness="30"/><joint name="r1" type="hinge" axis="0 1 0" damping="0.05" stiffness="30"/><joint name="r2" type="hinge" axis="0 0 1" damping="0.05" stiffness="30"/>
  <inertial pos="0 0 -0.03" mass="0.3" diaginertia="3e-4 3e-4 3e-4"/>{bB}</body>
</worldbody><tendon>{tA}{tB}</tendon>
<actuator>{aA}{aB}<position name="m0" joint="s0" kp="800" kv="40" forcerange="-6 6"/><position name="m1" joint="s1" kp="800" kv="40" forcerange="-6 6"/><position name="m2" joint="s2" kp="800" kv="40" forcerange="-6 6" ctrlrange="-1 1"/></actuator></mujoco>'''
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
A, B = CL.Claw(m, "A"), CL.Claw(m, "B")
A.init(m, d); B.init(m, d); mujoco.mj_forward(m, d); A.set_cables(m, d); B.set_cables(m, d)
QI = [m.joint(n).qposadr[0] for n in ("s0", "s1", "s2", "r0", "r1", "r2")]; b2 = m.body("pB").id; m2 = m.actuator("m2").id
st = dict(u=0.0, fr=1.0, z=0.0)
def run(T, u=None, fr=None, z=None, F=np.zeros(3), M=np.zeros(3)):
    n = int(T / 0.0002); u0, f0, z0 = st["u"], st["fr"], st["z"]
    for k in range(n):
        s = min(1.0, k / (0.6 * n))
        if u is not None: st["u"] = u0 + (u - u0) * s
        if fr is not None: st["fr"] = f0 + (fr - f0) * s
        if z is not None: st["z"] = z0 + (z - z0) * s
        A.cmd(m, d, st["u"], st["fr"]); B.cmd(m, d, st["u"], st["fr"]); d.ctrl[m2] = st["z"]
        A.tape(d); B.tape(d)
        d.xfrc_applied[b2, :3] = F * s; d.xfrc_applied[b2, 3:] = M * s
        mujoco.mj_step(m, d)
    return d.qpos[QI].copy()
def ang(c): r, k = c.angles(d); return f"root {np.round(r,0)} knuckle {np.round(k,0)}"
run(0.5, u=u_pre); print("pre-fold: A", ang(A))
run(1.0, z=GAP0 - gap * 1e-3); print("together: gap", round((GAP0 - d.qpos[QI[2]]) * 1e3, 1), "A", ang(A), "| B", ang(B))
run(0.8, u=1.0); q0 = run(0.4, fr=0.6)
print("closed: A", ang(A), "| B", ang(B), "| slider A", round(-d.qpos[A.js] / (CL.SKIRT["travel"] * CL.MM), 2), "B", round(-d.qpos[B.js] / (CL.SKIRT["travel"] * CL.MM), 2), "gap", round((GAP0 - q0[2]) * 1e3, 1), "contacts", d.ncon)
if png:
    import mesh3d as M3
    from PIL import Image
    sc = M3.Scene()
    for g in range(m.ngeom):
        nm = m.body(m.geom_bodyid[g]).name; col = (0.93, 0.60, 0.25) if nm.startswith(("A", "pA")) else (0.30, 0.55, 0.85)
        p = d.geom_xpos[g] + np.array([0, 0, 0.2]); R = d.geom_xmat[g].reshape(3, 3); sz = m.geom_size[g]
        if m.geom_type[g] == 6: sc.add(M3.box(p, R, sz), col)
        elif m.geom_type[g] == 5: sc.add(M3.tube(np.array([p - R[:, 2] * sz[1], p + R[:, 2] * sz[1]]), sz[0], 24), tuple(0.7 * c for c in col), 0.5)
    c = np.array([0, 0, 0.2 - 0.02])
    ims = [sc.render(M3.Camera(c + 0.30 * np.array(e) / np.linalg.norm(e), c, 40, 640, 480), tile=0.05) for e in ((1, -1, 0.3), (-1, -0.3, 0.1), (0.3, 1, -0.5), (0.2, -0.3, 1.0))]
    im = Image.new("RGB", (1280, 960))
    for k, i in enumerate(ims): im.paste(i, (640 * (k % 2), 480 * (k // 2)))
    im.save(png)
for name, F, M in (("side x 5", (5, 0, 0), 0), ("side x 10", (10, 0, 0), 0), ("side y 10", (0, 10, 0), 0), ("side y -10", (0, -10, 0), 0), ("twist 0.2 Nm", (0, 0, 0), (0, 0, 0.2)), ("twist -0.2", (0, 0, 0), (0, 0, -0.2)),
                   ("tilt 0.2 Nm", (0, 0, 0), (0.2, 0, 0)), ("push 10 N", (0, 0, 10), 0), ("apart 5 N", (0, 0, -5), 0), ("apart 10 N", (0, 0, -10), 0), ("apart 15 N", (0, 0, -15), 0)):
    q = run(1.0, F=np.array(F, float), M=np.array(M if M else (0, 0, 0), float))
    print(f"{name:13s} shift mm {((q[:3]-q0[:3])*1e3).round(1)}  rot deg {np.degrees(q[3:]-q0[3:]).round(1)}"); run(0.5)
run(1.0, u=0.0, fr=1.0); q = run(1.0, z=0.0)
print("released: A", ang(A), "| B", ang(B), "| gap back to", round((GAP0 - q[2]) * 1e3, 1), "mm")
