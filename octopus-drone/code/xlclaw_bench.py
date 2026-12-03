"""Bench: two XL claw-props (xlclaw.py) face to face, both close.  Index error, rotor free or held, hold torque.
python3 xlclaw_bench.py [index_deg=60] [rotor free 0/1] [hold frac] [png]  -> one line per load case
python3 xlclaw_bench.py sweep  -> xlclaw_bench.json (index 30..90 deg x rotor held/free)"""
import sys, json, numpy as np, mujoco
import xlclaw as CL
GAP0 = 0.085


def build(index, free):
    bA, tA, aA = CL.claw_xml("A", "cA", free); bB, tB, aB = CL.claw_xml("B", "cB", free)
    cc = 'friction="0.6 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" margin="0.0002"'
    xml = f'''<mujoco><option timestep="0.0002" integrator="implicitfast" cone="elliptic" gravity="0 0 0"/>
<default><default class="cA"><geom contype="1" conaffinity="2" {cc}/></default><default class="cB"><geom contype="2" conaffinity="1" {cc}/></default></default>
<worldbody>
 <body name="pA" pos="0 0 0" quat="0 1 0 0">{bA}</body>
 <body name="pB" pos="0 0 {-GAP0}" euler="0 0 {index}">
  <joint name="s0" type="slide" axis="1 0 0" damping="4"/><joint name="s1" type="slide" axis="0 1 0" damping="4"/><joint name="s2" type="slide" axis="0 0 1" damping="4"/>
  <joint name="r0" type="hinge" axis="1 0 0" damping="0.05" stiffness="30"/><joint name="r1" type="hinge" axis="0 1 0" damping="0.05" stiffness="30"/><joint name="r2" type="hinge" axis="0 0 1" damping="0.05" stiffness="30"/>
  <inertial pos="0 0 -0.03" mass="0.3" diaginertia="3e-4 3e-4 3e-4"/>{bB}</body>
</worldbody><tendon>{tA}{tB}</tendon>
<actuator>{aA}{aB}<position name="m0" joint="s0" kp="800" kv="40" forcerange="-6 6"/><position name="m1" joint="s1" kp="800" kv="40" forcerange="-6 6"/><position name="m2" joint="s2" kp="800" kv="40" forcerange="-6 6" ctrlrange="-1 1"/></actuator></mujoco>'''
    return mujoco.MjModel.from_xml_string(xml)


def bench(index=60.0, free=False, hold=0.6, png=None, gap=0.0275, verbose=True, U0=0.2):
    m = build(index, free); d = mujoco.MjData(m)
    A, B = CL.Claw(m, "A"), CL.Claw(m, "B")
    A.init(m, d); B.init(m, d); mujoco.mj_forward(m, d); A.set_cables(m, d); B.set_cables(m, d)
    QI = [m.joint(n).qposadr[0] for n in ("s0", "s1", "s2", "r0", "r1", "r2")]; b2 = m.body("pB").id; m2 = m.actuator("m2").id
    rot = [m.joint(n).qposadr[0] for n in ("Arot", "Brot")] if free else []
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
    run(0.5, u=U0); run(1.0, z=GAP0 - gap); run(0.8, u=1.0); q0 = run(0.4, fr=hold)
    ra, ka = A.angles(d); rb, kb = B.angles(d)
    rotd = [round(float(np.degrees(d.qpos[a])), 1) for a in rot]
    idx_now = index + (rotd[1] + rotd[0] if free else 0.0)            # A's rotor is mirrored (pod turned over): A's turn adds
    res = dict(index=index, free=free, hold=hold, roots_A=round(np.mean(ra)), knuckles_A=round(np.mean(ka)), roots_B=round(np.mean(rb)), knuckles_B=round(np.mean(kb)),
               rotor_turn_deg=rotd, index_after=round(((idx_now - 60) + 60) % 120, 1), gap_mm=round((GAP0 - q0[2]) * 1e3, 1), contacts=int(d.ncon))
    empty = max(np.mean(ra), np.mean(rb)) > 82
    res["clasped"] = bool(not empty and min(np.mean(ka), np.mean(kb)) > 50)
    if png:
        snap(m, d, png)
    if not res["clasped"]:
        if verbose: print(json.dumps(res))
        return res
    tests = {}
    for name, F, M in (("side10", (10, 0, 0), 0), ("side10y", (0, 10, 0), 0), ("twist0.3", (0, 0, 0), (0, 0, 0.3)), ("tilt0.3", (0, 0, 0), (0.3, 0, 0))):
        q = run(1.0, F=np.array(F, float), M=np.array(M if M else (0, 0, 0), float))
        tests[name] = [round(float(np.linalg.norm(q[:3] - q0[:3]) * 1e3), 1), round(float(np.degrees(np.abs(q[3:] - q0[3:]).max())), 2)]
        run(0.5)
    pull = None
    for Fp in (5, 10, 15, 20, 25, 30, 40):                         # pull apart in steps, 1 s each
        q = run(1.0, F=np.array([0, 0, -float(Fp)]))
        if (q0[2] - q[2]) > 0.005:
            pull = Fp; break
        run(0.3)
    res["loads_mm_deg"] = tests; res["lets_go_at_N"] = pull if pull else ">40"
    run(1.0, u=0.0, fr=1.0); q = run(1.0, z=0.0)
    res["opens_and_separates"] = bool((GAP0 - q[2]) > 0.07 and max(A.angles(d)[0] + B.angles(d)[0]) < 10)
    if verbose: print(json.dumps(res))
    return res


def snap(m, d, png):
    import mesh3d as M3
    from PIL import Image
    MS = CL.meshes(); sc = M3.Scene()
    for b in range(1, m.nbody):
        nm = m.body(b).name; col = (0.95, 0.62, 0.25) if nm.startswith("A") or nm == "pA" else (0.32, 0.58, 0.88)
        key = "prox" if "prox" in nm else "dist" if "dist" in nm else "rotor" if nm.endswith("rotor") else "slider" if nm.endswith("slider") else None
        R = d.xmat[b].reshape(3, 3); p = d.xpos[b] + np.array([0, 0, 0.2])
        if key:
            sc.add(M3.xf(MS[key], R, p), col if key in ("prox", "dist") else tuple(0.55 * c for c in col))
        if nm in ("pA", "pB"):
            sc.add(M3.xf(MS["stator"], R, p), (0.16, 0.17, 0.19))
    c = np.array([0, 0, 0.2 - 0.0135])
    ims = [sc.render(M3.Camera(c + 0.24 * np.array(e) / np.linalg.norm(e), c, 40, 640, 480), tile=0.05) for e in ((1, -1, 0.35), (-1, -0.3, 0.05), (0.3, 1, -0.5), (0.05, -0.1, 1.0))]
    im = Image.new("RGB", (1280, 960))
    for k, i in enumerate(ims): im.paste(i, (640 * (k % 2), 480 * (k // 2)))
    im.save(png)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "sweep":
        rows = [bench(i, f, 0.6, verbose=True) for f in (False, True) for i in (60, 50, 40, 30)]
        json.dump(rows, open("xlclaw_bench.json", "w"), indent=1)
    else:
        a = sys.argv[1:] + [None] * 4
        bench(float(a[0] or 60), bool(int(a[1] or 0)), float(a[2] or 0.6), a[3])
