"""Smoke test of the Cephalo-0 body MuJoCo fragment.   python3 mjcf/smoke_test.py   (from body/ or anywhere)
Compiles the free and the fixed fragment, counts the degrees of freedom, checks that every DOF is a real joint (no mocap, no weld
to a scripted pose), steps with gravity at rest with the lock pins engaged, and compares mass and centre of mass with the CAD list.
Prints PASS / FAIL lines, exits 1 on any FAIL.
"""
import os, sys, json, math
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
BODY = os.path.dirname(HERE)
sys.path.insert(0, BODY)
LINES = []

def chk(name, ok, detail=""):
    LINES.append(("PASS  " if ok else "FAIL  ") + name + ("  " + detail if detail else ""))
    print(LINES[-1])

EXPECT_JOINTS = {"Ffree": "free", "hingeA": "hinge", "hingeB": "hinge", "slideX": "slide", "slideY": "slide",
                 "hingeCX": "hinge", "hingeCY": "hinge", "slideLA": "slide", "slideLB": "slide"}
EXPECT_ACT = ["motorA", "motorB", "servoX", "servoY", "pullA", "pullB"]
JT = {int(mujoco.mjtJoint.mjJNT_FREE): "free", int(mujoco.mjtJoint.mjJNT_HINGE): "hinge", int(mujoco.mjtJoint.mjJNT_SLIDE): "slide", int(mujoco.mjtJoint.mjJNT_BALL): "ball"}

def main():
    for fixed in (False, True):
        fn = os.path.join(HERE, "cephalo0_body_fixed.xml" if fixed else "cephalo0_body.xml")
        tag = "fixed" if fixed else "free"
        try:
            m = mujoco.MjModel.from_xml_path(fn)
        except Exception as e:
            chk(f"{tag}: compiles", False, str(e)[:200]); continue
        d = mujoco.MjData(m)
        chk(f"{tag}: compiles", True, f"nbody {m.nbody}, ngeom {m.ngeom}, nmesh {m.nmesh}, timestep {m.opt.timestep*1e3:.2f} ms")
        joints = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): JT[int(m.jnt_type[j])] for j in range(m.njnt)}
        want = {k: v for k, v in EXPECT_JOINTS.items() if not (fixed and k == "Ffree")}
        chk(f"{tag}: joints are the real constraints {sorted(want)}", joints == want, f"found {joints}")
        chk(f"{tag}: degrees of freedom nv = {6 * (not fixed) + 8}", m.nv == 6 * (not fixed) + 8, f"nv {m.nv}, nq {m.nq}, nu {m.nu}")
        acts = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(m.nu)]
        chk(f"{tag}: actuators {EXPECT_ACT}", acts == EXPECT_ACT, f"found {acts}")
        chk(f"{tag}: no mocap bodies, no equality constraints (nothing is posed by script)", m.nmocap == 0 and m.neq == 0, f"nmocap {m.nmocap}, neq {m.neq}")
        # mass and CG against the CAD list
        sys.path.insert(0, BODY)
        import body_mjcf as BM
        info = None
        if not fixed:
            tab = json.load(open(os.path.join(BODY, "out", "parts_table.json")))
            import body_design as BD
            ML = json.load(open(os.path.join(BODY, "out", "body_mass_loop.json"))); ball = ML["ballast_g"]
            bz = -79.0 if ML["ballast_side"] == "A" else -21.0              # the ballast sits on the blade tips of arms 0, 2 (A) or 1, 3 (B), split in two: the pair is on the axis
            M = sum(r["mass_g"] for r in tab) + ball
            cg = (sum(np.array(r["com_mm"]) * r["mass_g"] for r in tab) + np.array([0, 0, bz]) * ball) / M
            mj_M = float(m.body_subtreemass[1]) * 1e3
            mujoco.mj_forward(m, d)
            mj_cg = d.subtree_com[1] * 1e3
            chk(f"{tag}: total mass equals the CAD list (parts incl. the real rev 5 arm lumps + ballast)", abs(mj_M - M) < 1.0, f"MJCF {mj_M:.1f} g, list {M:.1f} g")
            chk(f"{tag}: centre of mass equals the CAD list within 0.5 mm", np.linalg.norm(mj_cg - cg) < 0.5, f"MJCF {np.round(mj_cg,2)} mm, list {np.round(cg,2)} mm")
        # rest test: controls zero (locks engaged by the spring), 0.5 s.  The free body has no support, so gravity is off for it; the fixed one keeps gravity.
        mujoco.mj_resetData(m, d)
        if not fixed: m.opt.gravity[:] = 0.0
        hA = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "hingeA")]
        hB = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "hingeB")]
        for _ in range(int(0.5 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        ok = np.all(np.isfinite(d.qpos)) and np.all(np.isfinite(d.qvel))
        chk(f"{tag}: 0.5 s at rest is finite", bool(ok), f"max |qvel| {np.abs(d.qvel).max():.3g}")
        if fixed:
            chk(f"{tag}: rotors held by the engaged locks at rest (|angle| < 0.01 deg)", abs(math.degrees(d.qpos[hA])) < 0.01 and abs(math.degrees(d.qpos[hB])) < 0.01,
                f"A {math.degrees(d.qpos[hA]):.4f} deg, B {math.degrees(d.qpos[hB]):.4f} deg")
            sx = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "slideX")]
            sy = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "slideY")]
            chk(f"{tag}: steering slides stay at zero with servos at zero (|x| < 0.2 mm)", abs(d.qpos[sx]) < 2e-4 and abs(d.qpos[sy]) < 2e-4,
                f"X' {d.qpos[sx]*1e3:.3f} mm, Y' {d.qpos[sy]*1e3:.3f} mm")
    npass = sum(1 for l in LINES if l.startswith("PASS")); nfail = sum(1 for l in LINES if l.startswith("FAIL"))
    print(f"\nsmoke test: {npass} PASS, {nfail} FAIL  (mujoco {mujoco.__version__})")
    sys.exit(1 if nfail else 0)

if __name__ == "__main__":
    main()
