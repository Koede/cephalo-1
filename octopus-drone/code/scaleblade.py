"""Scale-Blade claw-prop ("one organ"): each of the 3 blades of a 7.5 in prop is a segmented finger.
Single source of truth for its geometry, flight-load checks and the MuJoCo shovel-handle bench.

Blade = one flat spring-steel spine strip (blue-tempered 1095 shim, 12.7 mm wide) in a slot just inside the BACK face,
carrying printed airfoil "scales".  Between scales the spine is free for G mm (flexure joint); the scales butt against
each other behind the spine (hard stop at straight) and have a V relief on the FRONT face that closes at TH_MAX (curl
stop).  Front face = grip face (thrust side of the puller prop), covered by a thin TPU skin with ridges.
Flight lock: the centre of mass of everything outboard of a joint sits in front of the butt line (offset c), so
centrifugal force F presses the joint shut with moment F*c against the thrust moment Ma.  Lock ratio F*c/Ma is the same
at every rpm and needs no precone.  The root flap pin sits behind the blade line for the same reason.
Grip: motor stopped, one Dyneema tendon per finger runs along the front face over guide fences (taller at the root),
pulled by a servo through an equalising (tilting) slider.  Root folds, then the joints curl base-first around the object.
Frames: finger frame X = span, Y = chord, Z = pod axis (+Z = thrust = fold/grip side).  mm in geometry, SI in the sim.
Usage: python3 scaleblade.py loads | bench [design]
"""
import sys
import json
import numpy as np
import mujoco
import shovel_bench as B

MM = 1e-3
P = dict(
    R_TIP=127.0, R_PIN=20.0,                      # 10 in; root = vertical lag pin (folding-prop pivot) at r 20, just outside the 34 mm motor bell
    PITCH=12.0, JOINT_K=0.08,                     # blade pitch set by the root grip (deg); joint return stiffness from the TPU belly band (N m/rad, est.)
    NB=4, AZ=[45.0, 135.0, 225.0, 315.0],         # four blades
    # lag swing when stopped (deg): pair A (blades 0, 3) lies along +x toed in 4 deg, pair B (1, 2) along -x toed out 12 deg,
    # so the four fingers interleave B-A-A-B along a handle instead of meeting tip to tip
    LAGS=[-49.0, 33.0, -33.0, 49.0], LAG_SPRING=0.02,
    JOINTS=[30.5 + 9.5 * i for i in range(10)],    # knuckle pin centres (mm radius)
    G=4.5, TH_MAX=36.0,                           # free spine length per joint, curl stop
    SPINE_T=0.05, SPINE_W=12.7, SPINE_N=6,        # 6 loose layers of 0.002 in x 1/2 in spring-steel shim strip
    SPINE_IN=1.6,                                 # knuckle pin axis height above the back face
    CHORD=(18.0, 12.0), THICK=(4.4, 3.2),         # root -> tip
    FENCE=(4.0, 2.0),                             # (old: tendon posts above the front face; replaced by PAD_H)
    PAD_H=(3.0, 2.0),                             # soft TPU finger pads, height above the printed front face, root -> tip; the cord lies in a groove 0.5 mm below the pad top
    POST_R=9.0, POST_Z=9.0,                       # tendon pulley post on the palm cap
    HUB_R=20.0,
    T_FINGER=80.0,                                # closing tension per finger (N); the servos then hold position
    RAIL_X=7.0, RAIL_L=16.0, RAIL_Z=11.0, RAIL_R=2.0,   # palm saddle: two TPU-sleeved rails across the hub, parallel to the handle
    MU_PAD=0.9, ROOT_SPRING=0.004,                # TPU skin friction (est.); root return spring N m (est.)
    T_MAX=26.5, CT=0.12, RHO_PRINT=1300.0, FILL=0.60, PAD_G=0.012,   # XL thrust (est.), PA-CF scales, TPU skin g per scale
)
E_ST, UTS_ST = 200e9, 1700e6                      # blue-tempered 1095 (est. UTS)


def chord(r, p=P):
    return np.interp(r, [p["R_PIN"], p["R_TIP"]], p["CHORD"])


def thick(r, p=P):
    return np.interp(r, [p["R_PIN"], p["R_TIP"]], p["THICK"])


def segments(p=P):
    """Rigid pieces: root block then one scale per joint.  Each: r0, r1 (span), pivot radius of its inboard joint."""
    J = p["JOINTS"]
    edges = [p["R_PIN"]] + J + [p["R_TIP"]]
    return [dict(i=i, r0=edges[i], r1=edges[i + 1], rm=0.5 * (edges[i] + edges[i + 1])) for i in range(len(edges) - 1)]


def seg_mass(s, p=P):
    L = s["r1"] - s["r0"]
    c, t = chord(s["rm"], p), thick(s["rm"], p)
    m_print = p["RHO_PRINT"] * p["FILL"] * 0.72 * c * t * L * 1e-9          # 0.72 = airfoil area / (c t)
    m_steel = 7850 * p["SPINE_N"] * p["SPINE_T"] * p["SPINE_W"] * L * 1e-9
    m_extra = p["PAD_G"] * 1e-3 * L + 0.03e-3                                 # TPU skin (g per mm) + fence
    zc = (m_print * (0.5 * t) + m_steel * p["SPINE_IN"] + m_extra * (t + 0.5)) / (m_print + m_steel + m_extra)
    return m_print + m_steel + m_extra, zc          # kg, CG height above the back face (mm)


def joint_k(p=P):
    """N m / rad per knuckle (TPU belly band stretching behind the pin)."""
    return p["JOINT_K"]


def loads(p=P, overspeed=1.15, verbose=True):
    D = 2 * p["R_TIP"] * MM
    n = np.sqrt(p["T_MAX"] / (p["CT"] * 1.2 * D ** 4)); rpm = n * 60 * overspeed
    w2 = (rpm * 2 * np.pi / 60) ** 2
    segs = segments(p)
    ms = [seg_mass(s, p) for s in segs]
    rg = np.linspace(p["R_PIN"], p["R_TIP"], 600); dr = rg[1] - rg[0]
    wt = chord(rg, p) * rg ** 2; wt[rg < 22] *= np.linspace(0, 1, (rg < 22).sum())
    tb = wt / (wt.sum() * dr) * (p["T_MAX"] / p["NB"]) * overspeed ** 2            # N per mm
    rows = []
    A = p["SPINE_N"] * p["SPINE_T"] * p["SPINE_W"]
    for j, rk in enumerate([p["R_PIN"]] + p["JOINTS"]):
        out = [(m, zc, s) for (m, zc), s in zip(ms, segs) if s["r0"] >= rk - 1e-6]
        F = sum(m * w2 * s["rm"] * MM for m, zc, s in out)
        # CF moment about the butt line (back face; the root pin for j = 0): each piece's F times its height above it
        z0 = 0.0
        Mc = sum(m * w2 * s["rm"] * MM * (zc - z0) for m, zc, s in out)       # N mm, presses the joint onto its stop
        Ma = (tb[rg >= rk] * (rg[rg >= rk] - rk)).sum() * dr                   # N mm, thrust moment (opens it)
        rows.append(dict(joint="lag pin" if j == 0 else f"j{j} r{rk:.0f}", F=F, Mc=Mc, Ma=Ma, lock=Mc / Ma,
                         spine_MPa=None if j == 0 else F / A, m_out_g=sum(m for m, _, _ in out) * 1e3))
    k = joint_k(p)
    bend = E_ST * p["SPINE_T"] * MM * np.radians(p["TH_MAX"]) / (2 * p["G"] * MM)
    res = dict(rpm_max=rpm / overspeed, rpm_proof=rpm, blade_g=sum(m for m, _ in ms) * 1e3, joints=rows,
               joint_k_Nmm_per_rad=k * 1e3, bend_MPa_at_stop=bend / 1e6,
               spine_SF=UTS_ST / 1e6 / max(r["spine_MPa"] for r in rows if r["spine_MPa"]),
               pin_shear_MPa_M3=rows[0]["F"] / (2 * np.pi * 1.5 ** 2), tip_speed=np.pi * D * n)
    if verbose:
        print(f"rpm at {p['T_MAX']} N: {res['rpm_max']:.0f} (proof {rpm:.0f}), tip {res['tip_speed']:.0f} m/s, blade {res['blade_g']:.2f} g")
        for r in rows:
            sp = f"{r['spine_MPa']:.0f} MPa" if r["spine_MPa"] else "-"
            print(f"  {r['joint']:9s} F {r['F']:6.0f} N  seat {r['Mc']:6.0f}  thrust {r['Ma']:6.1f} N mm  lock x{r['lock']:.1f}  spine {sp}")
        print(f"  joint stiffness {res['joint_k_Nmm_per_rad']:.1f} N mm/rad, bending at the {p['TH_MAX']} deg stop {res['bend_MPa_at_stop']:.0f} MPa, "
              f"spine SF {res['spine_SF']:.2f}, M3 root pin shear {res['pin_shear_MPa_M3']:.0f} MPa")
    return res


# ------------------------------------------------------------------ MuJoCo bench
def v(x):
    return " ".join(f"{float(a):.6g}" for a in x)


def finger_xml(k, p):
    segs = segments(p)
    az = np.radians(p["AZ"][k])
    q = np.array([np.cos(az / 2), 0, 0, np.sin(az / 2)])
    k_j = joint_k(p)
    xml = f'<body name="f{k}" quat="{v(q)}">'
    sites = []
    close = "</body>"
    prev_piv = np.zeros(3)
    for s in segs:
        i = s["i"]
        piv = np.array([s["r0"], 0, -thick(s["r0"], p) / 2 + p["SPINE_IN"]])
        t, c, L = thick(s["rm"], p), chord(s["rm"], p), s["r1"] - s["r0"]
        if i == 0:
            lg = p["LAGS"][k]; sg = np.sign(lg)
            rng = f"0 {lg}" if sg > 0 else f"{lg} 0"
            if p.get("LAG_HOLD", False):              # spread cord latched: the blade cannot swing back toward the flight position
                rng = f"{lg - 0.5} {lg + 0.5}" if sg > 0 else f"{lg - 0.5} {lg + 0.5}"
            joint = (f'<joint name="lag{k}" type="hinge" axis="0 0 1" range="{rng}" limited="true" stiffness="{p["LAG_SPRING"]}" '
                     f'springref="{lg + sg * 57.3}" damping="2e-4" armature="1e-6" solreflimit="0.002 1"/>')
        else:
            joint = (f'<joint name="k{k}_{i}" type="hinge" axis="0 -1 0" range="0 {p["TH_MAX"]}" limited="true" stiffness="{k_j:.5g}" '
                     f'damping="3e-5" armature="1e-7" solreflimit="0.001 1"/>')
        m, zc = seg_mass(s, p)
        zf = t / 2                                    # front face (blade mid-plane at z = 0 in the finger frame)
        gz = -piv[2]                                  # geom z offset: body frame origin = pivot
        gap = 0.5 * p["G"] * 0.5 if i > 0 else 0.0    # scales are shortened at the joints (front V relief)
        x0, x1 = gap, L - (0.5 * p["G"] * 0.5 if i < len(segs) - 1 else 0.0)
        ph_ = np.interp(s["rm"], [p["R_PIN"], p["R_TIP"]], p["PAD_H"])
        h = ph_ - 0.5                                  # cord height above the printed front face
        pr = 0.45
        mrg = (t - p["SPINE_IN"] + ph_) * np.tan(np.radians(p["TH_MAX"] / 2)) + 0.2     # pad ends cut back so neighbours can curl
        px0, px1 = (mrg if i > 0 else 1.0), (L - mrg if i < len(segs) - 1 else L - 1.0)
        if i == 0:
            ph = np.radians(p["PITCH"])
            xml += f'<body name="lag{k}_b" pos="{v((piv - prev_piv) * MM)}">{joint}<inertial pos="0 0 0" mass="0.0005" diaginertia="1e-9 1e-9 1e-9"/>'
            xml += f'<body name="s{k}_{i}" pos="0 0 0" quat="{np.cos(ph / 2):.6f} {np.sin(ph / 2):.6f} 0 0">'
            close += "</body>"
            joint = ""
        else:
            xml += f'<body name="s{k}_{i}" pos="{v((piv - prev_piv) * MM)}">'
        xml += (f'{joint}'
                f'<inertial pos="{v(np.array([L / 2, 0, gz]) * MM)}" mass="{m:.5g}" diaginertia="{m * (c * c + t * t) * 1e-6 / 12:.3g} {m * (L * L + t * t) * 1e-6 / 12:.3g} {m * (L * L + c * c) * 1e-6 / 12:.3g}"/>'
                f'<geom class="fing" type="box" pos="{v(np.array([(x0 + x1) / 2, 0, gz]) * MM)}" size="{v(np.array([(x1 - x0) / 2, c / 2, t / 2]) * MM)}"/>')
        if px1 - px0 > 1.0:                           # TPU pad block with three ridges on top
            xml += (f'<geom class="pad" type="box" pos="{v(np.array([(px0 + px1) / 2, 0.05 * c, gz + zf + (ph_ - pr) / 2]) * MM)}" '
                    f'size="{v(np.array([(px1 - px0) / 2, 0.36 * c, (ph_ - pr) / 2]) * MM)}"/>')
            for yy in (-0.26 * c, 0.05 * c, 0.36 * c):
                xml += (f'<geom class="pad" type="capsule" fromto="{v(np.array([px0 + pr, yy, gz + zf + ph_ - pr]) * MM)} {v(np.array([px1 - pr, yy, gz + zf + ph_ - pr]) * MM)}" size="{pr * MM}"/>')
        ya = -0.105 * c                               # cord groove between two pad ridges
        e = 0.5 * p["G"] + 0.3
        for nm, xx in ((("a", e),) if i > 0 else ()) + (("b", L - e if i < len(segs) - 1 else L - 3.0),):
            xml += f'<site name="t{k}_{i}{nm}" pos="{v(np.array([xx, ya, gz + zf + h]) * MM)}" size="0.0005"/>'
            sites.append(f"t{k}_{i}{nm}")
        if i == len(segs) - 1:
            sites = sites[:-1]                        # anchor at the first fence of the tip scale
        prev_piv = np.array([0.0, 0, 0]) + np.array([0, 0, piv[2]]) - np.array([L, 0, 0]) * 0 - np.array([0, 0, 0])
        prev_piv = np.array([s["r0"], 0, piv[2]])
        close += "</body>"
    xml += close
    # the tendon comes up through the hollow lag pin, so it never turns the blade about that pin
    zt = thick(p["R_PIN"], p) / 2 + p["PAD_H"][0] - 0.5
    post = f'<site name="post{k}" pos="{v(np.array([p["R_PIN"] * np.cos(az), p["R_PIN"] * np.sin(az), zt]) * MM)}" size="0.0006"/>'
    hole = f'<site name="hole{k}" pos="{v(np.array([p["R_PIN"] * np.cos(az), p["R_PIN"] * np.sin(az), -6.0]) * MM)}" size="0.0006"/>'
    ten = f'<spatial name="ten{k}" width="0.0004" range="0 1" solreflimit="-250000 -150" solimplimit="0.99 0.999 0.0001"><site site="hole{k}"/><site site="post{k}"/>' + "".join(f'<site site="{s}"/>' for s in sites) + "</spatial>"
    return xml, post + hole, ten


def build(handle, yaw, p):
    h = B.HANDLES[handle]
    g, hw, hh = B.handle_xml(h, B.MU_HANDLE)
    fx, sx, tx = zip(*[finger_xml(k, p) for k in range(p["NB"])])
    Rz = np.array([[np.cos(np.radians(yaw)), -np.sin(np.radians(yaw)), 0], [np.sin(np.radians(yaw)), np.cos(np.radians(yaw)), 0], [0, 0, 1]])
    qp = np.zeros(4); mujoco.mju_mat2Quat(qp, (Rz @ np.diag([1.0, -1, -1])).ravel())
    T = p["T_FINGER"]
    xml = f'''<mujoco model="scaleblade">
  <option timestep="0.0002" integrator="implicitfast" cone="elliptic" gravity="0 0 -9.81"/>
  <default>
    <default class="fing"><geom contype="1" conaffinity="3" friction="0.5 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" rgba=".93 .93 .9 1"/></default>
    <default class="pad"><geom contype="1" conaffinity="3" friction="{p['MU_PAD']} 0.005 0.0001" priority="1" solref="0.003 1" solimp="0.95 0.99 0.0005" rgba=".85 .45 .55 1"/></default>
    <default class="rail"><geom contype="4" conaffinity="2" friction="{p.get('MU_RAIL', 0.45)} 0.005 0.0001" priority="2" solref="0.003 1" solimp="0.95 0.99 0.0005" rgba=".2 .55 .85 1"/></default>
    <default class="obj"><geom contype="2" conaffinity="1" friction="{B.MU_HANDLE} 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" rgba=".2 .7 .35 1"/></default>
  </default>
  <worldbody>
    <body name="object" pos="0 0 {hh}"><freejoint/>{g}</body>
    <body name="pod" mocap="true" pos="0 0 0.3" quat="{v(qp)}">
      <geom class="rail" type="cylinder" size="{16.5 * MM} {4.6 * MM}" pos="0 0 0"/>
      <geom class="rail" type="cylinder" size="{5 * MM} {3 * MM}" pos="0 0 {7.5 * MM}"/>
      <geom name="rail0" class="rail" type="capsule" fromto="{p['RAIL_X'] * MM} {-p['RAIL_L'] * MM} {p['RAIL_Z'] * MM} {p['RAIL_X'] * MM} {p['RAIL_L'] * MM} {p['RAIL_Z'] * MM}" size="{p['RAIL_R'] * MM}"/>
      <geom name="rail1" class="rail" type="capsule" fromto="{-p['RAIL_X'] * MM} {-p['RAIL_L'] * MM} {p['RAIL_Z'] * MM} {-p['RAIL_X'] * MM} {p['RAIL_L'] * MM} {p['RAIL_Z'] * MM}" size="{p['RAIL_R'] * MM}"/>
      <geom type="cylinder" size="{16.5 * MM} {9 * MM}" pos="0 0 {-12 * MM}" contype="0" conaffinity="0" rgba=".16 .16 .18 1"/>
      {"".join(sx)}
      {"".join(fx)}
    </body>
  </worldbody>
  <equality><weld name="holder" body1="object" solref="{p.get('HOLDER_TC', 0.08)} 1"/></equality>
  <tendon>{"".join(tx)}</tendon>
  <actuator>{"".join(f'<motor name="m{k}" tendon="ten{k}" gear="-1" ctrlrange="0 {T}" ctrllimited="true"/>' for k in range(p["NB"]))}</actuator>
</mujoco>'''
    return xml, hw, hh


CASES = ["pull", "lift", "side", "slide", "roll", "pitch"]


def run_case(handle, yaw, case, p=P, dx=0.0, record=False, hook=None):
    xml, hw, hh = build(handle, yaw, p)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    pod = m.body("pod").mocapid[0]; ob = m.body("object").id
    z_grip = 2 * hh + 0.030                                        # lower the palm saddle onto the handle
    for _ in range(200):
        d.mocap_pos[pod] = [0, dx, z_grip]
        mujoco.mj_forward(m, d)
        if d.ncon > 0:
            z_grip += 0.0006
            break
        z_grip -= 0.00025
    d.mocap_pos[pod] = [0, dx, z_grip]
    for k in range(p["NB"]):
        d.qpos[m.joint(f"lag{k}").qposadr[0]] = np.radians(p["LAGS"][k])
    TA, TB, dB = p.get("T_A", p["T_FINGER"]), p.get("T_B", p["T_FINGER"]), p.get("B_DELAY", 0.0)
    isA = np.array([lg * np.sin(np.radians(a)) < 0 for lg, a in zip(p["LAGS"], p["AZ"])])
    Tm = dict(cend=1.2, release=1.3, settle=1.7, load=2.7, end=3.1)
    dt = m.opt.timestep
    ref = None; wd = wa = 0.0; rec = []; L0 = None; dL = np.zeros(p['NB']); locked = False
    for i in range(int(Tm["end"] / dt)):
        t = i * dt
        d.ctrl[:] = np.where(isA, TA * min(1.0, t / 0.7), TB * float(np.clip((t - dB) / 0.7, 0, 1)))
        if p.get("LOCK", True) and not locked and t >= Tm["cend"]:
            locked = True                  # servos hold position: the cords cannot pay out again (Dyneema, EA ~ 250 N/mm)
            for k in range(m.ntendon):
                m.tendon_limited[k] = 1; m.tendon_range[k] = [0, d.ten_length[k] + 1e-4]
        if t >= Tm["release"]:
            d.eq_active[0] = 0
        d.xfrc_applied[ob] = 0
        if t >= Tm["settle"]:
            s = min(1, (t - Tm["settle"]) / (Tm["load"] - Tm["settle"]))
            if case == "pull":
                d.xfrc_applied[ob, 2] = -max(0.0, 12.0 * s - B.M_HANDLE * 9.81)
            elif case == "lift":
                d.xfrc_applied[ob, 2] = 12.0 * s
            elif case == "side":
                d.xfrc_applied[ob, 1] = 12.0 * s
            elif case == "slide":
                d.xfrc_applied[ob, 0] = 6.0 * s
            elif case == "roll":
                d.xfrc_applied[ob, 3] = 0.3 * s
            elif case == "pitch":
                d.xfrc_applied[ob, 4] = 1.0 * s
        mujoco.mj_step(m, d)
        if L0 is None:
            L0 = d.ten_length.copy()
        if hook is not None:
            hook(m, d, t)
        if ref is None and t >= Tm["settle"]:
            ref = (d.xpos[ob].copy(), d.xmat[ob].reshape(3, 3).copy())
            settle = np.linalg.norm(d.xpos[ob] - np.array([0, 0, hh])) * 1e3
            dL = (L0 - d.ten_length) * 1e3
        if ref is not None:
            wd = max(wd, np.linalg.norm(d.xpos[ob] - ref[0]) * 1e3)
            Rr = ref[1].T @ d.xmat[ob].reshape(3, 3)
            wa = max(wa, np.degrees(np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1))))
        if record and i % int(round(1 / 30 / dt)) == 0:
            rec.append(dict(t=t, q=d.qpos.copy(), obj=d.xpos[ob].copy(), objq=d.xquat[ob].copy(), pod=d.mocap_pos[pod].copy()))
        if wd > 60:
            break
    out = dict(handle=handle, yaw=yaw, dx=dx, case=case, ok=bool(wd < 10 and wa < 10), move_mm=round(float(wd), 1), turn_deg=round(float(wa), 1),
               settle_mm=round(float(settle), 1) if ref is not None else None, pull_mm=[round(float(x), 1) for x in dL])
    return (out, rec, m) if record else out


YAWS = [75, 90, 105]
OFFS = [-0.006, 0.0, 0.006]


def _grp(a):
    hn, y, dx, cases, p = a
    return [run_case(hn, y, c, p, dx=dx) for c in cases]


def campaign(p=P, handles=None, yaws=YAWS, offs=OFFS, cases=CASES, verbose=True):
    from multiprocessing import Pool
    rows = []
    import os
    pool = Pool(os.cpu_count())
    for hn in handles or B.HANDLES:
        line = []
        for res in pool.map(_grp, [(hn, y, dx, cases, p) for y in yaws for dx in offs]):
            rows += res
            line.append("".join("." if r["ok"] else r["case"][0].upper() for r in res))
        if verbose:
            print(f"  {hn:10s} " + " ".join(line), flush=True)
    n = sum(r["ok"] for r in rows)
    if verbose:
        print(f"  {n}/{len(rows)} pass  (groups: yaw {yaws} x offset {[int(o * 1e3) for o in offs]} mm; letters = failed Pull Lift Side sLide Roll piTch)")
    return rows, n


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "loads"
    if cmd == "loads":
        loads()
    else:
        rows, n = campaign()
        json.dump(rows, open("scaleblade_bench.json", "w"), indent=1)
