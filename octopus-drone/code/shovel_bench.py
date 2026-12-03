"""Shovel-handle grasp bench for the claw-prop (MuJoCo).  "Any shovel" = the handle set below (est. dimensions of common
long-handle and D-handle shovels).  The claw (pointing down) grips a horizontal handle section side-on at several claw
yaws, then the handle is let go and loaded with what one hand carries in the shovel chore (chores4.py: up to 10 N grip
force and ~1 N m grip torque), applied one load case at a time:
  pull   12 N down (incl. weight)        pitch  1.0 N m about the horizontal axis across the shaft
  slide  6 N along the shaft              roll   0.3 N m about the shaft axis
Pass = handle moves < 10 mm and turns < 10 deg at full load.
Usage: python3 shovel_bench.py [design] [--quick]
"""
import sys
import json
import numpy as np
import mujoco
import snapdigit as S
import grasp_sim as G

MM = 1e-3
HANDLES = {
    "round28": dict(kind="round", r=0.014),            # thin steel / fibreglass shaft
    "round32": dict(kind="round", r=0.016),            # typical ash shaft
    "round38": dict(kind="round", r=0.019),            # thick shaft / foam-sleeved
    "oval38x28": dict(kind="oval", a=0.019, b=0.014),  # flattened shaft, wide side horizontal
    "oval28x38": dict(kind="oval", a=0.014, b=0.019),  # flattened shaft, wide side vertical
    "dgrip28": dict(kind="round", r=0.014, L=0.11),    # D-grip crossbar (short: 110 mm between the D's legs)
}
YAWS = [75, 90, 105]      # finger 0 across the shaft (90) +- 15 deg alignment error; 30/150 are the same by symmetry
CASES = {"pull": 12.0, "pitch": 1.0, "slide": 6.0, "roll": 0.3}
M_HANDLE = 0.40
MU_HANDLE = 0.40          # varnished wood / painted steel against the finger (est.)

DESIGNS = {}              # name -> dict of overrides (filled below)


def handle_xml(h, mu):
    L = h.get("L", 0.30)
    if h["kind"] == "round":
        g = f'<geom type="cylinder" size="{h["r"]} {L / 2}" quat="0.7071 0 0.7071 0" mass="{M_HANDLE}" class="obj"/>'
        half_w, half_h = h["r"], h["r"]
    else:
        a, b = h["a"], h["b"]          # a: half width (y), b: half height (z)
        r = min(a, b)
        if a >= b:
            off = a - r
            g = (f'<geom type="cylinder" size="{r} {L / 2}" pos="0 {off} 0" quat="0.7071 0 0.7071 0" mass="{M_HANDLE / 3}" class="obj"/>'
                 f'<geom type="cylinder" size="{r} {L / 2}" pos="0 {-off} 0" quat="0.7071 0 0.7071 0" mass="{M_HANDLE / 3}" class="obj"/>'
                 f'<geom type="box" size="{L / 2} {off} {b}" mass="{M_HANDLE / 3}" class="obj"/>')
        else:
            off = b - r
            g = (f'<geom type="cylinder" size="{r} {L / 2}" pos="0 0 {off}" quat="0.7071 0 0.7071 0" mass="{M_HANDLE / 3}" class="obj"/>'
                 f'<geom type="cylinder" size="{r} {L / 2}" pos="0 0 {-off}" quat="0.7071 0 0.7071 0" mass="{M_HANDLE / 3}" class="obj"/>'
                 f'<geom type="box" size="{L / 2} {a} {off}" mass="{M_HANDLE / 3}" class="obj"/>')
        half_w, half_h = a, b
    return g, half_w, half_h


def build(handle, yaw, design):
    D = DESIGNS[design]
    xml, _, F = G.build(D.get("variant", "snap"), "bar25_150g", D.get("servo", "sts3032"))
    h = HANDLES[handle]
    g, hw, hh = handle_xml(h, MU_HANDLE)
    i0 = xml.index('<body name="object"'); i1 = xml.index("</body>", i0) + len("</body>")
    xml = xml[:i0] + f'<body name="object" pos="0 0 {hh}"><freejoint/>{g}</body>' + xml[i1:]
    q = G.quat_from_R(S.rotm([0, 0, 1], np.radians(yaw)) @ np.diag([1.0, -1, -1]))
    xml = xml.replace('<body name="pod" mocap="true" pos="0 0 0.3" quat="0 1 0 0">',
                      f'<body name="pod" mocap="true" pos="0 0 0.3" quat="{G.v(q)}">')
    mu_f = D.get("mu_finger", 0.6)
    xml = xml.replace('<default class="obj"><geom contype="2" conaffinity="1" friction="0.6 0.005 0.0001"',
                      f'<default class="obj"><geom contype="2" conaffinity="1" friction="{MU_HANDLE} 0.005 0.0001"')
    xml = xml.replace('<default class="finger"><geom contype="1" conaffinity="2" friction="0.6 0.005 0.0001"',
                      f'<default class="finger"><geom contype="1" conaffinity="2" friction="{mu_f} 0.005 0.0001" priority="1"')
    dl = D.get("skew", 0.0)
    if dl:
        for k, sg in ((1, 1), (2, -1)):
            a = np.array([-np.sin(np.radians(sg * dl)), -np.cos(np.radians(sg * dl)), 0.0])
            xml = xml.replace(f'<joint name="r{k}" type="hinge" axis="0 -1 0"', f'<joint name="r{k}" type="hinge" axis="{G.v(a)}"')
    if "knuckle_max" in D:
        xml = xml.replace('range="2 80" limited="true"', f'range="2 {D["knuckle_max"]}" limited="true"')
    return xml, hw, hh, F


def run_case(handle, yaw, case, design, record=False):
    D = DESIGNS[design]
    xml, hw, hh, F = build(handle, yaw, design)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    jr = [m.joint(f"r{k}").qposadr[0] for k in range(3)]
    jk = [m.joint(f"k{k}").qposadr[0] for k in range(3)]
    dk = [m.joint(f"k{k}").dofadr[0] for k in range(3)]
    for a in jr + jk:
        d.qpos[a] = np.radians(S.PRECONE)
    pod = m.body("pod").mocapid[0]; ob = m.body("object").id
    top = 2 * hh
    z_hi = top + 0.12
    d.mocap_pos[pod] = [0, 0, z_hi]
    mujoco.mj_forward(m, d)
    for k in range(m.ntendon):
        m.tendon_range[k] = [0, d.ten_length[k] + 2e-5]
    # pre-fold: knuckles outside the widest section any finger plane cuts (oblique planes see up to hw / sin 60)
    Lp = (S.R_K0 - S.R_PIN) * MM
    ring = D.get("ring_k", 1.0) * hw + D.get("ring_gap", 0.005)     # the thumb (finger 0) clears the shaft side
    a_pre = np.arccos(np.clip((ring - S.R_PIN * MM) / Lp, 0.12, 0.93))
    import snapviz as _V
    L0 = _V.tendon_len(S.PRECONE, S.PRECONE)
    pre_u = -(L0 - _V.tendon_len(np.degrees(a_pre), S.PRECONE)) * MM
    z_grip = top + D.get("palm_gap", 0.0115)
    T = dict(pre=0.4, desc=1.4, close=2.4, settle=2.8, load=3.8, end=4.2)
    dt = m.opt.timestep
    ref = None; worst_d = 0.0; worst_a = 0.0; rec = []
    hold = D.get("hold", 0.6)
    for i in range(int(T["end"] / dt)):
        t = i * dt
        if t < T["pre"]:
            d.ctrl[0] = pre_u * min(1, t / 0.3); zp = z_hi
        elif t < T["desc"]:
            s = (t - T["pre"]) / (T["desc"] - T["pre"]); s = s * s * (3 - 2 * s)
            d.ctrl[0] = pre_u; zp = z_hi + (z_grip - z_hi) * s
        else:
            s = min(1, (t - T["desc"]) / 0.6)
            d.ctrl[0] = pre_u + (-S.SKIRT["travel"] * MM - pre_u) * s; zp = z_grip
        if t >= T["close"] - 0.4:
            fr = 1.0 + (hold - 1.0) * min(1, (t - T["close"] + 0.4) / 0.2)
            m.actuator_forcerange[0] = [-F * fr, F * fr]
        if t >= T["close"]:
            d.eq_active[0] = 0
        d.mocap_pos[pod] = [0, 0, zp]
        d.xfrc_applied[ob] = 0
        if t >= T["settle"]:
            s = min(1, (t - T["settle"]) / (T["load"] - T["settle"]))
            mag = CASES[case] * s
            if case == "pull":
                d.xfrc_applied[ob, 2] = -max(0.0, mag - M_HANDLE * 9.81)
            elif case == "pitch":
                d.xfrc_applied[ob, 4] = mag
            elif case == "slide":
                d.xfrc_applied[ob, 0] = mag
            else:
                d.xfrc_applied[ob, 3] = mag
        for k in range(3):
            d.qfrc_applied[dk[k]] = -G.tape_torque(d.qpos[jk[k]])
        mujoco.mj_step(m, d)
        if ref is None and t >= T["settle"]:
            ref = (d.xpos[ob].copy(), d.xmat[ob].reshape(3, 3).copy())
            start_off = np.linalg.norm(d.xpos[ob] - np.array([0, 0, hh])) * 1e3
        if ref is not None:
            worst_d = max(worst_d, np.linalg.norm(d.xpos[ob] - ref[0]) * 1e3)
            Rr = ref[1].T @ d.xmat[ob].reshape(3, 3)
            worst_a = max(worst_a, np.degrees(np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1))))
        if record and i % int(round(1 / 30 / dt)) == 0:
            rec.append(dict(t=t, pod=d.mocap_pos[pod].copy(), u=float(-d.qpos[m.joint("slide").qposadr[0]] / (S.SKIRT["travel"] * MM)),
                            a1=[float(np.degrees(d.qpos[a])) for a in jr], a2=[float(np.degrees(d.qpos[a])) for a in jk],
                            obj=d.xpos[ob].copy(), objq=d.xquat[ob].copy()))
        if worst_d > 60:
            break
    ok = worst_d < 10 and worst_a < 10
    out = dict(handle=handle, yaw=yaw, case=case, design=design, ok=bool(ok), move_mm=round(worst_d, 1),
               turn_deg=round(worst_a, 1), settle_offset_mm=round(start_off, 1) if ref is not None else None,
               root=[round(np.degrees(d.qpos[a])) for a in jr], knuckle=[round(np.degrees(d.qpos[a])) for a in jk])
    return (out, rec) if record else out


def campaign(design, handles=None, yaws=None, cases=None, verbose=True):
    rows = []
    for hn in handles or HANDLES:
        for y in yaws or YAWS:
            for c in cases or CASES:
                r = run_case(hn, y, c, design)
                rows.append(r)
    n_ok = sum(r["ok"] for r in rows)
    if verbose:
        for hn in handles or HANDLES:
            line = []
            for y in yaws or YAWS:
                rr = [r for r in rows if r["handle"] == hn and r["yaw"] == y]
                line.append(f"y{y}:" + "".join("." if r["ok"] else r["case"][0].upper() for r in rr))
            print(f"  {hn:10s} " + "  ".join(line))
        print(f"  {design}: {n_ok}/{len(rows)} pass")
    return rows, n_ok


DESIGNS["v1_current"] = dict()
DESIGNS["v2_pads"] = dict(mu_finger=1.0)                       # thin TPU pads on the grip faces (est. mu 1.0 on wood)
DESIGNS["v3_pads_hold"] = dict(mu_finger=1.0, hold=1.0)
for _dl in (-40, -30, -20, 20, 30, 40):
    DESIGNS[f"skew{_dl}"] = dict(mu_finger=1.0, hold=1.0, skew=_dl)
for _dl in (0, 20, 30):
    for _g in (-2, -5):
        DESIGNS[f"pinch_s{_dl}_g{-_g}"] = dict(mu_finger=1.0, hold=1.0, skew=_dl, ring_gap=_g * 1e-3)

if __name__ == "__main__":
    des = sys.argv[1] if len(sys.argv) > 1 else "v1_current"
    rows, n = campaign(des)
    json.dump(rows, open(f"shovel_{des}.json", "w"), indent=1)
