"""MuJoCo grasp test bench for the claw-prop fingers (motor stopped, claw pointing down).

Variants (same pod, same tendon routing, same servo):
  rigid    C0  current design: root fold only (knuckle locked straight)
  snap     C11 Snap-Digit: tape-spring knuckle (equal-sense moment curve, est.), 2 deg seats
  pin      C3/C4 reference: ideal pin knuckle with the same light return spring as the root (no tape)
Procedure per object: pre-fold to an open tulip, descend, close (slider force-limited by the servo), table drops away,
lift 10 cm, shake (+-2 cm at 3 Hz), then pull the object down with a ramp until it moves 10 mm in the claw.
The tape fold is modelled as a single pivot fitted to the exact tape-arc kinematics (0.25 mm rms, 0.8 mm max error).
Geometry from snapdigit.py (blades as pitched boxes).  Friction 0.6 (est. PETG/TPU-pad on the object).
Usage: python3 grasp_sim.py [variant ...] [--servo sts3032|mg90d] [--save NAME]
"""
import sys
import json
import numpy as np
import mujoco
import snapdigit as S
import clawblade as B

MM = 1e-3
SERVOS = {"sts3032": 0.441, "mg90d": 0.216}       # stall N m (Feetech STS3032; MG90D vendor ~2.2 kg cm)
HORN = 8.0e-3
SHAKE_A, SHAKE_F = 0.01, 2.0                      # +-1 cm at 2 Hz = 1.6 m/s^2 lateral (flight carry limit 1.2 m/s^2)
import os
BRIDGE_CONTACT = os.environ.get("CLAW_FENCES", "1") == "1"      # tendon guide fences collide with the object
HOLD_FRAC = 0.6                                    # servo torque limit after the cage has closed (load feedback)
EFF = 0.75                                         # tendon friction over 2 brass pins + 3 bends (est.)
PIV_T, PIV_N = 8.5, 1.21                           # fitted single pivot for the tape fold (mm along T / N from P_K0)
TAPE = B.tape_moments()
OBJECTS = {
    "ball70_300g": dict(kind="ball", r=0.035, m=0.300),      # the flight-grab test ball
    "ball45_100g": dict(kind="ball", r=0.0225, m=0.100),
    "ball30_40g": dict(kind="ball", r=0.015, m=0.040),
    "ball35_60g": dict(kind="ball", r=0.0175, m=0.060),
    "ball20_15g": dict(kind="ball", r=0.010, m=0.015),
    "box35_80g": dict(kind="box", a=0.0175, m=0.080),
    "box25_40g": dict(kind="box", a=0.0125, m=0.040),
    "bar25_150g": dict(kind="cyl", r=0.0125, h=0.120, m=0.150),   # horizontal bar / branch
    "bar15_60g": dict(kind="cyl", r=0.0075, h=0.120, m=0.060),    # handle
}


def v(x):
    return " ".join(f"{float(a):.6g}" for a in x)


def quat_from_R(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel())
    return q


def box_geom(name, r0, r1, z_off, thick, width, pitch_r, cls="finger", origin=None, extra_rot=None):
    """Pitched box along the span, in the blade frame (mm in, m out); origin subtracts a body origin."""
    ph = S.pitch(pitch_r)
    R = S.rotm([1, 0, 0], ph)
    nrm = np.array([0, -np.sin(ph), np.cos(ph)])
    c = np.array([0.5 * (r0 + r1), 0, 0]) + nrm * z_off
    if extra_rot is not None:
        M = extra_rot
        c = M[:3, :3] @ c + M[:3, 3]; R = M[:3, :3] @ R
    if origin is not None:
        c = c - origin
    return (f'<geom name="{name}" class="{cls}" type="box" pos="{v(c * MM)}" quat="{v(quat_from_R(R))}" '
            f'size="{v(np.array([0.5 * (r1 - r0), 0.5 * width, 0.5 * thick]) * MM)}"/>')


def fence_geom(name, r, h, cls, origin=None):
    ph = S.pitch(r)
    R = S.rotm([1, 0, 0], ph)
    c = S.fence_pt(r, 0) + S.nrm_at(r) * (h / 2 - 0.6)
    if origin is not None:
        c = c - origin
    return (f'<geom name="{name}" class="{cls}" type="box" pos="{v(c * MM)}" quat="{v(quat_from_R(R))}" '
            f'size="{v(np.array([1.4, 1.2, h / 2 + 0.3]) * MM)}"/>')


def finger_xml(k, variant):
    piv = S.P_K0 + PIV_T * S.T_K + PIV_N * S.N_K
    ax = np.cross(S.T_K, S.N_K); ax /= np.linalg.norm(ax)
    Rz = S.rotm([0, 0, 1], np.radians(120 * k))
    q = quat_from_R(Rz)
    tz = lambda r: S.top_z(r) - 0.6 * max(S.thick(r), 1.2)      # box centre ~ section centre
    pg = []
    for i, (a, b) in enumerate([(19, 27), (27, 35), (35, 44)]):
        pg.append(box_geom(f"p{k}_{i}", a, b, S.top_z(0.5 * (a + b)) - 1.1, 2.2, S.chord(0.5 * (a + b)), 0.5 * (a + b)))
    pg.append(f'<geom name="p{k}_lug" class="nocol" type="box" pos="{v(np.array([15, 0, 1]) * MM)}" size="{v(np.array([5.5, 4, 2]) * MM)}"/>')
    pg.append(box_geom(f"p{k}_tapeA", S.R_K0, S.R_K0 + PIV_T, S.top_z(S.R_K0) + 0.1, 0.5, S.TAPE_WAIST, S.R_K0 + 4))
    pg.append(box_geom(f"p{k}_tongue", S.R_K0 - 1, S.R_K1 - 0.4, S.top_z(S.R_K0) - 1.27, 2.0, 7.5, 0.5 * (S.R_K0 + S.R_K1)))
    BR = "finger" if BRIDGE_CONTACT else "nocol"
    pg.append(fence_geom(f"p{k}_fence", S.R_K0 - 4.0, S.FL_H + 0.8, BR))
    o = piv
    dg = [box_geom(f"d{k}_tapeB", S.R_K0 + PIV_T, S.R_K1, S.top_z(S.R_K1) + 0.1, 0.5, S.TAPE_WAIST, S.R_K1 - 4, origin=o),
          box_geom(f"d{k}_0", S.R_K1 + 0.3, 68, S.top_z(65) - 1.0, 1.9, S.chord(65), 65, origin=o),
          box_geom(f"d{k}_1", 68, S.R_TIP - 0.5, S.top_z(72) - 0.9, 1.6, S.chord(72) * 0.85, 72, origin=o),
          fence_geom(f"d{k}_fence", S.ANCHOR_R, S.AN_H + 0.8, BR, origin=o)]
    fl = S.fence_pt(S.R_K0 - 4.0, S.FL_H)
    an = S.fence_pt(S.ANCHOR_R, S.AN_H) - o
    kn_lim = "2 80" if variant != "rigid" else "1.99 2.01"
    a1 = np.radians(S.PRECONE)
    knuckle = (f'<joint name="k{k}" type="hinge" axis="{v(ax)}" range="{kn_lim}" limited="true" damping="2e-5" '
               f'armature="1e-7" solreflimit="0.0006 1"/>') if variant != "rigid" else ""
    return f'''
    <body name="f{k}" quat="{v(q)}">
      <body name="prox{k}" pos="{v(np.array([S.R_PIN, 0, S.Z_PIN]) * MM)}">
        <joint name="r{k}" type="hinge" axis="0 -1 0" range="{S.PRECONE} {S.FOLD1_MAX}" limited="true" damping="2e-5"
               stiffness="0.002" springref="-1.5" armature="1e-7" solreflimit="0.0006 1"/>
        <frame pos="{v(np.array([-S.R_PIN, 0, -S.Z_PIN]) * MM)}">
          <inertial pos="{v(np.array([32, 0, 0.5]) * MM)}" mass="0.0021" diaginertia="2e-8 4e-7 4e-7"/>
          {"".join(pg)}
          <site name="fl{k}" pos="{v(fl * MM)}" size="0.0006"/>
          <site name="rp{k}" pos="{v(np.array([S.R_PIN, 0, S.Z_PIN + 1.8]) * MM)}" size="0.0006"/>
          <body name="dist{k}" pos="{v(o * MM)}">
            {knuckle}
            <inertial pos="{v((np.array([66, 0, 0.5]) - o) * MM)}" mass="0.0006" diaginertia="5e-9 4e-8 4e-8"/>
            {"".join(dg)}
            <site name="an{k}" pos="{v(an * MM)}" size="0.0006"/>
          </body>
        </frame>
      </body>
    </body>'''


def build(variant, obj, servo="sts3032", fmax_frac=1.0, servo2="sts3032"):
    od = OBJECTS[obj]
    if od["kind"] == "ball":
        og = f'<geom type="sphere" size="{od["r"]}" mass="{od["m"]}" class="obj"/>'; top = od["r"]
    elif od["kind"] == "cyl":
        og = f'<geom type="cylinder" size="{od["r"]} {od["h"] / 2}" mass="{od["m"]}" class="obj" quat="0.7071 0.7071 0 0"/>'; top = od["r"]
    else:
        og = f'<geom type="box" size="{od["a"]} {od["a"]} {od["a"]}" mass="{od["m"]}" class="obj"/>'; top = od["a"]
    F = SERVOS[servo] / HORN * EFF * fmax_frac
    sites, tendons = [], []
    for k in range(3):
        Rz = S.rotm([0, 0, 1], np.radians(120 * k))
        p1 = Rz @ [S.HOLE[0], S.HOLE[1], S.HUB_Z[1] + 1.4]
        p2 = Rz @ [S.HOLE[0] - 1.6, S.HOLE[1], S.HUB_Z[1] + 2.0]
        p3 = Rz @ [S.POST_R, 0, S.POST_Z + 0.9]
        sites.append(f'<site name="h{k}" pos="{v(p1 * MM)}"/><site name="t{k}" pos="{v(p2 * MM)}"/><site name="po{k}" pos="{v(p3 * MM)}"/>')
        TEN = 'limited="true" range="0 1" width="0.0004" solreflimit="-250000 -150" solimplimit="0.99 0.999 0.0001"'
        if variant == "snap2":
            q1 = Rz @ [S.HOLE[0], -S.HOLE[1], S.HUB_Z[1] + 1.4]
            q2 = Rz @ [S.HOLE[0] - 1.6, -S.HOLE[1], S.HUB_Z[1] + 2.0]
            sites.append(f'<site name="hb{k}" pos="{v(q1 * MM)}"/><site name="tb{k}" pos="{v(q2 * MM)}"/>')
            tendons.append(f'<spatial name="ten{k}" {TEN}><site site="s{k}"/><site site="h{k}"/><site site="t{k}"/><site site="po{k}"/><site site="fl{k}"/></spatial>')
            tendons.append(f'<spatial name="tenb{k}" {TEN}><site site="sb{k}"/><site site="hb{k}"/><site site="tb{k}"/><site site="rp{k}"/><site site="fl{k}"/><site site="an{k}"/></spatial>')
        else:
            tendons.append(f'<spatial name="ten{k}" {TEN}>'
                           f'<site site="s{k}"/><site site="h{k}"/><site site="t{k}"/><site site="po{k}"/><site site="fl{k}"/><site site="an{k}"/></spatial>')
    ssites = "".join(f'<site name="s{k}" pos="{v(S.rotm([0, 0, 1], np.radians(120 * k)) @ [S.HOLE[0], S.HOLE[1], 0.6] * MM)}"/>' for k in range(3))
    s2 = "".join(f'<site name="sb{k}" pos="{v(S.rotm([0, 0, 1], np.radians(120 * k)) @ [S.HOLE[0], -S.HOLE[1], 0.6] * MM)}"/>' for k in range(3))
    slider2 = (f'''<body name="slider2" pos="0 0 {S.SKIRT_TOP_OPEN * MM}">
        <joint name="slide2" type="slide" axis="0 0 1" range="{-S.SKIRT['travel'] * MM} 0" limited="true" damping="2"/>
        <inertial pos="0 0 0" mass="0.004" diaginertia="1e-7 1e-7 1e-7"/>{s2}</body>''') if variant == "snap2" else ""
    F2 = SERVOS[servo2] / HORN * EFF
    act2 = (f'<position name="servo2" joint="slide2" kp="100000" forcerange="{-F2} {F2}" ctrlrange="{-S.SKIRT["travel"] * MM} 0"/>'
            if variant == "snap2" else "")
    hub_z0 = top + 0.016            # set below by the script
    xml = f'''<mujoco model="clawprop_grasp">
  <option timestep="0.0002" integrator="implicitfast" cone="elliptic" gravity="0 0 -9.81"/>
  <default>
    <default class="finger"><geom contype="1" conaffinity="2" friction="0.6 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" margin="0.0002" rgba=".9 .9 .85 1"/></default>
    <default class="nocol"><geom contype="0" conaffinity="0" rgba=".7 .7 .7 1"/></default>
    <default class="obj"><geom contype="2" conaffinity="1" friction="0.6 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" rgba=".2 .7 .35 1"/></default>
    <default class="palm"><geom contype="1" conaffinity="2" friction="0.6 0.005 0.0001" solref="0.003 1" rgba=".2 .55 .85 1"/></default>
  </default>
  <worldbody>
    <body name="table" mocap="true" pos="0 0 0"><geom type="cylinder" size="0.003 0.03" pos="0 0 -0.03" contype="0" conaffinity="0" rgba=".5 .4 .3 1"/></body>
    <body name="object" pos="0 0 {top}"><freejoint/>{og}</body>
    <body name="pod" mocap="true" pos="0 0 0.3" quat="0 1 0 0">
      <geom class="palm" type="cylinder" size="{S.HUB_R * MM} {3 * MM}" pos="0 0 0"/>
      <geom class="palm" type="cylinder" size="{11.5 * MM} {1 * MM}" pos="0 0 {4 * MM}"/>
      <geom class="palm" type="cylinder" size="{6 * MM} {3 * MM}" pos="0 0 {7.5 * MM}"/>
      <geom class="nocol" type="cylinder" size="{S.BELL_R * MM} {7 * MM}" pos="0 0 {-10 * MM}"/>
      {"".join(sites)}
      <body name="slider" pos="0 0 {S.SKIRT_TOP_OPEN * MM}">
        <joint name="slide" type="slide" axis="0 0 1" range="{-S.SKIRT['travel'] * MM} 0" limited="true" damping="2"/>
        <inertial pos="0 0 0" mass="0.004" diaginertia="1e-7 1e-7 1e-7"/>
        {ssites}
      </body>
      {slider2}
      {"".join(finger_xml(k, variant) for k in range(3))}
    </body>
  </worldbody>
  <equality><weld name="holder" body1="object" solref="0.01 1"/></equality>
  <tendon>{"".join(tendons)}</tendon>
  <actuator><position name="servo" joint="slide" kp="100000" forcerange="{-F} {F}" ctrlrange="{-S.SKIRT['travel'] * MM} 0"/>{act2}</actuator>
</mujoco>'''
    return xml, top, F


def tape_torque(q):
    """Straightening moment (N m) of the tape knuckle at fold q (rad) above the seat; equal-sense curve (est.)."""
    th = np.degrees(q) - S.PRECONE
    Mp, Ms = TAPE["M_eq_peak"], TAPE["M_eq"]
    if th <= 0:
        return 0.0
    if th < 2.5:
        return Mp * th / 2.5
    if th < 7.0:
        return Mp + (Ms - Mp) * (th - 2.5) / 4.5
    return Ms


def run(variant, obj, servo="sts3032", record=False, fmax_frac=1.0, hold_frac=HOLD_FRAC, servo2="sts3032", dx=0.0, dz=0.0):
    xml, top, F = build(variant, obj, servo, fmax_frac, servo2)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    jr = [m.joint(f"r{k}").qposadr[0] for k in range(3)]
    rigid = variant == "rigid"
    jk = [] if rigid else [m.joint(f"k{k}").qposadr[0] for k in range(3)]
    dk = [] if rigid else [m.joint(f"k{k}").dofadr[0] for k in range(3)]
    for a in jr + jk:
        d.qpos[a] = np.radians(S.PRECONE)
    pod = m.body("pod").mocapid[0]; tab = m.body("table").mocapid[0]
    ob = m.body("object").id
    z_hi = top * 2 + 0.12
    d.mocap_pos[pod] = [0, 0, z_hi]
    mujoco.mj_forward(m, d)
    for k in range(m.ntendon):                      # cables: rest length at the open state
        m.tendon_range[k] = [0, d.ten_length[k] + 2e-5]
    dual = variant == "snap2"
    # approach: pre-fold the roots so the knuckles ring the object (radius = half-width + 5 mm), then descend until
    # the knuckles are level with the object's middle (or the palm towers touch its top)
    Lp = (S.R_K0 - S.R_PIN) * MM
    ca = np.clip((top + 0.005 - S.R_PIN * MM) / Lp, 0.12, 0.93)
    a_pre = np.arccos(ca)
    z_c = top
    z_grip = max(z_c + Lp * np.sin(a_pre) + S.Z_PIN * MM, 2 * top + 0.0115) + dz
    import snapviz as _V
    L0 = _V.tendon_len(S.PRECONE, S.PRECONE)
    pre_u = -(L0 - _V.tendon_len(np.degrees(a_pre), S.PRECONE)) * MM
    out_pre = dict(pre_root_deg=round(np.degrees(a_pre), 1), grip_hub_z_mm=round(z_grip * 1e3, 1))
    T = dict(pre=0.4, desc=1.4, close=2.4, drop=2.6, lift=3.4, hold=4.0, shake=4.6, pull=7.6)
    rec = []
    out = dict(variant=variant, obj=obj, servo=servo, F_slider=F, **out_pre)
    ref = None; ref2 = None; slip_lift = 0.0; slip_shake = 0.0; F_hold = None
    dt = m.opt.timestep
    n = int(T["pull"] / dt)
    for i in range(n):
        t = i * dt
        if t < T["pre"]:
            d.ctrl[0] = pre_u * min(1, t / 0.3)
            zp = z_hi
        elif t < T["desc"]:
            s = (t - T["pre"]) / (T["desc"] - T["pre"]); s = s * s * (3 - 2 * s)
            d.ctrl[0] = pre_u; zp = z_hi + (z_grip - z_hi) * s
        elif t < T["close"]:
            s = min(1, (t - T["desc"]) / 0.6)
            d.ctrl[0] = pre_u + (-S.SKIRT["travel"] * MM - pre_u) * s; zp = z_grip
        else:
            d.ctrl[0] = -S.SKIRT["travel"] * MM; zp = z_grip
        if dual:   # knuckle servo: curl once the root has closed (t > desc + 0.3), full travel, own force limit
            d.ctrl[1] = -S.SKIRT["travel"] * MM * float(np.clip((t - T["desc"] - 0.3) / 0.4, 0, 1))
        if t >= T["close"]:
            d.mocap_pos[tab] = [0, 0, -0.08 * min(1, (t - T["close"]) / 0.1)]
            d.eq_active[0] = 0          # the object is let go: from here on only the claw holds it
        if t >= T["close"] - 0.4:      # cage formed: drop to the holding torque (STS3032 torque limit)
            fr = 1.0 + (hold_frac - 1.0) * min(1, (t - T["close"] + 0.4) / 0.2)
            m.actuator_forcerange[0] = [-F * fr, F * fr]
        xo = 0.0
        if t >= T["drop"]:
            s = min(1, (t - T["drop"]) / (T["lift"] - T["drop"])); s = s * s * (3 - 2 * s)
            zp = z_grip + 0.10 * s
        if T["hold"] <= t < T["shake"]:
            xo = SHAKE_A * np.sin(2 * np.pi * SHAKE_F * (t - T["hold"]))
        d.mocap_pos[pod] = [xo + dx, 0, zp]
        d.xfrc_applied[ob] = 0
        if t >= T["shake"]:
            fp = 40.0 * (t - T["shake"]) / (T["pull"] - T["shake"])
            d.xfrc_applied[ob, 2] = -fp
        for k in range(len(dk)):
            if variant == "snap":
                d.qfrc_applied[dk[k]] = -tape_torque(d.qpos[jk[k]])
            elif variant == "pin":
                d.qfrc_applied[dk[k]] = -0.002 * (d.qpos[jk[k]] + 1.5)
            else:
                d.qfrc_applied[dk[k]] = 0
        mujoco.mj_step(m, d)
        rel = d.xpos[ob] - d.mocap_pos[pod]
        if ref is None and t >= T["lift"] - 1e-9:
            ref = rel.copy(); out["lifted"] = bool(d.xpos[ob][2] > top + 0.06)
        if ref is not None:
            dev = np.linalg.norm(rel - ref) * 1e3
            if t < T["hold"]:
                slip_lift = max(slip_lift, dev)
            elif t < T["shake"]:
                slip_shake = max(slip_shake, dev)
            elif ref2 is None:
                ref2 = rel.copy()
            elif F_hold is None and np.linalg.norm(rel - ref2) * 1e3 > 10.0:
                F_hold = 40.0 * (t - T["shake"]) / (T["pull"] - T["shake"])
        if i % 50 == 0 and abs(t - T["close"] + 0.01) < 0.005:
            out["angles_closed_deg"] = dict(root=[round(np.degrees(d.qpos[a]), 1) for a in jr],
                                            knuckle=[round(np.degrees(d.qpos[a]), 1) for a in jk] or [S.PRECONE] * 3)
            out["slider_u"] = round(float(-d.qpos[m.joint("slide").qposadr[0]] / (S.SKIRT["travel"] * MM)), 2)
            out["tendon_N"] = [round(float(-d.efc_force[d.efc_type == mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON].sum() / 3), 2)]
        if record and i % int(round(1 / 30 / dt)) == 0:
            rec.append(dict(t=t, pod=d.mocap_pos[pod].copy(), u=float(-d.qpos[m.joint("slide").qposadr[0]] / (S.SKIRT["travel"] * MM)),
                            a1=[float(np.degrees(d.qpos[a])) for a in jr], a2=[float(np.degrees(d.qpos[a])) for a in jk] or [S.PRECONE] * 3,
                            obj=d.xpos[ob].copy(), objq=d.xquat[ob].copy(), F=float(-d.xfrc_applied[ob, 2]),
                            table_z=float(d.mocap_pos[tab][2]), act=float(d.actuator_force[0]),
                            ten=[float(x) for x in d.ten_length[:3]], ncon=int(d.ncon),
                            cg=[(m.geom(d.contact[c].geom1).name, m.geom(d.contact[c].geom2).name) for c in range(d.ncon)]))
    lifted_final = np.linalg.norm(d.xpos[ob] - d.mocap_pos[pod]) < 0.15
    out.update(slip_lift_mm=round(slip_lift, 1), slip_shake_mm=round(slip_shake, 1),
               holding_N=round(F_hold, 1) if F_hold is not None else (">40" if out.get("lifted") else 0.0),
               weight_N=round(OBJECTS[obj]["m"] * 9.81, 2))
    if not out.get("lifted"):
        out["holding_N"] = 0.0
    if isinstance(out["holding_N"], float) and out["holding_N"] > 0:
        out["hold_margin"] = round((out["holding_N"] + out["weight_N"]) / out["weight_N"], 1)
    elif out["holding_N"] == ">40":
        out["hold_margin"] = ">" + str(round((40 + out["weight_N"]) / out["weight_N"], 1))
    else:
        out["hold_margin"] = 0
    return out, rec, m


PERTURB = [(0, 0), (0.003, 0), (-0.003, 0), (0, 0.004), (0.003, 0.004)]     # approach errors: x offset, height (m)


def campaign(variants=("rigid", "snap"), servos=("sts3032", "mg90d"), hold=HOLD_FRAC):
    """Success = lifted 10 cm and < 10 mm slip in the shake; pull-out = extra downward force to move it 10 mm."""
    rows = []
    for sv in servos:
        for var in variants:
            for o in OBJECTS:
                ok, pulls = 0, []
                for dx, dz in PERTURB:
                    r, _, _ = run(var, o, sv, hold_frac=hold, dx=dx, dz=dz)
                    good = bool(r.get("lifted")) and r["slip_shake_mm"] < 10
                    ok += good
                    if good:
                        hn = r["holding_N"]
                        pulls.append(40.0 if hn == ">40" else float(hn))
                rows.append(dict(servo=sv, variant=var, obj=o, success=f"{ok}/{len(PERTURB)}",
                                 pull_median_N=round(float(np.median(pulls)), 1) if pulls else 0.0,
                                 weight_N=round(OBJECTS[o]["m"] * 9.81, 2)))
                print(rows[-1]); sys.stdout.flush()
    json.dump(rows, open("grasp_campaign.json", "w"), indent=1)
    return rows


if __name__ == "__main__" and "--campaign" in sys.argv:
    campaign()
    sys.exit()
if __name__ == "__main__":
    args = sys.argv[1:]
    servo = "sts3032"
    if "--servo" in args:
        servo = args[args.index("--servo") + 1]
    variants = [a for a in args if a in ("rigid", "snap", "pin")] or ["rigid", "pin", "snap"]
    objs = [a for a in args if a in OBJECTS] or list(OBJECTS)
    rows = []
    for vv in variants:
        for o in objs:
            r, _, _ = run(vv, o, servo)
            print(json.dumps(r, default=float)); sys.stdout.flush()
            rows.append(r)
    tag = "_".join(variants) + f"_{servo}"
    json.dump(rows, open(f"grasp_{tag}.json", "w"), indent=1, default=float)
