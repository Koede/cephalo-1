"""Fiddlehead tentacle: a tapered log-spiral, cable-driven printed tentacle for Cephalo-1's hands (arms 2 and 6).
Single source of truth for its geometry + a MuJoCo shovel-handle bench (same handles and load cases as shovel_bench.py).

Geometry (inspired by cable-driven logarithmic-spiral robots, "SpiRobs"): N segments whose length, height and depth all
shrink by the same ratio q per segment, so the curled tentacle is a log spiral and every part of it wraps the same way at
its own scale.  Segments hinge on a thin TPU backbone along the OUTER edge; one Dyneema cable runs through the INNER edge.
Pulling the cable closes the wedge gaps between segments: the thin tip curls first (lowest stiffness), and the coil
travels toward the root, wrapping whatever it meets (handles, branches, balls) with the skin pads on the inner face.
Stowed in flight: fully rolled up (fern fiddlehead).  Uncurl: the backbone springs back when the cable is released.
Frames: tentacle base frame, x along the straight tentacle, z = backbone side (curl toward -z), y = across.
Usage: python3 fiddlehead.py [design] -> shovel-handle campaign
"""
import sys
import json
import numpy as np
import mujoco
import shovel_bench as B

MM = 1e-3
BASE = dict(L=190.0, N=20, h0=17.0, d0=20.0, taper=0.22, theta_max=36.0, mu=0.9, tension=30.0, k0=0.012,
            rho=1150.0, fill=0.55, backbone_t=0.06)
DESIGNS = {"fh1": dict(),
           "fh2": dict(k0=0.004, k_exp=0.0, preload=0.035, ramp=1.0),    # base-first bend propagation (octopus-like)
           "fh3": dict(k0=0.004, k_exp=0.0, preload=0.035, ramp=1.0, xs_k=1.25, gap=1.0, tension=100.0, L=230.0, d0=28.0),
           # adopted: as fh3, handle centre placed 25 mm from the tentacle base for every handle (placement search, fh_place.py)
           "fh4": dict(k0=0.004, k_exp=0.0, preload=0.035, ramp=1.0, xs=25.0, gap=1.0, tension=100.0, L=230.0, d0=28.0)}


def geometry(D):
    q = D["taper"] ** (1.0 / (D["N"] - 1))                     # per-segment scale ratio (tip/base = taper)
    l0 = D["L"] * (1 - q) / (1 - q ** D["N"])
    segs = []
    s = 0.0
    for i in range(D["N"]):
        f = q ** i
        k = D["k0"] * f ** D.get("k_exp", 3.0)
        ref = -D.get("preload", 0.0) / k if D.get("preload", 0.0) else 0.0   # preloaded backbone: same threshold torque at every joint
        segs.append(dict(s=s, l=l0 * f, h=D["h0"] * f, d=D["d0"] * f, k=k, ref=np.degrees(ref)))
        s += l0 * f
    return segs, q


def tentacle_xml(D, name="t"):
    segs, q = geometry(D)
    th = D["theta_max"]
    xml = ""
    sites = []
    close = ""
    for i, g in enumerate(segs):
        l, h, d = g["l"], g["h"], g["d"]
        m = D["rho"] * D["fill"] * l * h * d * 1e-9
        e = (h - 1.0) * np.tan(np.radians(th / 2))          # cable exits at the wedge corner: the gap closes at theta_max
        pos = "0 0 0" if i == 0 else f"{segs[i - 1]['l'] * MM} 0 0"
        hx = np.sin(np.radians(D.get("helix", 0.0))); hy = np.cos(np.radians(D.get("helix", 0.0)))
        joint = "" if i == 0 else (f'<joint name="{name}j{i}" type="hinge" axis="{hx:.4f} {hy:.4f} 0" range="0 {th}" limited="true" '
                                   f'stiffness="{g["k"]}" springref="{g["ref"]:.4g}" damping="{2e-4 * (g["h"] / D["h0"]) ** 3:.3g}" armature="1e-7" solreflimit="0.002 1"/>')
        # body: wedge-ish box (shortened so neighbours can close by theta_max), pad on the inner face
        xml += (f'<body name="{name}{i}" pos="{pos}">{joint}'
                f'<inertial pos="{l / 2 * MM} 0 {-h / 2 * MM}" mass="{m:.5g}" diaginertia="{m * h * h * 1e-6 / 6:.3g} {m * l * l * 1e-6 / 6:.3g} {m * l * l * 1e-6 / 6:.3g}"/>'
                f'<geom class="tent" type="box" pos="{l / 2 * MM} 0 {-h / 2 * MM}" size="{l * 0.42 * MM} {d / 2 * MM} {h / 2 * MM}"/>'
                f'<geom class="tent" type="capsule" fromto="{l * 0.1 * MM} {-d * 0.35 * MM} {-h * MM} {l * 0.9 * MM} {-d * 0.35 * MM} {-h * MM}" size="{max(0.6, h * 0.12) * MM}"/>'
                f'<geom class="tent" type="capsule" fromto="{l * 0.1 * MM} {d * 0.35 * MM} {-h * MM} {l * 0.9 * MM} {d * 0.35 * MM} {-h * MM}" size="{max(0.6, h * 0.12) * MM}"/>'
                f'<site name="{name}c{i}a" pos="{min(e, 0.45 * l) * MM} 0 {-(h - 1.0) * MM}"/><site name="{name}c{i}b" pos="{max(l - e, 0.55 * l) * MM} 0 {-(h - 1.0) * MM}"/>')
        sites += [f"{name}c{i}a", f"{name}c{i}b"]
        close += "</body>"
    xml += close
    ten = f'<spatial name="{name}cable" width="0.0005">' + "".join(f'<site site="{s}"/>' for s in ["anchor_" + name] + sites) + "</spatial>"
    return xml, ten, segs


def build(handle, D, base_pos, approach="over"):
    h = B.HANDLES[handle]
    g, hw, hh = B.handle_xml(h, B.MU_HANDLE)
    txml, ten, segs = tentacle_xml(D)
    T = D["tension"]
    # handle axis along world y (rotate the bench's x-axis handle), tentacle along +x, curling down around it
    xml = f'''<mujoco model="fiddlehead">
  <option timestep="0.0002" integrator="implicitfast" cone="elliptic" gravity="0 0 -9.81"/>
  <default>
    <default class="tent"><geom contype="1" conaffinity="2" friction="{D['mu']} 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" priority="1" rgba=".85 .45 .55 1"/></default>
    <default class="obj"><geom contype="2" conaffinity="1" friction="{B.MU_HANDLE} 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" rgba=".2 .7 .35 1"/></default>
  </default>
  <worldbody>
    <body name="object" pos="0 0 {hh}" quat="0.7071 0 0 0.7071"><freejoint/>{g}</body>
    <body name="hand" mocap="true" pos="{" ".join(f"{float(a):.6g}" for a in base_pos)}">
      <geom type="box" size="0.012 0.012 0.012" pos="-0.012 0 -0.009" contype="0" conaffinity="0" rgba=".5 .5 .55 1"/>
      <site name="anchor_t" pos="-0.004 0 {-(D['h0'] - 1.0) * MM}"/>
      {txml}
    </body>
  </worldbody>
  <equality><weld name="holder" body1="object" solref="0.01 1"/></equality>
  <tendon>{ten}</tendon>
  <actuator><motor name="pull" tendon="tcable" gear="-1" ctrlrange="0 {T}" ctrllimited="true"/></actuator>
</mujoco>'''
    return xml, hw, hh, segs


def run_case(handle, case, design, dx=0.0, dz=0.0, record=False, D=None):
    D = dict(BASE, **DESIGNS.get(design, {})) if D is None else D
    hw0 = B.HANDLES[handle].get("r", B.HANDLES[handle].get("a"))
    hh0 = B.HANDLES[handle].get("r", B.HANDLES[handle].get("b"))
    # place the base so the straight tentacle lies across the top of the handle, the handle under x_s along it
    xs = (max(D["xs_k"] * hw0, D.get("xs_min", 0.0) * MM) if "xs_k" in D else D.get("xs", 45.0) * MM) + dx      # handle centre under the tentacle, from the base
    segs0, _ = geometry(D)
    h_at = np.interp(xs * 1e3, [g["s"] for g in segs0], [g["h"] for g in segs0]) * MM
    base = np.array([-xs, 0, 2 * hh0 + h_at + D.get('gap', 1.5) * MM + dz])        # tentacle underside 1.5 mm above the handle top
    xml, hw, hh, segs = build(handle, D, base)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    ob = m.body("object").id
    Tm = dict(curl=0.0, cend=1.2, release=1.3, settle=1.7, load=2.7, end=3.1)
    dt = m.opt.timestep
    ref = None; worst_d = 0.0; worst_a = 0.0; rec = []
    jq = [m.joint(f"tj{i}").qposadr[0] for i in range(1, D["N"])]
    hold = D.get("hold", 1.0)
    for i in range(int(Tm["end"] / dt)):
        t = i * dt
        d.ctrl[0] = D["tension"] * min(1.0, t / D.get("ramp", 0.8)) * (1.0 if t < Tm["cend"] else hold)
        if t >= Tm["release"]:
            d.eq_active[0] = 0
        d.xfrc_applied[ob] = 0
        if t >= Tm["settle"]:
            s = min(1, (t - Tm["settle"]) / (Tm["load"] - Tm["settle"]))
            mag = B.CASES.get(case, 12.0) * s
            if case == "pull":
                d.xfrc_applied[ob, 2] = -max(0.0, mag - B.M_HANDLE * 9.81)
            elif case == "lift":                 # pulled up through the coil (the hand pulls down on it)
                d.xfrc_applied[ob, 2] = 12.0 * s
            elif case == "side":                  # across the shaft, away from the tentacle base
                d.xfrc_applied[ob, 0] = 12.0 * s
            elif case == "pitch":
                d.xfrc_applied[ob, 3] = mag       # about world x: across the shaft (shaft is along y)
            elif case == "slide":
                d.xfrc_applied[ob, 1] = mag       # along the shaft
            elif case == "roll":
                d.xfrc_applied[ob, 4] = mag       # about the shaft axis (y)
        mujoco.mj_step(m, d)
        if ref is None and t >= Tm["settle"]:
            ref = (d.xpos[ob].copy(), d.xmat[ob].reshape(3, 3).copy())
            settle_off = np.linalg.norm(d.xpos[ob] - np.array([0, 0, hh])) * 1e3
        if ref is not None:
            worst_d = max(worst_d, np.linalg.norm(d.xpos[ob] - ref[0]) * 1e3)
            Rr = ref[1].T @ d.xmat[ob].reshape(3, 3)
            ang = np.degrees(np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1)))
            if case == "roll":       # turning about its own axis is allowed if the grip holds the blade angle? no: count it
                pass
            worst_a = max(worst_a, ang)
        if record and i % int(round(1 / 30 / dt)) == 0:
            rec.append(dict(t=t, q=d.qpos.copy(), obj=d.xpos[ob].copy(), objq=d.xquat[ob].copy(),
                            curl=float(np.degrees(sum(d.qpos[a] for a in jq)))))
        if worst_d > 60:
            break
    ok = worst_d < 10 and worst_a < 10
    out = dict(handle=handle, case=case, design=design, dx=dx, ok=bool(ok), move_mm=round(worst_d, 1), turn_deg=round(worst_a, 1),
               settle_mm=round(settle_off, 1) if ref is not None else None,
               wrap_deg=round(float(np.degrees(sum(d.qpos[a] for a in jq))), 0))
    return (out, rec, m) if record else out


CASES2 = ["pull", "lift", "side", "slide", "roll", "pitch"]
OFFSETS = [-0.006, 0.0, 0.006]       # +-6 mm placement error of the base across the shaft


def campaign(design, D=None, verbose=True, cases=CASES2, handles=None, offsets=OFFSETS):
    rows = []
    for hn in handles or B.HANDLES:
        line = []
        for dx in offsets:
            res = [run_case(hn, c, design, dx=dx, D=D) for c in cases]
            rows += res
            line.append(f"{dx * 1e3:+.0f}:" + "".join("." if r["ok"] else r["case"][0].upper() for r in res))
        if verbose:
            print(f"  {hn:10s} " + "  ".join(line) + f"   wrap {res[0]['wrap_deg']:.0f} deg")
    n = sum(r["ok"] for r in rows)
    if verbose:
        print(f"  {design}: {n}/{len(rows)} pass   (letters = failed case: Pull, Lift, Side, sLide, Roll, piTch)")
    return rows, n


if __name__ == "__main__":
    des = sys.argv[1] if len(sys.argv) > 1 else "fh1"
    rows, n = campaign(des)
    json.dump(rows, open(f"fiddle_{des}.json", "w"), indent=1)
