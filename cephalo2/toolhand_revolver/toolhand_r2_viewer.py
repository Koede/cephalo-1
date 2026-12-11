"""3D viewer + design plots for the R2 (all N20) revolver tool hand.  (2026-12-11)
Real CAD solids from toolhand_r2_cad.py, posed by the same kinematics the collision sweeps use (cylinder turn about its axis,
arm riding the lead screw inside the cylinder, barrel spin, pinions turning against the ring gear).  The tool-change timing is ILLUSTRATIVE (drive numbers
from toolhand_r2_checks.py, not a dynamic sim: that is the next step).
python3 toolhand_r2_viewer.py -> toolhand_r2_site/ (index.html, sim_data.js, plots.png) and toolhand_r2_plots.png"""
import os, sys, json, math, base64
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np
import toolhand_r2_cad as C
import toolhand_r2_coupler_fit as F

FPS = 30
SITE = os.path.join(HERE, "toolhand_r2_site")


def Tm(x=0.0, y=0.0, z=0.0):
    M = np.eye(4); M[:3, 3] = (x, y, z); return M


def Rz(deg):
    a = math.radians(deg); M = np.eye(4); M[0, 0] = M[1, 1] = math.cos(a); M[0, 1] = -math.sin(a); M[1, 0] = math.sin(a); M[1, 1] = math.cos(a); return M


def about(M, x, y):
    return Tm(x, y) @ M @ Tm(-x, -y)


def ss(u):
    u = min(max(u, 0.0), 1.0); return u * u * (3 - 2 * u)


class Timeline:
    """Illustrative tool-change cycle (R2-lite): park, tool 0 out and spun, back, turn to tool 2, out and spun, back, turn home.  The arm is parked under the wheel for every
    cylinder turn; it rises to the flange (8.7 mm), pushes the cartridge out, and after the spin the magnet pull-back brings the cartridge home before the arm parks again.
    Feed speed: 44 mm/s no-load screw speed at 85 % (toolhand_r2_checks.py)."""
    def __init__(self):
        self.segs = []; self.marks = []; t = 0.0
        v = 44.0 * 0.85; rise = (C.ARM_TOP0 - C.ARM_PARK_TOP) / v; push = C.STROKE / v
        def add(label, dur, sel, f):
            nonlocal t
            self.segs.append((t, t + dur, label, sel, f)); t += dur
        K = [0, 2]; ct = 0.0
        add("parked: five tools stored, barrel empty, arm parked under the wheel", 0.6, -1, lambda u: dict(ct=0.0, s=0.0, spin=0.0, rpm=0.0, arm=C.ARM_PARK_TOP))
        for n, k in enumerate(K):
            ct1 = -72.0 * k; ct0 = ct
            if abs(ct1 - ct0) > 1e-6:
                add("selector: worm turns the cylinder to tool %d" % k, 0.49 + 0.10, -1, lambda u, a=ct0, b=ct1: dict(ct=a + (b - a) * ss(u), s=0.0, spin=0.0, rpm=0.0, arm=C.ARM_PARK_TOP))
            ct = ct1
            add("arm up: screw lifts the arm to tool %d's flange" % k, rise, k, lambda u, c=ct: dict(ct=c, s=0.0, spin=0.0, rpm=0.0, arm=C.ARM_PARK_TOP + (C.ARM_TOP0 - C.ARM_PARK_TOP) * ss(u)))
            add("feed: arm pushes tool %d into the barrel" % k, push, k, lambda u, c=ct: dict(ct=c, s=C.STROKE * ss(u), spin=0.0, rpm=0.0, arm=C.ARM_TOP0 + C.STROKE * ss(u)))
            add("spin: three N20 pinions drive the barrel (tool %d working)" % k, 1.60, k, lambda u, c=ct: dict(ct=c, s=C.STROKE, spin=720.0 * u, rpm=75.0, arm=C.ARM_TOP0 + C.STROKE))
            add("pull-back: arm retracts, magnets bring tool %d home" % k, push, k, lambda u, c=ct: dict(ct=c, s=C.STROKE * (1 - ss(u)), spin=0.0, rpm=0.0, arm=C.ARM_TOP0 + C.STROKE * (1 - ss(u))))
            add("arm down: arm parks under the wheel", rise, -1, lambda u, c=ct: dict(ct=c, s=0.0, spin=0.0, rpm=0.0, arm=C.ARM_TOP0 - (C.ARM_TOP0 - C.ARM_PARK_TOP) * ss(u)))
        add("selector: turn back to the start", 0.49 + 0.10, -1, lambda u, a=ct: dict(ct=a * (1 - ss(u)), s=0.0, spin=0.0, rpm=0.0, arm=C.ARM_PARK_TOP))
        self.t = t
        def short(l):
            if l.startswith("parked"): return "park"
            if l.startswith("selector"): return "turn"
            if l.startswith("arm down"): return "arm down"
            w = l.split(":")[0].split(" ")[0]
            if l.startswith("arm up"): w = "arm up"
            return (w + (" " + l.split("tool ")[1][0] if "tool " in l else ""))
        for a, b, label, sel, f in self.segs:
            self.marks.append([short(label), round(a, 3)])

    def state(self, t):
        for i, (a, b, label, sel, f) in enumerate(self.segs):
            if t < b - 1e-9 or i == len(self.segs) - 1:
                return f(min(max((t - a) / (b - a), 0.0), 1.0)), label, sel


def groups_and_colours():
    B = C.base(); out = {}
    COLS = dict(frame="#3a3d44", motor="#1d3f8f", steel="#a9aeb6", carbon="#202226", belt="#151515", gear="#d5d7dc", cyl="#9aa6b4",
                barrel="#3d86d6", feed="#2f9a63", cart="#55595f", tool="#e39a2c", coupler="#8b9097", pcb="#2c6e3a")
    for n, (m, mat, kind) in B["fixed"].items():
        if n.startswith("hw_motor"): c, g, me = COLS["motor"], "servos", False
        elif n.startswith(("hw_xiao", "hw_driver")): c, g, me = COLS["pcb"], "servos", False
        elif n in ("feed_screw", "feed_gear_b") or n.startswith("feed_idler"): c, g, me = COLS["gear"], "feed", False
        elif n == "feed_base": c, g, me = COLS["feed"], "feed", False
        elif n in ("hw_pin_idler_0", "hw_pin_idler_1", "hw_brg_screw_top"): c, g, me = COLS["steel"], "feed", True
        elif n == "worm": c, g, me = COLS["gear"], "cylinder", False
        elif n == "hw_brg_worm": c, g, me = COLS["steel"], "cylinder", True
        elif n.startswith("pinion"): c, g, me = COLS["gear"], "barrel", False
        elif n.startswith("hw_brg"): c, g, me = COLS["steel"], "barrel", True
        elif n in ("rail", "rail_low"): c, g, me = COLS["feed"], "frame", False
        elif n.startswith("hw_post"): c, g, me = COLS["carbon"], "frame", False
        elif n in ("housing", "housing_top", "cap", "bulkhead"): c, g, me = COLS["frame"], "housing", False
        else: c, g, me = COLS["frame"], "frame", False
        out[n] = (m, c, g, me)
    out["cylinder"] = (B["cyl"], COLS["cyl"], "cylinder", False)
    out["carriage"] = (B["car"], COLS["feed"], "feed", False)
    out["spindle"] = (B["sp"], COLS["barrel"], "barrel", False)
    for k in range(C.P["n"]):
        out["cart%d" % k] = (B["carts"][k], COLS["cart"], "tools", False)
        out["tool%d" % k] = (B["tools"][k], COLS["tool"], "tools", True)
    import toolhand_r2_render as RN
    for n, m in RN.coupler_parts().items():
        out[n] = (m, COLS["coupler"], "coupler", False)
    return out


def pose(name, x):
    """4x4 from the reference mesh to the pose x = dict(ct, s, spin, sel)."""
    ct, s, spin, sel = x["ct"], x["s"], x["spin"], x["sel"]
    if name == "cylinder":
        return about(Rz(ct), C.CX, 0.0)
    if name == "carriage":
        return Tm(0, 0, x["arm"])
    zt = (x["arm"] - C.ARM_PARK_TOP) / C.P["screw_lead"] * 360.0                        # screw turns (deg) from park: 2 mm lead
    if name == "feed_screw":
        return about(Rz(zt), *C.GA)
    if name == "feed_idler_0":
        return about(Rz(-zt * C.P["gA_z"] / C.P["gI_z"]), *C.GI1)
    if name == "feed_idler_1":
        return about(Rz(zt * C.P["gA_z"] / C.P["gI_z"]), *C.GI2)
    if name == "feed_gear_b":
        return about(Rz(-zt * C.P["gA_z"] / C.P["gB_z"]), *C.GB)
    if name == "spindle":
        return Rz(spin)
    if name.startswith("pinion"):
        i = int(name[-1]); mx, my = C.motor_xy(C.MOTOR_ANG[i])
        return about(Rz(-spin * C.P["ring_z"] / C.P["pin_z"]), mx, my)
    for pre in ("cart", "tool"):
        if name.startswith(pre) and name[len(pre):].isdigit():
            j = int(name[len(pre):])
            if sel == j and s > 1e-9:
                return Tm(0, 0, C.P["z_cyl0"] + s) @ Rz(spin)
            th = 72.0 * j + ct; t = math.radians(th)
            return Tm(C.CX + C.E * math.cos(t), C.E * math.sin(t), C.P["z_cyl0"]) @ Rz(th)
    return np.eye(4)


def plots(chk, path):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    L = chk["loads"]; fig, ax = plt.subplots(2, 2, figsize=(15, 10.5), dpi=110)
    # 1: spin torque-speed
    Ts_ = L["spin: barrel stall torque, 3 N20 at eta 0.95 (N m) / coupler design twist 1.9 (eta 0.85 gives 1.14)"][0]
    a = ax[0, 0]; T = np.linspace(0, Ts_, 50); a.plot(T, 94.3 * (1 - T / Ts_), color="#1d6fb8", lw=2.2, label="3 x N20 100:1 at 12 V (stall %.2f N m at 0.95 efficiency)" % Ts_)
    for nm, Tq, rpm, c in (("drill", 0.15, 100, "#2f9a63"), ("screw", 0.30, 60, "#e0a33a"), ("seat", 1.00, 40, "#d2542d")):
        a.plot([Tq], [rpm], "o", color=c, ms=9); a.annotate("%s: wanted %d rpm at %.2f N m (line gives %.0f)" % (nm, rpm, Tq, 94.3 * (1 - Tq / Ts_)), (Tq, rpm), (8, -14), textcoords="offset points", fontsize=9)
    a.axvline(1.9, color="#888", ls="--"); a.text(1.88, 5, "coupler design twist 1.9 N m", rotation=90, ha="right", fontsize=9, color="#555")
    a.set(xlabel="barrel torque (N m)", ylabel="barrel speed (rpm)", title="Spin: torque-speed line and working points", xlim=(0, 2.0), ylim=(0, 105)); a.legend(loc="lower left", fontsize=9); a.grid(alpha=.3)
    # 2: margins (load / allowable), lower is better
    a = ax[0, 1]
    Lk = lambda p: [x for k_, x in L.items() if k_.startswith(p)][0]
    rows = [("selector wheel tooth, motor stall (30 MPa)", L["selector: wheel tooth stress at motor stall, z15 m1 b5, Y 0.222 (MPa)"] / 30.0),
            ("spin pinion tooth, one motor stall (30 MPa)", L["spin: pinion z12 m0.8 b6 tooth stress at one N20 stall, Y 0.2 (MPa) / ring z42 Y 0.36"][0] / 30.0),
            ("feed arm root bending at the 15 N current limit (30 MPa)", L["feed: arm root bending at 8 N / at the current limit 15 N / at motor stall (MPa); allowed 30"][1] / 30.0),
            ("feed arm root bending at motor stall (needs the limit)", L["feed: arm root bending at 8 N / at the current limit 15 N / at motor stall (MPa); allowed 30"][2] / 30.0),
            ("feed gear tooth z10, motor stall (30 MPa)", L["feed: gear tooth stress at motor stall, z10 m1 b2.0 Y 0.2 (MPa)"] / 30.0),
            ("pinion shaft bending (est. 200 MPa steel)", L["spin: tangential force on a pinion at stall (N); shaft bending, simply supported 9 mm, load 5 mm from the gearbox face (MPa)"][1] / 200.0),
            ("gearbox torque, seat move, 2 of 3 pinions sharing (20 kg mm)", L["spin: gearbox torque at the seat move / 20 kg mm limit, with 3 / 2 / 1 pinions carrying the load"][1]),
            ("selector gearbox at stall (20 kg mm)", L["selector: gearbox torque at stall / 20 kg mm limit"]),
            ("feed advance heat (4.8x the heat at 25 % torque; limit set at 4x, transient)", L["feed: advance under the 8 N push + 2 N friction: share of stall thrust, motor current (A), heat (W), heat / continuous guideline (x)"][3] / 4.0),
            ("selector sleeve strips at the 40 % current limit (30 MPa)", Lk("selector: sleeve strips")[1] / 30.0),
            ("selector tooth where a slit crosses the worm, 40 % limit (30 MPa)", Lk("selector: wheel torque path")[1] / 30.0),
            ("selector tooth where a slit crosses the worm, motor stall (30 MPa)", Lk("selector: wheel torque path")[0] / 30.0),
            ("feed 10 N advance vs lowest screw buckling load", 10.0 / Lk("feed: screw buckling")[0]),
            ("12 V pin, all five motors stalled (5.2 A)", L["12 V pin: all 5 N20 stalled (A) / rating 5.2 A"][0] / 5.2),
            ("coupler twist at spin stall (1.9 N m)", Ts_ / 1.9),
            ("selector chamber error vs bore tolerance", 2.3 / 2.4),
            ("selector chamber error vs arm slit tolerance", 2.3 / chk["3c chamber angle error the arm slits tolerate, + / - side (deg); the bulkhead bore tolerates 2.4"]["1"]),
            ("pull-back: friction need / magnet force at the ready gap", L["pull-back: needed to slide a cartridge home: friction of the 0.3 mm play in the chamber and barrel ribs, about 0.3 x 1 N side load (N, est.); margin (x)"][0] / L["pull-back: magnet pair force, face to face / at the 0.4 mm gap of the ready position (N, est.)"][1])]
    rows.sort(key=lambda r: r[1]); y = np.arange(len(rows))
    a.barh(y, [r[1] for r in rows], color=["#d2542d" if r[1] > 1 else "#e0a33a" if r[1] > 0.7 else "#39a0e0" for r in rows])
    a.set_yticks(y); a.set_yticklabels([r[0] for r in rows], fontsize=8.5); a.axvline(1.0, color="k", lw=1.2); a.set(xlabel="load / allowable (1.0 = limit)", title="Load margins at the worst case (lower is better)"); a.grid(alpha=.3, axis="x")
    for i, r in enumerate(rows): a.text(r[1] + 0.01, i, "%.2f" % r[1], va="center", fontsize=8)
    # 3: mass
    a = ax[1, 0]; tab = json.load(open(os.path.join(HERE, "toolhand_r2_parts.json")))
    tab = tab if isinstance(tab, list) else tab.get("parts", tab.get("table", []))
    buckets = {}
    for r in tab:
        n = r["part"]
        k = ("printed: housing + top + bulkhead + cap" if n in ("housing", "housing_top", "bulkhead", "cap") else "printed: rear plate + rail" if n in ("rear_plate", "rail", "rail_low") else
             "printed: cylinder + worm" if n in ("cylinder", "worm") else "printed: spindle + pinions" if n in ("spindle",) or n.startswith("pinion") else
             "printed: feed base, screw, gears, arm" if n in ("carriage", "feed_base", "feed_screw", "feed_gear_b") or n.startswith("feed_idler") else "printed: cartridges" if n.startswith("cartridge") else
             "N20 motors" if n.startswith("hw_motor") else "tools" if n.startswith("tool") else "electronics" if n.startswith(("hw_xiao", "hw_driver", "hall")) else
             "bearings, pins, screws, magnets" if (r["kind"] == "bought") else "other printed")
        buckets[k] = buckets.get(k, 0) + r["mass_g"]
    ks = sorted(buckets, key=buckets.get); a.barh(range(len(ks)), [buckets[k] for k in ks], color="#6a7fa8")
    a.set_yticks(range(len(ks))); a.set_yticklabels(ks, fontsize=9)
    for i, k in enumerate(ks): a.text(buckets[k] + 1, i, "%.0f g" % buckets[k], va="center", fontsize=9)
    a.set(xlabel="g", title="Mass %.0f g (R2 first build 287.5 g; rev 1 as built 347 g)" % chk["mass (g)"]); a.grid(alpha=.3, axis="x")
    # 4: clearances
    a = ax[1, 1]; g = chk["5 min gaps (mm)"]; ks = sorted(g, key=g.get)[:14]
    a.barh(range(len(ks)), [g[k] for k in ks], color=["#d2542d" if g[k] < 0.3 else "#e0a33a" if g[k] < 0.6 else "#39a0e0" for k in ks])
    a.set_yticks(range(len(ks))); a.set_yticklabels(ks, fontsize=8.5)
    for i, k in enumerate(ks): a.text(g[k] + 0.02, i, "%.2f" % g[k], va="center", fontsize=8)
    a.set(xlabel="minimum gap (mm)", title="Tightest 14 clearances (all sweeps: no overlap)"); a.grid(alpha=.3, axis="x")
    fig.suptitle("R2-lite revolver tool hand (3 spin N20, central lead-screw feed): drive loads, margins, mass and clearances (CAD checks)", fontsize=14)
    fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(path); plt.close(fig)


def main():
    parts = groups_and_colours(); names = list(parts); TL = Timeline()
    ts = np.arange(0.0, TL.t, 1.0 / FPS); frames = np.zeros((len(ts), len(names), 12), np.float32); hud = []
    for i, t in enumerate(ts):
        x, label, sel = TL.state(t); x = dict(x, sel=sel)
        for j, n in enumerate(names):
            frames[i, j] = pose(n, x)[:3, :4].reshape(-1)
        hud.append(dict(k=sel, ph=label, cyl=round(x["ct"], 1), s=round(x["s"], 1), spin=round(x["spin"] % 360.0, 0), rpm=x["rpm"]))
    P_ = []
    for n in names:
        m, col, g, metal = parts[n]
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(np.float32); Fc = np.asarray(me.tri_verts).astype(np.uint32)
        P_.append(dict(n=n, g=g, c=col, metal=bool(metal), o=1.0, v=base64.b64encode(V.tobytes()).decode(), t=base64.b64encode(Fc.tobytes()).decode()))
    chk = json.load(open(os.path.join(HERE, "toolhand_r2_checks.json"))); L = chk["loads"]
    data = dict(names=names, parts=P_, nf=len(ts), fps=FPS, frames=base64.b64encode(frames.tobytes()).decode(), hud=hud, marks=TL.marks,
                meta=dict(stroke=C.STROKE, T=round(TL.t, 2), mass=chk["mass (g)"], tip=chk["tool tip from the hand base (mm)"], reach=chk["widest reach from the axis (mm)"],
                          top=chk["body top (mm, without tools)"]))
    os.makedirs(SITE, exist_ok=True)
    with open(os.path.join(SITE, "sim_data.js"), "w") as f:
        f.write("window.SIM=" + json.dumps(data, separators=(",", ":")) + ";")
    open(os.path.join(SITE, "index.html"), "w").write(open(os.path.join(HERE, "toolhand_r2_viewer_template.html")).read())
    plots(chk, os.path.join(HERE, "toolhand_r2_plots.png"))
    import shutil; shutil.copy(os.path.join(HERE, "toolhand_r2_plots.png"), os.path.join(SITE, "plots.png"))
    print(len(names), "parts,", len(ts), "frames,", round(os.path.getsize(os.path.join(SITE, "sim_data.js")) / 1e6, 2), "MB")


if __name__ == "__main__":
    main()
