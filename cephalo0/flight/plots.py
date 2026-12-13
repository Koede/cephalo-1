"""PNG plots of the flight study.  python3 plots.py  (needs the json and npz files made by the other scripts; about 20 s).
Writes plot_*.png in this folder.  Matplotlib, Agg backend.  Palette: the validated reference categorical slots (blue, orange, aqua, violet, red),
text and grid inks as in the dataviz reference.  Thin lines, direct labels where there is room, a legend always for two or more series."""
import os, sys, json, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
BLUE, ORANGE, AQUA, VIOLET, RED, YEL, GREY = "#257de0", "#f47230", "#00b894", "#6a4ce2", "#ec4647", "#f2a600", "#666666"
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "text.color": INK,
                     "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.titlesize": 10, "axes.titleweight": "normal", "axes.titlelocation": "left", "legend.frameon": False, "lines.linewidth": 1.5,
                     "figure.facecolor": "white", "axes.facecolor": "white", "savefig.facecolor": "white"})
J = lambda n: json.load(open(os.path.join(HERE, n)))
def save(fig, name):
    fig.savefig(os.path.join(HERE, name), dpi=130, bbox_inches="tight"); plt.close(fig); print("wrote", name)
def npz(name):
    p = os.path.join(HERE, f"sim_{name}.npz")
    if not os.path.exists(p): return None
    d = np.load(p); c = list(d["cols"]); a = d["data"]
    return {n: a[:, i] for i, n in enumerate(c)}

def plot_aero_agreement():
    d = J("test_aero_agreement.json")
    fig, ax = plt.subplots(figsize=(7, 3.2))
    labels = [f"m {r['ref']['m']}, kappa {r['ref']['kappa']}" for r in d]
    x = np.arange(len(d)); w = 0.2
    for k, (key, col) in enumerate((("rA", BLUE), ("rB", ORANGE), ("Q", AQUA), ("P", VIOLET))):
        diff = [100 * (r["mine"][key] / r["ref"][key] - 1) for r in d]
        ax.bar(x + (k - 1.5) * w, diff, w * 0.9, color=col, label={"rA": "rpm A", "rB": "rpm B", "Q": "torque", "P": "power"}[key])
    ax.axhline(0, color=AXIS, lw=1); ax.set_xticks(x); ax.set_xticklabels(labels, rotation=15, ha="right")
    ax.set_ylabel("aero.py minus repo, %"); ax.set_title("aero.py against rotor/coax_bands_out.txt (rounded repo figures)")
    ax.legend(ncol=4, loc="upper left", bbox_to_anchor=(0, 1.02)); save(fig, "plot_aero_agreement.png")

def plot_mass_loop():
    ml = J("mass_loop.json"); cs = ml["cases"]
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.8), layout="constrained")
    names = ["study_published_planning_173g", "study_BEMT_173g", "study_BEMT_real_motors", "plan_real_motors", "plan_real_motors_hingescale", "design", "design_80Wh"]
    short = ["study, 173 g\ndrives", "BEMT power\n173 g", "BEMT power\nmotors sized", "plan power\nmotors sized", "real hinge\ntip scale", "DESIGN\n+ steering", "80 Wh\npack"]
    m = [cs[n]["m"] for n in names]; hm = [cs[n]["hover_min"] for n in names]
    ax = axs[0]
    ax.bar(range(len(names)), m, color=[BLUE] * 5 + [ORANGE, BLUE], width=0.7)
    for i, v in enumerate(m): ax.text(i, v + 0.04, f"{v:.2f}", ha="center", fontsize=8)
    ax.set_xticks(range(len(names))); ax.set_xticklabels(short, fontsize=7); ax.set_ylim(3.0, 5.4); ax.set_ylabel("mass, kg"); ax.set_title("Mass at consistency (drives sized from torque)")
    ax = axs[1]
    ax.bar(range(len(names)), hm, color=[BLUE] * 5 + [ORANGE, BLUE], width=0.7)
    for i, v in enumerate(hm): ax.text(i, v + 0.06, f"{v:.2f}", ha="center", fontsize=8)
    ax.set_xticks(range(len(names))); ax.set_xticklabels(short, fontsize=7); ax.set_ylabel("hover time, min"); ax.set_title("Hover time (60 Wh pack, 80 % usable; last bar 80 Wh)")
    save(fig, "plot_mass_loop.png")

def plot_envelope():
    p = J("flight_params.json"); e = p["envelope_vs_mass"]
    m = [r["mass_kg"] for r in e]
    fig, axs = plt.subplots(1, 4, figsize=(13, 3.4), layout="constrained")
    ax = axs[0]
    ax.plot(m, [r["rotor_A"]["rpm"] for r in e], color=BLUE, label="rotor A"); ax.plot(m, [r["rotor_B"]["rpm"] for r in e], color=ORANGE, label="rotor B")
    ax.plot(m, [r["bemt_only"]["rpm_A"] for r in e], color=BLUE, ls="--", lw=1); ax.plot(m, [r["bemt_only"]["rpm_B"] for r in e], color=ORANGE, ls="--", lw=1)
    ax.set_title("Speed (dashed: BEMT-only polar)"); ax.set_ylabel("rpm"); ax.legend(loc="upper left")
    ax = axs[1]
    ax.plot(m, [r["rotor_A"]["torque_Nm"] for r in e], color=BLUE, label="planning polar"); ax.plot(m, [r["bemt_only"]["torque_each_Nm"] for r in e], color=BLUE, ls="--", lw=1, label="BEMT-only")
    ax.axhline(3.6, color=RED, lw=1); ax.text(3.82, 3.64, "peak 3.6 N m", color=INK2, fontsize=8)
    ax.axhline(p["motor_requirements"]["per_motor"]["continuous_180s_torque_Nm"], color=GREY, lw=1, ls=":"); ax.text(3.82, p["motor_requirements"]["per_motor"]["continuous_180s_torque_Nm"] + 0.04, "180 s rating at 4.75 kg", color=INK2, fontsize=8)
    ax.set_title("Torque per rotor"); ax.set_ylabel("N m"); ax.set_ylim(1.5, 3.9); ax.legend(loc="lower right")
    ax = axs[2]
    ax.plot(m, [r["shaft_power_W"] for r in e], color=BLUE, label="planning polar"); ax.plot(m, [r["bemt_only"]["shaft_power_W"] for r in e], color=BLUE, ls="--", lw=1, label="BEMT-only")
    ax.set_title("Shaft power, both rotors"); ax.set_ylabel("W"); ax.legend(loc="upper left")
    ax = axs[3]
    ax.plot(m, [r["bus_current_A"] for r in e], color=ORANGE, label="planning polar"); ax.plot(m, [r["bemt_only"]["bus_current_A"] for r in e], color=ORANGE, ls="--", lw=1, label="BEMT-only")
    ax.set_title("Bus current at 21 V, eta 0.72"); ax.set_ylabel("A"); ax.legend(loc="upper left")
    for ax in axs: ax.set_xlabel("mass, kg"); ax.axvline(4.75, color=AXIS, lw=0.8)
    save(fig, "plot_envelope.png")

def plot_stability():
    s = J("stability.json")
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.4), layout="constrained")
    ax = axs[0]
    z = [r["z_cg"] * 1e3 for r in s["cg_sweep"]]
    ax.plot(z, [r["maxre"] for r in s["cg_sweep"]], color=ORANGE, marker="o", ms=3, label="slow x-y mode")
    ax.plot(z, [r["modes"][1][0] for r in s["cg_sweep"]], color=BLUE, marker="o", ms=3, label="second mode")
    ax.axhline(0, color=AXIS); ax.axvline(-58, color=GREY, ls=":"); ax.text(-56, 0.05, "design CG", fontsize=8, color=INK2)
    ax.set_xlabel("CG height from ball centre, mm"); ax.set_ylabel("Re(lambda), 1/s"); ax.set_title("CG height: small effect"); ax.legend(loc="upper right")
    ax = axs[1]
    h = [r["h"] for r in s["h_sweep"]]
    ax.plot(h, [r["modes"][0][0] for r in s["h_sweep"]], color=ORANGE, marker="o", ms=3, label="least stable mode")
    ax.axhline(0, color=AXIS); ax.set_xlabel("net spin momentum h = I_A OmA - I_B OmB, N m s"); ax.set_ylabel("Re(lambda), 1/s"); ax.set_title("Spin balance: h = 0 by ballast"); ax.legend(loc="upper right")
    ax = axs[2]
    pts = [r["modes"] for r in s["cg_sweep"]]
    ax.scatter([m[0][0] for m in pts], [m[0][1] for m in pts], s=12, color=ORANGE, label="x-y mode")
    ax.scatter([m[1][0] for m in pts], [m[1][1] for m in pts], s=12, color=BLUE, label="second mode")
    ax.axvline(0, color=AXIS); ax.set_xlabel("real part, 1/s"); ax.set_ylabel("imaginary part, rad/s"); ax.set_title("Eigenvalues across the CG sweep"); ax.legend(loc="upper right")
    save(fig, "plot_stability.png")

def plot_steering():
    sj = J("steering.json")
    opts = [("differential rpm (pitch/roll)", 0.0, GREY, "none"),
            ("1P cyclic by servo (per deg)", sj["cyclic_Nm_per_deg_pair"], RED, "no actuator or axis"),
            ("swashplate, +-6 deg", 6 * sj["cyclic_Nm_per_deg_pair"], RED, "needs feathering bearings"),
            ("flaps, +-10 deg", 10 * sj["flap_Nm_per_deg_pair"], RED, "no 26 Hz actuator"),
            ("slipstream vanes (6 cm2 pair)", sj["vane_pair_Nm_6cm2"], YEL, "needs a retractable tail"),
            ("moving mass 0.44 kg x 30 mm (PICK)", 0.44 * 9.81 * 0.030, BLUE, "buildable now")]
    fig, ax = plt.subplots(figsize=(8, 3.4))
    for i, (n, v, c, note) in enumerate(opts):
        ax.barh(i, max(v, 1e-3), color=c, height=0.6)
        ax.text(max(v, 1e-3) * 1.15, i, f"{v:.3f} N m   {note}", va="center", fontsize=8)
    ax.set_yticks(range(len(opts))); ax.set_yticklabels([o[0] for o in opts]); ax.set_xscale("log"); ax.set_xlim(1e-3, 60)
    for need, lab in ((0.045, "1 mm CG error"), (0.089, "2 mm"), (0.178, "4 mm")):
        ax.axvline(need, color=GREY, ls=":", lw=1); ax.text(need * 0.93, len(opts) - 0.45, lab, fontsize=7, color=INK2, rotation=90, ha="right", va="bottom")
    ax.invert_yaxis(); ax.set_xlabel("moment authority about the CG, N m (log scale)"); ax.set_title("Steering authority against need")
    save(fig, "plot_steering.png")

def tilt_deg(r): return np.degrees(np.hypot(r["theta"], r["phi"]))

def plot_hover_impulse():
    h = npz("hover"); im = npz("impulse")
    if h is None or im is None: return
    fig, axs = plt.subplots(2, 3, figsize=(12, 5.5), sharex="col", layout="constrained")
    for col, (r, ttl) in enumerate(((h, "Hover hold"), (im, "Impulse at 4 s: q +0.6, p -0.4 rad/s, u +0.15 m/s"))):
        axs[0, col].plot(r["t"], r["x"], color=BLUE, label="x"); axs[0, col].plot(r["t"], r["y"], color=ORANGE, label="y"); axs[0, col].set_ylabel("position, m"); axs[0, col].set_title(ttl); axs[0, col].legend(loc="upper right")
        axs[1, col].plot(r["t"], np.degrees(r["theta"]), color=BLUE, label="pitch"); axs[1, col].plot(r["t"], np.degrees(r["phi"]), color=ORANGE, label="roll"); axs[1, col].set_ylabel("tilt, deg"); axs[1, col].set_xlabel("time, s"); axs[1, col].legend(loc="upper right")
    ax = axs[0, 2]; ax.plot(h["t"], h["dx"] * 1e3, color=BLUE, label="slide x"); ax.plot(h["t"], h["dy"] * 1e3, color=ORANGE, label="slide y"); ax.axhline(30, color=RED, lw=0.8); ax.axhline(-30, color=RED, lw=0.8)
    ax.set_title("Moving mass, hover run (limit +-30 mm)"); ax.set_ylabel("mm"); ax.legend(loc="upper right")
    ax = axs[1, 2]; ax.plot(h["t"], h["belly"], color=AQUA, label="belly height"); ax.plot(h["t"], h["OmA"] * 30 / math.pi / 1000, color=VIOLET, label="rotor A, krpm"); ax.set_xlabel("time, s"); ax.set_title("Height and speed, hover run"); ax.legend(loc="center right")
    save(fig, "plot_sim_hover_impulse.png")

def plot_draught():
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.6), layout="constrained")
    cols = {"0.3": BLUE, "1.0": AQUA, "1.5": ORANGE, "2.0": RED}
    for u, c in cols.items():
        r = npz(f"draught_{u}")
        if r is None: continue
        axs[0].plot(r["t"], r["x"], color=c, label=f"{u} m/s"); axs[1].plot(r["t"], r["dx"] * 1e3, color=c, label=f"{u} m/s"); axs[2].plot(r["t"], np.degrees(r["theta"]), color=c, label=f"{u} m/s")
    axs[0].set_title("Downwind position x (draught from 4 s)"); axs[0].set_ylabel("m"); axs[0].legend(loc="upper left")
    axs[1].set_title("Slide x (limit 30 mm)"); axs[1].set_ylabel("mm"); axs[1].axhline(-30, color=RED, lw=0.8)
    axs[2].set_title("Pitch"); axs[2].set_ylabel("deg")
    for a in axs: a.set_xlabel("time, s")
    save(fig, "plot_sim_draught.png")

def plot_takeoff():
    c = npz("takeoff_cup25_mu0.05"); b = npz("takeoff_bare_floor_mu0.6"); sl = npz("takeoff_slick_floor_mu0.05")
    if c is None: return
    fig, axs = plt.subplots(2, 2, figsize=(11, 6.5), layout="constrained")
    ax = axs[0, 0]; ax.plot(c["t"], c["belly"], color=BLUE, label="belly height"); ax.set_ylabel("m", color=INK2); ax.set_title("Belly take-off with a launch cup (25 mm slack)")
    ax2 = ax.twinx(); ax2.plot(c["t"], c["OmA"] * 30 / math.pi, color=ORANGE, label="rotor A rpm"); ax2.set_ylabel("rpm"); ax2.grid(False); ax.set_xlabel("time, s")
    h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels(); ax.legend(h1 + h2, l1 + l2, loc="upper left")
    ax = axs[0, 1]; ax.plot(c["t"], np.degrees(c["theta"]), color=BLUE, label="pitch"); ax.plot(c["t"], np.degrees(c["phi"]), color=ORANGE, label="roll"); ax.set_title("Tilt, cup case"); ax.set_ylabel("deg"); ax.legend(loc="upper right"); ax.set_xlabel("time, s")
    ax = axs[1, 0]
    ax.plot(c["t"], c["x"], color=BLUE, label="cup: x"); ax.plot(c["t"], c["y"], color=ORANGE, label="cup: y")
    if sl is not None: ax.plot(sl["t"], sl["x"], color=BLUE, ls="--", lw=1, label="slick floor: x")
    ax.set_title("Position after lift-off"); ax.set_ylabel("m"); ax.legend(loc="upper left"); ax.set_xlabel("time, s")
    ax = axs[1, 1]
    if b is not None:
        ax.plot(b["t"], np.degrees(b["theta"]), color=RED, label="bare floor, mu 0.6: pitch"); ax.plot(b["t"], np.degrees(b["phi"]), color=VIOLET, label="bare floor: roll")
        ax.plot(b["t"], b["OmA"] * 30 / math.pi / 25, color=ORANGE, lw=1, label="rotor A speed, rpm / 25")
    ax.set_title("Bare floor: the ball topples once thrust passes about 18 N"); ax.set_ylabel("deg"); ax.legend(loc="upper left"); ax.set_xlabel("time, s")
    save(fig, "plot_sim_takeoff.png")

def plot_landing_climb_yaw():
    l = npz("landing_bare_floor_mu0.6"); cl = npz("climb"); y = npz("yaw")
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.6), layout="constrained")
    if l is not None:
        ax = axs[0]; ax.plot(l["t"], l["belly"], color=BLUE, label="belly height, m"); ax.plot(l["t"], l["OmA"] * 30 / math.pi / 1000, color=ORANGE, label="rotor A, krpm"); ax.plot(l["t"], np.degrees(np.hypot(l["theta"], l["phi"])) / 10, color=RED, lw=1, label="tilt, deg / 10")
        ax.set_xlim(9, 20); ax.set_title("Landing on a bare floor (land command at 10 s)"); ax.set_xlabel("time, s"); ax.legend(loc="upper left", fontsize=7)
    if cl is not None:
        ax = axs[1]; ax.plot(cl["t"], cl["belly"], color=BLUE, label="belly height"); ax.plot(cl["t"], cl["z_hat"], color=ORANGE, lw=1, label="estimate"); ax.set_title("Climb 0.8 to 1.8 m at 0.25 m/s, descent to 0.5 m"); ax.set_xlabel("time, s"); ax.set_ylabel("m"); ax.legend(loc="upper right")
    if y is not None:
        ax = axs[2]; ax.plot(y["t"], np.degrees(y["psi"]), color=BLUE, label="heading"); ax.axhline(90, color=GREY, ls=":"); ax.set_title("Yaw: 90 deg step at 3 s, 1 rad/s kick at 8 s"); ax.set_xlabel("time, s"); ax.set_ylabel("deg")
        ax2 = ax.twinx(); ax2.plot(y["t"], y["OmA_cmd"] * 30 / math.pi, color=ORANGE, lw=1, label="rotor A cmd, rpm"); ax2.grid(False)
        h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels(); ax.legend(h1 + h2, l1 + l2, loc="lower right")
    save(fig, "plot_sim_landing_climb_yaw.png")

def plot_sweeps():
    cgs = [0.0, 0.002, 0.0025, 0.003, 0.0045]
    rows = []
    for cg in cgs:
        r = npz(f"sweep_cg_{cg}")
        if r is None: continue
        m = r["t"] > 8
        rows.append((cg * 1e3, float(np.mean(r["dx"][m])) * 1e3 if m.any() else float("nan"), float(np.sqrt(np.mean(r["x"][m] ** 2))) if m.any() else float("nan"), float(r["t"][-1])))
    if not rows: return
    fig, axs = plt.subplots(1, 2, figsize=(9, 3.4), layout="constrained")
    x = [r[0] for r in rows]
    axs[0].plot(x, [r[1] for r in rows], color=BLUE, marker="o", ms=4, label="mean slide x"); axs[0].axhline(-30, color=RED, lw=0.9); axs[0].text(0.05, -29, "slide limit -30 mm", color=INK2, fontsize=8, va="top")
    axs[0].set_xlabel("CG offset from the mast axis, mm (y offset 0.6 of it)"); axs[0].set_ylabel("mm"); axs[0].set_title("Slide needed to cancel the CG offset")
    axs[1].plot(x, [r[2] for r in rows], color=ORANGE, marker="o", ms=4); axs[1].set_xlabel("CG offset, mm"); axs[1].set_ylabel("x rms from 8 s, m (a run that ends early is lost)"); axs[1].set_title("Position holding against CG offset")
    for r in rows:
        if r[3] < 19.5: axs[1].annotate("lost", (r[0], 0.0), color=RED, fontsize=8, ha="center")
    save(fig, "plot_sim_sweeps.png")

if __name__ == "__main__":
    for f in (plot_aero_agreement, plot_mass_loop, plot_stability, plot_steering, plot_hover_impulse, plot_draught, plot_takeoff, plot_landing_climb_yaw, plot_sweeps, plot_envelope):
        try: f()
        except Exception as e: print("plot failed:", f.__name__, repr(e))
