"""Rev 6.1, item 2: coupler analysis.  Reads the S2 sweep (phys6/out/S2_play_p.json) and the one-arm static test (coupler/static_test_*.json) and writes
  coupler/coupler_lost_motion.png   stand-up lift and the four foot loads against the lost motion of the coupler, and the A leg-end angle error against the analytic expectation
  coupler/coupler_analysis_out.txt  the numbers and the tolerated lost motion (criteria written here, before the sweep was read)
python3 coupler/coupler_analysis.py   (2 s; needs the S2 sweep to have run: cd phys6; REV6_TAG=_p python3 s2_play.py 0.0,0.02,0.05,0.1,0.3,0.86,0.02k1e6,0.02k1e7)
Criteria for the tolerated lost motion (fixed before reading the sweep; they are the S2 criteria of rev 6 plus P10):
  T1 stand-up completes, belly height >= 50 mm
  T2 tilt peak <= 8 deg
  T3 every foot load between 5 N and 20 N at the end (ideal 12.9 N = 5.26 kg / 4 feet)
  T4 crank torque peak <= 80 % of the 4.9 N m stall of the STS3250 (3.92 N m)
"""
import os, sys, json
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); REV6 = os.path.dirname(HERE)
OUT = os.path.join(REV6, "phys6", "out"); DLDTH = 0.1140          # mm of coupler length per deg of exit hinge at the leg end [calc, rev6_coupler.py / static_test]
S = json.load(open(os.path.join(OUT, "S2_play_p.json")))
S.update({k: v for k, v in json.load(open(os.path.join(OUT, "S2_play_pk.json"))).items() if k != "0.02k1e8"})      # 0.02k1e8 (100 kN/mm slide) is numerically unstable in this model (armature 0.3 kg, dt 0.2 ms): not used
ST6 = json.load(open(os.path.join(HERE, "static_test_stage6.json")))["rows"]; ST61 = json.load(open(os.path.join(HERE, "static_test_rev61.json")))["rows"]
lines = []; P = lambda s: (lines.append(s), print(s))
P("S2 stand-up (sync, mu 0.6) against the coupler lost motion, rev 6.1 model [sim]")
P("play mm | lift mm | feet A0 B1 A2 B3 (N) | tilt deg | crank peak A/B (N m) | coupler peak A/B (N) | A leg end / B body hinge at end (deg) | T1 T2 T3 T4")
rows = []
for k, A in S.items():
    ft = [A["foot_F_end_N"][a] for a in "0123"]; cr = A["crank_torque_peak_Nm"]; cp = A["coupler_peak_N"]; q = A["q_end_deg"]
    t1 = A["belly_height_mm"] >= 50 and A["swing"]["swing"]["ok"]; t2 = A["tilt_peak_deg"] <= 8.0; t3 = min(ft) > 5 and max(ft) < 20; t4 = max(cr.values()) <= 0.8 * 4.9
    rows.append((k, A, ft, t1, t2, t3, t4))
    P(f"{k:>9s} | {A['belly_height_mm']:6.1f} | {ft[0]:5.1f} {ft[1]:5.1f} {ft[2]:5.1f} {ft[3]:5.1f} | {A['tilt_peak_deg']:4.1f} | {cr['0']:.2f} / {cr['1']:.2f} | {cp['0']:.0f} / {cp['1']:.0f} | {q['0']['2']:.2f} / {q['1']['0']:.2f} | {int(t1)} {int(t2)} {int(t3)} {int(t4)}")
pure = [r for r in rows if r[0].replace(".", "").isdigit()]
elast = [r for r in rows if "k" in r[0]]
ok = [float(r[0]) for r in pure if r[3] and r[4] and r[5] and r[6]]; bad = [float(r[0]) for r in pure if not (r[3] and r[4] and r[5] and r[6])]
tol = max(ok) if ok else None
P(f"Plays that pass T1..T4: {sorted(ok)} mm; plays that fail: {sorted(bad)} mm")
P(f"Tolerated lost motion (largest passing value of the sweep): {tol} mm total [sim].  Design value of the cone seat with Belleville stack: 0.020 mm worst case [calc, assumed tolerances, rev6_coupler.py].")
for r in elast: P(f"Play 0.02 mm with a chain stiffness of {float(r[0].split('k')[1]) / 1e6:g} kN/mm (label {r[0]}; slide in series, 1e6 N/m = 1 kN/mm [assumed values]): T1..T4 = {int(r[3])} {int(r[4])} {int(r[5])} {int(r[6])}")
P("The 100 kN/mm run (0.02k1e8) is numerically unstable in this model (slide armature 0.3 kg, dt 0.2 ms): not used.  Feet in the 5 to 20 N band need a chain stiffness of 30 kN/mm or more at 0.02 mm play (A feet 20.0 N, B feet 5.7 N: on the edge); rigid links give 17.3 / 8.4 N.")
# stiffness budget of the real chain [calc, E from recall, section assumed]: plates in parallel, pin bearings in series
E = dict(PETG=2.0e3, Al6061=69e3, steel=200e3, bronze=100e3)          # N/mm2 [recall]
Lc = 50.696; Asec = 2 * 5.0 * 3.0                                      # coupler length (CAD); two plates of 5 x 3 mm [assumed section; the CAD coupler plate is 9 g crank + coupler]
Lb = 5.0                                                               # bearing length of a Ø3 pin in the lug (as rev6_coupler.py) [assumed]
def kser(*ks): return 1.0 / sum(1.0 / k for k in ks)
for name, Epl, Ebear in (("Al plates, pins in bronze inserts", E["Al6061"], E["bronze"]), ("steel plates, pins in bronze inserts", E["steel"], E["bronze"]), ("Al plates, lever pin bearing directly in the printed PETG lug", E["Al6061"], E["PETG"])):
    kp = Epl * Asec / Lc / 1e3; kb = 0.5 * Ebear * Lb / 1e3
    P(f"  chain stiffness, {name}: plates {kp:.0f} kN/mm, one pin bearing {kb:.0f} kN/mm (2 bearings if the crank pin is also soft; here one soft + one steel-steel at 250), total {kser(kp, kb, 250.0):.1f} kN/mm [calc, E [recall], section [assumed]]")
P("Analytic expectation of the A leg-end angle error for a lost motion s (rigid links, ideal pins): s / 2 / dL/dtheta, dL/dtheta = %.4f mm/deg [calc]" % DLDTH)
fig, ax = plt.subplots(1, 4, figsize=(20, 4.6))
cx = [float(r[0]) for r in pure]; o = np.argsort(cx); cx = np.array(cx)[o]
lift = np.array([r[1]["belly_height_mm"] for r in pure])[o]; fa = np.array([np.mean([r[2][0], r[2][2]]) for r in pure])[o]; fb = np.array([np.mean([r[2][1], r[2][3]]) for r in pure])[o]
xl = np.maximum(cx, 0.004)          # 0 on the log axis
ax[0].semilogx(xl, lift, "o-", color="#1f77b4"); ax[0].axhline(50, color="0.5", ls="--", lw=1); ax[0].set_ylabel("stand-up lift, belly height (mm)"); ax[0].set_xlabel("coupler lost motion, total (mm; 0 plotted at 0.004)")
ax[0].set_title("S2 lift against lost motion"); ax[0].text(0.005, 50.6, "50 mm criterion", color="0.4", fontsize=8)
ax[1].semilogx(xl, fa, "s-", color="#d62728", label="A feet (arms 0, 2)"); ax[1].semilogx(xl, fb, "^-", color="#2ca02c", label="B feet (arms 1, 3)")
ax[1].axhspan(5, 20, color="0.9"); ax[1].axhline(12.9, color="0.5", ls=":", lw=1); ax[1].text(0.0042, 13.4, "ideal 12.9 N", color="0.4", fontsize=8)
ax[1].set_xlabel("coupler lost motion, total (mm; 0 plotted at 0.004)"); ax[1].set_ylabel("foot load at the end of the stand-up (N)"); ax[1].set_title("Foot loads (grey band 5 to 20 N)"); ax[1].legend(fontsize=8)
el = [(float(r[0].split("k")[1]) / 1e6, r) for r in rows if "k" in r[0]]; el.sort(key=lambda t: t[0])
if el:
    kx = [t[0] for t in el]; ka = [np.mean([t[1][2][0], t[1][2][2]]) for t in el]; kb = [np.mean([t[1][2][1], t[1][2][3]]) for t in el]
    r0 = [r for r in rows if r[0] == "0.02"][0]; kx.append(300.0); ka.append(np.mean([r0[2][0], r0[2][2]])); kb.append(np.mean([r0[2][1], r0[2][3]]))
    ax[2].semilogx(kx, ka, "s-", color="#d62728", label="A feet"); ax[2].semilogx(kx, kb, "^-", color="#2ca02c", label="B feet"); ax[2].axhspan(5, 20, color="0.9"); ax[2].axhline(12.9, color="0.5", ls=":", lw=1)
    ax[2].text(300, 3.2, "rigid links", ha="center", fontsize=8, color="0.4"); ax[2].set_xlabel("axial stiffness of the coupler chain (kN/mm), 0.02 mm play"); ax[2].set_ylabel("foot load (N)"); ax[2].set_title("Elasticity of the chain (slide in series) [assumed values]"); ax[2].legend(fontsize=8)
for rowsx, lab, col in ((ST6, "stage 6 model, 13 N foot", "#999999"), (ST61, "rev 6.1 model, 13 N foot", "#1f77b4")):
    pts = [(r["play_total_mm"], r["shift_deg"]) for r in rowsx if abs(r["F_N"] - 13.0) < 1e-6]
    ax[3].plot([max(p[0], 0.004) for p in pts], [p[1] for p in pts], "o-", color=col, label=lab)
ps = np.array([0.004, 0.0105, 0.02, 0.05, 0.1, 0.3]); ax[3].plot(ps, np.where(ps < 0.005, 0, ps) / 2 / DLDTH, "k--", label="analytic: s / 2 / (dL/dtheta)")
ax[3].set_xscale("log"); ax[3].set_yscale("symlog", linthresh=0.01); ax[3].set_xlabel("coupler lost motion, total (mm)"); ax[3].set_ylabel("A leg-end angle error (deg)"); ax[3].set_title("One-arm static test: model against analytic"); ax[3].legend(fontsize=7)
fig.tight_layout(); fig.savefig(os.path.join(HERE, "coupler_lost_motion.png"), dpi=130)
open(os.path.join(HERE, "coupler_analysis_out.txt"), "w").write("\n".join(lines) + "\n")
