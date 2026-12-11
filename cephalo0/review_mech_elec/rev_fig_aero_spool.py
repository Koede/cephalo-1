"""Figures: (1) hover torque per rotor from the reviewer BEM for four polars, with and without a coaxial wake term, against the 3.6 N m ESC limit;
(2) spool-up bus minimum at SOC 15 percent for pack resistance 40 mohm (design) and 60 mohm against the 26.4 V criterion."""
import json, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
D = "/home/user/cephalo-1/cephalo0/review_mech_elec/"
rows = json.load(open(D + "rev_aero_bem.json"))
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
labs = []
for r in rows:
    if r["theta"] != 16.0: continue
    labs.append((r["polar"][:22] + (" +wake" if r["wake_gain"] else ""), max(r["QA"], r["QB"]), r["P"], r["rpmA"], r["rpmB"]))
x = range(len(labs))
ax[0].bar(x, [l[1] for l in labs], color=["#1b6ca8" if "wake" not in l[0] else "#d9822b" for l in labs])
ax[0].axhline(3.6, color="r", ls="--"); ax[0].text(0, 3.65, "ESC torque limit 3.6 N m", color="r", fontsize=8)
ax[0].axhline(2.74, color="k", ls=":"); ax[0].text(0, 2.78, "engineer 2.74 N m (rev 6.1)", fontsize=8)
ax[0].set_xticks(list(x)); ax[0].set_xticklabels([l[0] for l in labs], rotation=60, ha="right", fontsize=7)
ax[0].set_ylabel("hover torque per rotor at 51.6 N, 16 deg (N m)"); ax[0].set_title("Reviewer BEM [sim]: torque bracket 1.7 to 3.3 N m", fontsize=9)
res = {40: json.load(open(D + "rev_spoolup_R40_soc15_cap2.7.json")), 60: json.load(open(D + "rev_spoolup_R60_soc15_cap2.7.json"))}
ax[1].bar([0, 1], [res[40]["v_bus_min_V"], res[60]["v_bus_min_V"]], color=["#1b6ca8", "#d9822b"])
ax[1].axhline(26.4, color="r", ls="--"); ax[1].set_ylim(25, 27)
for i, k in enumerate((40, 60)): ax[1].text(i, res[k]["v_bus_min_V"] + 0.03, f'{res[k]["v_bus_min_V"]:.2f} V', ha="center")
ax[1].set_xticks([0, 1]); ax[1].set_xticklabels(["pack 40 mohm (design)", "pack 60 mohm"])
ax[1].set_ylabel("bus minimum in spool-up, SOC 15 percent (V)"); ax[1].set_title("design2 S3 co-sim re-run [sim]: criterion 26.4 V", fontsize=9)
fig.tight_layout(); fig.savefig(D + "rev_fig_aero_spool.png", dpi=130); print(labs)
