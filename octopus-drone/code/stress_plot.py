"""Overload dashboard: every monitored quantity as a fraction of its rating over the mission and the 1.5 m drop."""
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
INK, MUTED, LINE, LIMIT, BAND = "#1f2328", "#6e7781", "#2f5d9e", "#c4314b", "#eef1f5"
RUNS = [("Mission: walk → take-off → hover → 2 hits → landing (XL props, 1 pack)", "stress4_xl_1p_mid.npz"),
        ("Collision: motors cut at 1.5 m, TPU toe caps", "stress4_xl_1p_mid_drop1.5_tpu.npz")]
CH = [("Pack current / 175 A (35 C sustained)", lambda z: z["I"] / 175),
      ("EDF current / 90 A (XT90 continuous)", lambda z: z["I_edf"] / 90),
      ("Claw-prop ESC current / 45 A", lambda z: z["I_esc"] / 45),
      ("12 V servo bus / 15 A (one buck, as drawn)", lambda z: z["I_bus"] / 15),
      ("Arm daisy-chain root / 3 A connector", lambda z: z["I_arm"] / 3),
      ("Servo torque / stall", lambda z: z["servo"]),
      ("Gear-train load / strip limit (3× stall, est.)", lambda z: z["gear"]),
      ("Clutch slip / travel (1 = hard stop)", lambda z: z["slip"]),
      ("Joint radial force / 840 N (6800 bearing C0)", lambda z: z["F"] / 840),
      ("Link bending stress / 20 MPa (printed PETG)", lambda z: z["stress"] / 20)]
fig, ax = plt.subplots(len(CH), 2, figsize=(16, 2.0 * len(CH)), sharex="col", gridspec_kw=dict(width_ratios=[3.2, 1]))
for c, (title, f) in enumerate(RUNS):
    z = np.load(f); t = z["t"]; ph = z["phase"]
    for r, (lab, fn) in enumerate(CH):
        a = ax[r, c]; y = fn(z)
        # phase bands
        edges = [0] + [i for i in range(1, len(ph)) if ph[i] != ph[i - 1]] + [len(ph) - 1]
        for k in range(len(edges) - 1):
            if k % 2: a.axvspan(t[edges[k]], t[edges[k + 1]], color=BAND, lw=0)
            if r == 0: a.text((t[edges[k]] + t[edges[k + 1]]) / 2, 1.0, ph[edges[k]], transform=a.get_xaxis_transform(),
                              ha="center", va="bottom", fontsize=8, color=MUTED)
        a.plot(t, y, color=LINE, lw=1.2)
        a.axhline(1.0, color=LIMIT, lw=1.2, ls="--")
        over = y > 1
        if over.any():
            a.fill_between(t, 1, y, where=over, color=LIMIT, alpha=0.25, lw=0)
        pk = float(np.max(y)); i = int(np.argmax(y))
        a.annotate(f"peak {pk:.2f}", (t[i], pk), xytext=(4, 2), textcoords="offset points", fontsize=8, color=INK)
        a.set_ylim(0, max(1.25, pk * 1.15))
        for s in ("top", "right"): a.spines[s].set_visible(False)
        a.spines["left"].set_color(MUTED); a.spines["bottom"].set_color(MUTED)
        a.tick_params(colors=MUTED, labelsize=8); a.grid(axis="y", color="#e5e8ec", lw=0.6)
        if c == 0: a.set_ylabel(lab, rotation=0, ha="right", va="center", fontsize=9, color=INK)
    ax[0, c].set_title(title, fontsize=10, color=INK, pad=16, loc="left")
    ax[-1, c].set_xlabel("time (s)", fontsize=9, color=MUTED)
fig.suptitle("Cephalo-1 overload monitor — every quantity as a fraction of its rating (red dashed = 1.0; shaded red = over)",
             fontsize=12, color=INK, x=0.01, ha="left")
fig.tight_layout(rect=(0, 0, 1, 0.98)); fig.savefig("cephalo1_overload_monitor.png", dpi=110)
