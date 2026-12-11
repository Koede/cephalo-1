"""Plots of the co-simulation runs (reads the CSV files written by cosim/run_spinup.py, cosim/run_spinup_avg.py, cosim/bench.py).
  python3 examples/plot_cosim.py
Writes examples/out/cosim_spinup.png, cosim_zoom.png, cosim_spinup_avg.png."""
import csv, json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def load(name):
    with open(os.path.join(OUT, name)) as f:
        rd = csv.reader(f)
        hdr = next(rd)
        rows = list(rd)
    cols = {h: [r[i] for r in rows] for i, h in enumerate(hdr)}
    return {k: (np.array(v, float) if k != "fw_state" else np.array(v)) for k, v in cols.items()}


def spinup():
    d = load("cosim_spinup.csv")
    t = d["t"] * 1e3
    fig, ax = plt.subplots(5, 1, figsize=(8, 11), sharex=True)
    ax[0].plot(t, d["v(w)"], label="rotor speed (SPICE node w)"); ax[0].plot(t, d["w_est"], "--", label="firmware estimate from Hall edges")
    ax[0].set_ylabel("rad/s"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[1].plot(t, d["v(vbus)"], label="bus"); ax[1].plot(t, d["v(vbat_in)"], label="pack terminal"); ax[1].set_ylabel("V"); ax[1].legend(); ax[1].grid(alpha=.3)
    ax[2].plot(t, d["i(vpa)"], lw=.6, label="phase A"); ax[2].plot(t, d["i(vpb)"], lw=.6, label="phase B"); ax[2].plot(t, d["i(vpc)"], lw=.6, label="phase C")
    ax[2].set_ylabel("A (sampled at PWM period ends)"); ax[2].legend(); ax[2].grid(alpha=.3)
    ia = (d["isense_code"] + 0.5) / 4096 * 3.3
    mk = t > 0.5
    ax[3].plot(t[mk], ((ia - 1.65) / (20 * 1e-3))[mk], lw=.6); ax[3].set_ylabel("firmware current (A)\nfrom 12 bit ADC code"); ax[3].grid(alpha=.3)
    ax[4].plot(t, np.maximum.reduce([d["duty_a"], d["duty_b"], d["duty_c"]])); ax[4].set_ylabel("PWM duty (active high phase)"); ax[4].set_xlabel("ms"); ax[4].grid(alpha=.3)
    st = d["fw_state"]
    for s in ("PRECHARGE", "SWITCH", "BOOTSTRAP", "RUN"):
        m = st == s
        if m.any():
            ax[0].axvline(t[m][0], color="k", lw=.5, ls=":"); ax[0].text(t[m][0], ax[0].get_ylim()[1] * 0.92, " " + s, fontsize=7, rotation=90, va="top")
    ax[0].set_title("Switching co-simulation, 54-part board + BLDC, Python six-step firmware (J x 0.02)", fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "cosim_spinup.png"), dpi=100)


def zoom():
    d = load("cosim_zoom.csv")
    t = (d["time"] - d["time"][0]) * 1e6
    k = [c for c in d if c.startswith("v(gh_")][0][-2]          # phase letter that was written
    gh, gl, ph, ip = d[f"v(gh_{k})"], d[f"v(gl_{k})"], d[f"v(ph_{k})"], d[f"i(vp{k})"]
    fig, ax = plt.subplots(4, 1, figsize=(8, 8), sharex=True)
    ax[0].plot(t, gh, label=f"gate high-side {k.upper()} (after 4.7 ohm)"); ax[0].plot(t, gl, label=f"gate low-side {k.upper()}"); ax[0].legend(fontsize=7); ax[0].set_ylabel("V")
    ax[1].plot(t, ph); ax[1].set_ylabel(f"phase {k.upper()} node (V)")
    ax[2].plot(t, ip); ax[2].set_ylabel(f"phase {k.upper()} current (A)")
    ax[3].plot(t, d["v(isense)"]); ax[3].set_ylabel("ISENSE (V)"); ax[3].set_xlabel("us")
    for a in ax:
        a.grid(alpha=.3)
    ax[0].set_title("Last 120 us of the run at full solver resolution (about 2 PWM periods)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "cosim_zoom.png"), dpi=100)


def spinup_avg():
    d = load("cosim_spinup_avg.csv")
    fig, ax = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
    ax[0].plot(d["t"], d["w_ref"], "--", label="reference"); ax[0].plot(d["t"], d["w"], label="rotor speed"); ax[0].axhline(144.3, color="grey", lw=.5)
    ax[0].set_ylabel("rad/s"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[1].plot(d["t"], d["ipk"], lw=.6); ax[1].set_ylabel("peak phase current (A)"); ax[1].grid(alpha=.3)
    ax[2].plot(d["t"], d["vbat"]); ax[2].set_ylabel("pack voltage (V)"); ax[2].set_xlabel("s"); ax[2].grid(alpha=.3)
    ax[0].set_title("Full-inertia spin-up (J = 0.02 kg m^2), averaged inverter, propeller load Q = KQ w^2")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "cosim_spinup_avg.png"), dpi=100)


if __name__ == "__main__":
    spinup(); zoom(); spinup_avg()
