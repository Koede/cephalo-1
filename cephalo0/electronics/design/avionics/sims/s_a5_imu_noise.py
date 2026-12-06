"""S-A5  IMU supply noise from the 10 kHz ESC PWM through the shared supply and ground.  python3 s_a5_imu_noise.py   (about 30 s)

Question: how much of a ripple or ground bounce at the 10 kHz PWM frequency (and its harmonics) that arrives on the power board 3.3 V output (V3V3_IN) reaches the IMU 1 supply pins
(3V3S) and the analog supplies of the MCU (3V3A)?  A ground bounce between the power-board ground and the flight-board ground is a series source in the supply path (the supply is
referred to the power-board ground), so it has the same transfer function as the ripple on V3V3_IN.
Method: small-signal AC analysis and a time-domain run on the REAL flight board netlist (boards/flight/circuit.py).  The DC loads are 150 mA on 3V3D and 20 mA on 3V3S (IMU, baro) [assumed].
Pass: attenuation from V3V3_IN to the IMU supply (3V3S) of at least 40 dB at 10 kHz, and a 50 mV pk-pk 10 kHz trapezoid with 50 ns edges (assumed noise) leaves under 1 mV pk-pk at the IMU supply.
The 40 dB and 1 mV targets are [assumed]: they are NOT derived from an IMU datasheet PSRR.  What the IMU does with 1 mV at 10 kHz needs the datasheet or a bench test.
Fidelity: the ferrite bead is a 0.1 ohm DC resistance (no inductance, no loss peak), so the real attenuation above 1 MHz is not predicted; capacitors are the board's ideal parts with ESR/ESL only where the
board has it (47 uF on 3V3D); no capacitor DC bias derating; no radiated pick-up; the ESC side of the ground bounce (amplitude) is [assumed].
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import *          # noqa: E402,F401


def base(extra):
    c = board("flight")
    tb = ["Vsup V3V3_IN 0 DC 3.3 AC 1", "V5s V5_IN 0 DC 5.0", "Imcu 3V3D 0 DC 0.15", "Iimu 3V3S 0 DC 0.02"] + extra
    return c.spice_netlist(extra=tb, title="S-A5")


def main():
    style()
    res, crit = {}, []
    ac = run_ac(base([]), 100, 20e6, 40, ["v(3v3s)", "v(3v3a)", "v(3v3d)"])
    f = ac["freq"]
    db = lambda z: 20 * np.log10(np.maximum(np.abs(z), 1e-12))
    for fx in (1e3, 1e4, 2e4, 1e5, 5e5):
        res[f"atten_3v3s_dB_at_{int(fx)}Hz"] = float(-np.interp(fx, f, db(ac["v(3v3s)"])))
        res[f"atten_3v3a_dB_at_{int(fx)}Hz"] = float(-np.interp(fx, f, db(ac["v(3v3a)"])))
    res["note_v3v3d_dB_at_10kHz"] = float(-np.interp(1e4, f, db(ac["v(3v3d)"])))
    crit.append(("attenuation from V3V3_IN to the IMU supply 3V3S at 10 kHz is at least 40 dB", res["atten_3v3s_dB_at_10000Hz"] >= 40.0))
    # time domain: trapezoid noise
    per, tr = 100e-6, 50e-9
    pts = [(0, 0)]
    t = 0.0
    for k in range(60):
        t0 = k * per
        pts += [(t0 + 1e-9, 0), (t0 + 1e-9 + tr, 0.05), (t0 + per / 2, 0.05), (t0 + per / 2 + tr, 0)]
    nz = "Vn nz 0 PWL(" + " ".join(f"{a:.9g} {b:.5g}" for a, b in pts) + ")"
    deck = base([nz.replace("Vn nz 0", "Vn V3V3_IN_N V3V3_IN"), "Vdummy V3V3_IN_N 0 DC 0"]).replace("Vsup V3V3_IN 0 DC 3.3 AC 1", "Vsup V3V3_IN_S 0 DC 3.3 AC 1")
    # series noise source between the supply and V3V3_IN: Vsup -> Vn -> V3V3_IN
    deck = base([]).replace("Vsup V3V3_IN 0 DC 3.3 AC 1", "Vsup SUP 0 DC 3.3") + f"Vn V3V3_IN SUP PWL(" + " ".join(f"{a:.9g} {b:.5g}" for a, b in pts) + ")\n"
    r = run_tran(deck, 6e-3, 20e-9, ["v(3v3s)", "v(3v3a)", "v(3v3d)", "v(v3v3_in)"], tmax=0.5e-6, options=".options method=gear reltol=0.003", timeout=250.0)
    m = r["time"] > 3e-3
    for nm in ("3v3s", "3v3a", "3v3d", "v3v3_in"):
        v = r[f"v({nm})"][m]
        res[f"pkpk_mV_{nm}"] = float((v.max() - v.min()) * 1e3)
    crit.append(("50 mV pk-pk 10 kHz noise with 50 ns edges on V3V3_IN leaves under 1 mV pk-pk at the IMU supply", res["pkpk_mV_3v3s"] < 1.0))
    # spectrum of 3v3s
    tt = np.arange(3e-3, 6e-3, 0.1e-6)
    v = np.interp(tt, r["time"], r["v(3v3s)"])
    sp = np.abs(np.fft.rfft((v - v.mean()) * np.hanning(len(v)))) / len(v) * 4
    fr = np.fft.rfftfreq(len(v), 0.1e-6)
    for fx in (1e4, 3e4, 5e4):
        res[f"line_uV_at_{int(fx)}Hz_3v3s"] = float(sp[np.argmin(np.abs(fr - fx))] * 1e6)
    crit.append(("the 10 kHz spectral line at the IMU supply is under 500 uV amplitude (assumed target, half of 1 mV pk-pk)", res["line_uV_at_10000Hz_3v3s"] < 500.0))
    fig, ax = plt.subplots(3, 1, figsize=(8, 9))
    ax[0].semilogx(f, db(ac["v(3v3d)"]), label="3V3D"); ax[0].semilogx(f, db(ac["v(3v3a)"]), label="3V3A (ADC reference)"); ax[0].semilogx(f, db(ac["v(3v3s)"]), label="3V3S (IMU supply)")
    ax[0].axvline(1e4, color="gray", ls=":"); ax[0].axhline(-40, color="r", ls=":"); ax[0].set_ylabel("dB re V3V3_IN"); ax[0].set_xlabel("Hz"); ax[0].legend(); ax[0].set_title("S-A5 transfer of supply noise from the power-board 3.3 V output to the flight board rails")
    m2 = (r["time"] > 3e-3) & (r["time"] < 3.4e-3)
    ax[1].plot(r["time"][m2] * 1e3, (r["v(v3v3_in)"][m2] - r["v(v3v3_in)"][m2].mean()) * 1e3, label="V3V3_IN"); ax[1].plot(r["time"][m2] * 1e3, (r["v(3v3s)"][m2] - r["v(3v3s)"][m2].mean()) * 1e3, label="3V3S x 1")
    ax[1].set_ylabel("mV"); ax[1].set_xlabel("ms"); ax[1].legend()
    ax[2].semilogy(fr[:600] / 1e3, sp[:600] * 1e6 + 1e-3); ax[2].set_xlabel("kHz"); ax[2].set_ylabel("uV, 3V3S spectrum")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_a5_imu_noise.png"))
    return record("s_a5_imu_noise", "How much of the 10 kHz ESC PWM noise on the shared supply and ground reaches the IMU 1 supply pins?", crit, res,
                  notes="Targets (40 dB, 1 mV) are assumed, not from an IMU datasheet. Ferrite is a DC resistance only. Ground bounce is modelled as a series source in the supply.")


if __name__ == "__main__":
    main()
