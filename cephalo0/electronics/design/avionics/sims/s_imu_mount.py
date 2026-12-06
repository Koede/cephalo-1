"""S-A6  IMU soft mount: transmissibility of a one degree of freedom mount at the rotor harmonics.  python3 s_imu_mount.py   (1 s)

Question: can a soft mount alone remove rotor 1P (26 to 30 Hz, hover; 34 Hz at the 2060 rpm limit) and 2P (52 to 60 Hz), the motor electrical band (390 to 460 Hz) and the 20 kHz inverter band
from the IMU, without making the attitude loop (about 5 to 10 Hz bandwidth [assumed]) lag too much?
Method: base-excitation transmissibility of a mass on a spring and damper, T(f) = sqrt((1 + (2 z r)^2) / ((1 - r^2)^2 + (2 z r)^2)), r = f / fn; phase of the rotation-free translational model; static sag
g / (2 pi fn)^2.  This is a calculation ([calc]), NOT a simulation of the real mount: the real mount has six modes, rotational stiffness set by the foam or elastomer geometry, and damping that changes with frequency.
Rotor frequencies are [repo flight_params.json] as quoted in requirements.md.  No IMU datasheet number is used.
Result used by the design: no fn gives both: below fn about 15 Hz the loop lags, above about 25 Hz 1P is amplified. So the mount takes everything above about 100 Hz and the notch filter in firmware takes 1P and 2P.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import *          # noqa: E402,F401


def T(f, fn, z):
    r = f / fn
    return np.sqrt((1 + (2 * z * r) ** 2) / ((1 - r ** 2) ** 2 + (2 * z * r) ** 2))


def phase_deg(f, fn, z):
    r = f / fn
    return np.degrees(np.arctan2(2 * z * r ** 3, 1 + (4 * z ** 2 - 1) * r ** 2) * -1.0)   # lag of the mass motion relative to the base (negative)


def main():
    style()
    rows = []
    res, crit = {}, []
    bands = {"1P_28Hz": 28.0, "2P_56Hz": 56.0, "100Hz": 100.0, "motor_430Hz": 430.0, "pwm_20kHz": 20000.0}
    for fn in (12.0, 15.0, 20.0, 25.0, 30.0, 40.0):
        for z in (0.1, 0.3):
            sag = 9.81 / (2 * np.pi * fn) ** 2 * 1e3
            row = dict(fn=fn, zeta=z, sag_mm=sag, **{k: float(T(v, fn, z)) for k, v in bands.items()}, lag_deg_at_8Hz=float(phase_deg(8.0, fn, z)))
            rows.append(row)
    pick = [r for r in rows if r["fn"] == 20.0 and r["zeta"] == 0.3][0]
    res["chosen_fn_Hz"] = 20.0
    res["chosen_zeta"] = 0.3
    res["chosen_sag_mm"] = pick["sag_mm"]
    for k in bands:
        res[f"chosen_T_{k}"] = pick[k]
    res["chosen_lag_deg_at_8Hz"] = pick["lag_deg_at_8Hz"]
    best_1p = min(rows, key=lambda r: r["1P_28Hz"])
    res["table"] = rows
    crit.append(("chosen mount (20 Hz, damping ratio 0.3): transmissibility at 100 Hz under 0.15 and at 430 Hz under 0.03", pick["100Hz"] < 0.15 and pick["motor_430Hz"] < 0.03))
    crit.append(("chosen mount: static sag under 1.5 mm (room in the 8 mm slot)", pick["sag_mm"] < 1.5))
    crit.append(("chosen mount does NOT remove 1P by itself (transmissibility at 28 Hz above 0.5): the firmware notch is required, as in the requirements", pick["1P_28Hz"] > 0.5))
    crit.append(("chosen mount: phase lag at 8 Hz of the IMU motion relative to the body under 40 degrees (attitude loop margin must be checked with the real loop)", abs(pick["lag_deg_at_8Hz"]) < 40.0))
    f = np.logspace(0, 3, 400)
    fig, ax = plt.subplots(2, 1, figsize=(7, 7), sharex=True)
    for fn, z, st in ((12, 0.2, "--"), (20, 0.3, "-"), (40, 0.3, ":")):
        ax[0].loglog(f, T(f, fn, z), st, label=f"fn {fn} Hz, damping {z}")
        ax[1].semilogx(f, phase_deg(f, fn, z), st)
    for k, v in bands.items():
        if v < 1000:
            ax[0].axvline(v, color="gray", lw=0.5)
    ax[0].axhline(1, color="k", lw=0.5); ax[0].set_ylabel("transmissibility"); ax[0].legend(); ax[0].set_ylim(1e-3, 10)
    ax[0].set_title("S-A6 IMU soft mount, 1 DOF base excitation (calculation, grey lines: 28, 56, 100, 430 Hz)")
    ax[1].set_ylabel("phase (deg)"); ax[1].set_xlabel("Hz")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_imu_mount.png"))
    return record("s_imu_mount", "Can a soft mount alone clean the IMU, or is a firmware notch needed as well?", crit, res,
                  notes="Calculation of an idealised 1 DOF mount, not a simulation of the real foam mount. Rotor frequencies from the repo.")


if __name__ == "__main__":
    main()
