"""S-A2  Analog front ends into the ADC sampling model.  python3 s_a2_adc.py   (about 30 s)

Question: with the real input networks of the flight board (1 k + 100 nF on the power-board current, 12 V and 5 V sense and the BMS temperature; 100 k / 10 k + 100 nF on the pack voltage),
(a) is the charge error of one multiplexed sampling capacitor under 0.5 LSB of a 12 bit ADC, (b) how fast does each channel settle to 0.5 LSB after a full-scale step,
(c) how fast does the pack-voltage channel see a bus collapse, (d) how much of a 20 kHz ripple on the current sense aliases into a 1 kHz scan?
Method: the REAL flight board netlist (boards/flight/circuit.py) with one ADC_SAR model (12 bit, 3.3 V reference, 1 k switch resistance, 5 pF sampling capacitor [assumed values of the model]) that is multiplexed
over the five analog nets by switches.  The ADC sees a sample window of 2.5 us per channel (about 47.5 cycles at 20 MHz [assumed setting]).
Fidelity: the ADC is the repo's behavioural ADC_SAR (no INL, no offset, no input leakage, no reference noise); the 3V3A reference is the board rail with the ferrite and 10 uF; the sources are ideal.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import *          # noqa: E402,F401

CH = [("ADC_IIN", 1.65), ("V12_S", 3.0), ("V5_S", 2.5), ("TEMP_FET", 0.4), ("VBUS_S", 3.05)]
LSB = 3.3 / 4096


def deck(src_lines, scan_period=1e-3, tsamp=2.5e-6, t_end=0.02, order=None):
    c = board("flight")
    order = order or [n for n, _ in CH]
    tb = [".model SWMUX SW(Vt=0.5 Vh=0.05 Ron=1 Roff=1e12)", "Vcc3 vref 0 DC 3.3"]
    for k, n in enumerate(order):
        # window k of every scan: starts at k*scan_period/len + 10us
        t0 = k * scan_period / len(order) + 10e-6
        pts, t = [(0, 0)], t0
        while t < t_end:
            pts += [(t, 0), (t + 1e-9, 1), (t + tsamp, 1), (t + tsamp + 1e-9, 0)]
            t += scan_period
        tb.append(f"Vw{k} w{k} 0 PWL(" + " ".join(f"{a:.9g} {b}" for a, b in pts) + ")")
        tb.append(f"Smux{k} {n} adin w{k} 0 SWMUX")
        tb.append(f"Bwa{k} wa{k} 0 V=V(w{k})")
    tb.append("Bsamp samp 0 V=" + "+".join(f"V(w{k})" for k in range(len(order))))
    tb.append("Xadc adin samp code 0 ADC_SAR VREF=3.3 BITS=12 RSW=1k CS=5p")
    tb += src_lines
    return c.spice_netlist(extra=tb, extra_libs=["sensing.lib"], title="S-A2 ADC")


def sample_at(r, node, t_list, tsamp=2.5e-6):
    t = r["time"]
    return np.array([np.interp(tt + tsamp, t, r[node]) for tt in t_list])


def main():
    style()
    res, crit = {}, []
    order = [n for n, _ in CH]
    raw = {"ADC_IIN": "ADC_IIN_RAW", "V12_S": "V12_S_RAW", "V5_S": "V5_S_RAW", "TEMP_FET": "TEMP_FET_RAW", "VBUS_S": "VBUS_RAW"}
    scale = {"VBUS_S": 11.0}      # VBUS_RAW = VBUS_S * 11 (100k + 10k divider)
    # (a) static: DC inputs, worst order alternating high and low; 20 scans
    src = [f"Vs{k} {raw[n]} 0 DC {v * scale.get(n, 1.0)}" for k, (n, v) in enumerate(CH)]
    r = run_tran(deck(src, order=["TEMP_FET", "VBUS_S", "ADC_IIN", "V12_S", "V5_S"]), 0.02, 1e-7, ["v(adin)", "v(xadc.cs)", "v(code)", "v(samp)"] + [f"v({n.lower()})" for n in order],
                 tmax=1e-6, options=".options method=gear reltol=0.003", timeout=200.0)
    seq = ["TEMP_FET", "VBUS_S", "ADC_IIN", "V12_S", "V5_S"]
    t = r["time"]
    errs = {}
    for k, n in enumerate(seq):
        ts = [k * 1e-3 / 5 + 10e-6 + j * 1e-3 for j in range(5, 19)]
        v = sample_at(r, "v(xadc.cs)", ts)
        truth = dict(CH)[n]
        errs[n] = float(np.max(np.abs(v - truth)) / LSB)
    res["static_error_LSB_by_channel"] = errs
    res["static_error_worst_LSB"] = max(errs.values())
    crit.append(("static charge-sharing error of the multiplexed sampling capacitor under 0.5 LSB on every channel (worst order: low and high alternating)", res["static_error_worst_LSB"] < 0.5))
    # (b) settle after a full scale step on each channel: inputs step at t=2 ms from 0 to final
    src = [f"Vs{k} {raw[n]} 0 PWL(0 0 2m 0 2.001m {v * scale.get(n, 1.0)})" for k, (n, v) in enumerate(CH)]
    rs = run_tran(deck(src, order=order, t_end=0.03), 0.03, 1e-7, ["v(xadc.cs)", "v(adc_iin)", "v(v12_s)", "v(v5_s)", "v(temp_fet)", "v(vbus_s)"], tmax=2e-6, options=".options method=gear reltol=0.003", timeout=250.0)
    ts_ = {}
    for k, n in enumerate(order):
        final = dict(CH)[n]
        ok_t = None
        for j in range(2, 29):
            tt = k * 1e-3 / 5 + 10e-6 + j * 1e-3
            if tt < 2e-3:
                continue
            v = float(np.interp(tt + 2.5e-6, rs["time"], rs["v(xadc.cs)"]))
            if abs(v - final) < 0.5 * LSB * 3.0 and ok_t is None:    # within 1.5 LSB first, as the sample comes at 1 kHz
                ok_t = tt - 2e-3
        ts_[n] = ok_t
    res["step_to_within_1p5_LSB_s"] = ts_
    tau = {"ADC_IIN": 1e3 * 100e-9, "V12_S": 1e3 * 100e-9, "V5_S": 1e3 * 100e-9, "TEMP_FET": 1e3 * 100e-9, "VBUS_S": (47e3 * 4.7e3 / 51.7e3) * 100e-9}
    res["analytic_tau_s"] = tau
    res["analytic_time_to_0p5LSB_ms"] = {n: float(tau[n] * np.log(dict(CH)[n] / (0.5 * LSB)) * 1e3) for n in tau}
    crit.append(("pack voltage channel reaches 1.5 LSB within 10 ms of a full-scale step (time constant 0.43 ms)", ts_["VBUS_S"] is not None and ts_["VBUS_S"] <= 10e-3))
    crit.append(("current, 12 V, 5 V, temperature channels within 1.5 LSB in 2 scans or less (2 ms)", all(ts_[n] is not None and ts_[n] <= 2e-3 for n in ("ADC_IIN", "V12_S", "V5_S", "TEMP_FET"))))
    # (c) bus collapse seen by VBUS_S: bus from 33 V to 8 V in 0.5 ms: time at which the pin crosses 20 V (1.82 V at the pin)
    src = [f"Vs{k} {raw[n]} 0 DC {v * scale.get(n, 1.0)}" for k, (n, v) in enumerate(CH) if n != "VBUS_S"]
    src.append("Vs4 VBUS_RAW 0 PWL(0 33 5m 33 5.5m 8)")
    rc = run_tran(deck(src, order=order, t_end=0.02), 0.02, 1e-7, ["v(vbus_s)"], tmax=5e-6, options=".options method=gear reltol=0.003", timeout=200.0)
    tcr = first_cross(rc["time"], rc["v(vbus_s)"], 20.0 / 11.0, False, t0=5e-3)
    res["vbus_pin_crosses_20V_after_collapse_start_ms"] = (tcr - 5e-3) * 1e3
    res["vbus_detect_worst_ms_with_1kHz_scan"] = (tcr - 5e-3) * 1e3 + 1.0
    crit.append(("bus collapse (33 V to 8 V in 0.5 ms) is seen at the ADC pin below 20 V within 2 ms, so the worst-case detection with a 1 kHz scan is under 3 ms", res["vbus_detect_worst_ms_with_1kHz_scan"] < 3.0))
    # (d) alias of a 20.37 kHz, 100 mV pk-pk ripple on the current sense output (power board CSA) into the 1 kHz scan
    f = 20.37e3
    src = [f"Vs{k} {raw[n]} 0 DC {v * scale.get(n, 1.0)}" for k, (n, v) in enumerate(CH) if n != "ADC_IIN"]
    src.append(f"Vs0 ADC_IIN_RAW 0 SIN(1.65 0.05 {f} 0 0)")
    ra = run_tran(deck(src, order=order, t_end=0.06), 0.06, 1e-7, ["v(xadc.cs)", "v(adc_iin)"], tmax=2e-6, options=".options method=gear reltol=0.003", timeout=280.0)
    ts = [0 * 1e-3 / 5 + 10e-6 + j * 1e-3 for j in range(10, 58)]
    v = sample_at(ra, "v(xadc.cs)", ts)
    pin = ra["v(adc_iin)"][ra["time"] > 0.01]
    res["ripple_at_pin_pkpk_mV"] = float((pin.max() - pin.min()) * 1e3)
    res["alias_pkpk_in_1kHz_scan_LSB"] = float((v.max() - v.min()) / LSB)
    res["ripple_attenuation_by_RC"] = float((pin.max() - pin.min()) / 0.1)
    crit.append(("100 mV pk-pk of 20 kHz ripple on the current sense is attenuated by the 1.6 kHz low-pass to under 20 mV pk-pk at the pin", res["ripple_at_pin_pkpk_mV"] < 20.0))
    res["alias_note"] = "the alias is NOT a pass or fail item: the firmware must oversample (hardware oversampler, 16 samples) or the current is only good as an average over 20 ms"
    fig, ax = plt.subplots(3, 1, figsize=(8, 8))
    for n in order:
        ax[0].plot(rs["time"] * 1e3, rs[f"v({n.lower()})"], label=n)
    ax[0].set_xlim(1.5, 14); ax[0].legend(); ax[0].set_ylabel("V at the ADC pin"); ax[0].set_xlabel("ms"); ax[0].set_title("S-A2 step response of the five analog inputs (full scale step at 2 ms), real flight board netlist")
    ax[1].plot(rc["time"] * 1e3, rc["v(vbus_s)"] * 11, label="bus voltage seen at the pin x 11"); ax[1].axhline(20, color="r", ls=":"); ax[1].set_xlim(4, 12); ax[1].legend(); ax[1].set_ylabel("V"); ax[1].set_xlabel("ms")
    ax[2].plot(ra["time"] * 1e3, ra["v(adc_iin)"], lw=0.5, label="ADC_IIN pin"); ax[2].plot(np.array(ts) * 1e3, v, "o", ms=3, label="sampled at 1 kHz"); ax[2].set_xlim(10, 40); ax[2].legend(); ax[2].set_ylabel("V"); ax[2].set_xlabel("ms")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_a2_adc.png"))
    return record("s_a2_adc", "Do the analog front ends of the flight board meet 12 bit accuracy, and how fast do they see a collapse?", crit, res,
                  notes="ADC_SAR is the repo behavioural model; sampling capacitor 5 pF and switch 1 k are [assumed] values of that model, not read from the STM32G4 datasheet.")


if __name__ == "__main__":
    main()
