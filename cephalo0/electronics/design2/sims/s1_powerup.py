"""S1  Power-up and precharge.
Question: when the BMS closes onto the two ESC bus banks (994 uF total), does the precharge limit the inrush, how long does it take, and does anything
(12 V and 3.3 V ESC rails) misbehave while the bus rises through the buck enable threshold?
Pass: precharge peak current <= 2 A; precharge done (main switch closed) within 150 ms; peak current after the main switch closes <= 15 A;
      ESC 12 V rail never above 13.5 V, 3.3 V rail never above 3.6 V; precharge resistor energy <= 0.3 J each (assumed pulse rating of the 1 W resistor).
Fidelity: pack = stage 1 equivalent circuit with ASSUMED cell resistance; BMS = behavioural CELL_MON + real board netlist; ESC board = averaged variant (bus bank,
TVS, harness, both bucks are the real board parts); BUCKIC_AVG is an averaged buck (no switching ripple).
"""
import time
from common_sim import *
from plant import PowerTrain

def run_once(tmax, tstop=0.15, dt=100e-6, soc0=0.9, bms_params=None, pack=None, method=""):
    pt = PowerTrain(n_esc=2, bms=True, soc0=soc0, bms_params=bms_params, pack=pack, tmax=tmax, extra_lines=([f".options method={method}"] if method else []))
    rows = []
    t0 = time.time()
    n = int(round(tstop / dt))
    try:
        for i in range(n):
            o = pt.advance(dt, {"duty": [(0.5, 0.5, 0.5)] * 2, "en": [0, 0], "dfetoff": 0, "w": [0, 0], "th": [0, 0]})
            rows.append([pt.t, o["v(pk_x)"], o["v(packp)"], o["i(vibat)"], o["v(xe1.v12)"], o["v(xe1.v3v3)"], o["v(xe2.v12)"], o["v(xbms.xu1.pdn)"], o["v(xbms.xu1.en)"], o["v(xbms.cs)"], o["v(soc)"]])
    finally:
        wall = time.time() - t0
        pt.close()
    return rows, wall


# ngspice maximum time step and integration method; the behavioural models make the step control fragile (a run can diverge at one limit and pass at another).
# v3 (stage 7): with the 200 uF hold-up bank on the ESC the five trapezoidal attempts of stage 6 all stop at 0.105 to 0.146 s (trouble at the BMS bus capacitor, 12 uF with 1.5 nH,
# about 21 ms after the main switch closes; the stage 6 ESC netlist also stops at 20 us there).  Gear integration with a 50 us step completes; the method is recorded in the json.
ATTEMPTS = ((20e-6, ""), (10e-6, ""), (50e-6, "gear"), (20e-6, "gear"), (15e-6, ""), (30e-6, ""), (5e-6, ""))


def run(tstop=0.15, dt=100e-6, soc0=0.9, bms_params=None, pack=None):
    last = None
    for k, (tmax, method) in enumerate(ATTEMPTS):
        try:
            rows, wall = run_once(tmax, tstop, dt, soc0, bms_params, pack, method)
            run.attempt = f"tmax {tmax * 1e6:g} us{', ' + method if method else ''} (attempt {k + 1})"
            return rows, wall
        except RuntimeError as e:
            last = str(e)[-200:]
    raise RuntimeError("S1 did not complete in any attempt: " + str(last))


def main(soc0=0.9, tag=""):
    style()
    rows, wall = run(soc0=soc0)
    write_csv(f"s1_powerup{tag}.csv", ["t_s", "v_pack_V", "v_bus_V", "i_pack_A", "v12_esc1_V", "v3v3_esc1_V", "v12_esc2_V", "pdn", "dsg_en", "v_cs_V", "soc"], rows)
    import numpy as np
    a = np.array(rows)
    t, vp, vb, ib, v12, v33, pdn, en = a[:, 0], a[:, 1], a[:, 2], a[:, 3], a[:, 4], a[:, 5], a[:, 7], a[:, 8]
    k_close = int(np.argmax(en > 0.5)) if (en > 0.5).any() else None
    t_close = t[k_close] if k_close is not None else float("nan")
    i_pre_peak = ib[: k_close if k_close else len(ib)].max()
    i_after = ib[k_close:k_close + 50].max() if k_close is not None else float("nan")
    n_pre, r_one = 3, 68.0            # design2: three 68 ohm resistors in parallel (v1: two 47 ohm)
    r_pre = r_one / n_pre
    e_pre = float(np.trapezoid(ib[: k_close if k_close else len(ib)] ** 2 * r_pre, t[: k_close if k_close else len(ib)]))
    res = dict(t_main_switch_closed_ms=t_close * 1e3, i_precharge_peak_A=float(i_pre_peak), i_after_close_peak_A=float(i_after), v12_max_V=float(v12.max()), v3v3_max_V=float(v33.max()),
               v12_final_V=float(v12[-1]), v3v3_final_V=float(v33[-1]), v_bus_final_V=float(vb[-1]), e_precharge_resistors_J=e_pre, e_per_resistor_J=e_pre / n_pre, wall_s=wall, ngspice_attempt=getattr(run, "attempt", ""))
    crit = [("precharge peak current <= 2 A", res["i_precharge_peak_A"] <= 2.0),
            ("main switch closed within 150 ms", t_close <= 0.150),
            ("peak current after close <= 15 A", res["i_after_close_peak_A"] <= 15.0),
            ("ESC 12 V rail <= 13.5 V", res["v12_max_V"] <= 13.5),
            ("ESC 3.3 V rail <= 3.6 V", res["v3v3_max_V"] <= 3.6),
            ("energy per precharge resistor <= 0.3 J", res["e_per_resistor_J"] <= 0.3)]
    fig, ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
    ax[0].plot(t * 1e3, vb, label="bus (PACKP)"); ax[0].plot(t * 1e3, vp, "--", label="pack"); ax[0].set_ylabel("V"); ax[0].legend(); ax[0].set_title("S1 power-up: bus rise through the precharge path, then main switch")
    ax[1].plot(t * 1e3, ib); ax[1].set_ylabel("pack current (A)")
    ax[2].plot(t * 1e3, v12, label="ESC 12 V rail"); ax[2].plot(t * 1e3, v33, label="ESC 3.3 V rail"); ax[2].plot(t * 1e3, en * 5, ":", label="main switch (x5 V)"); ax[2].set_ylabel("V"); ax[2].set_xlabel("ms"); ax[2].legend()
    fig.tight_layout(); fig.savefig(os.path.join(OUT, f"s1_powerup{tag}.png"))
    return record(f"s1_powerup{tag}", f"Does the precharge limit the inrush into 994 uF of bus bank, and do the ESC rails start cleanly? (pack SOC {soc0})", crit, res, True)


if __name__ == "__main__":
    main(0.9, "")
    main(1.0, "_soc100")
