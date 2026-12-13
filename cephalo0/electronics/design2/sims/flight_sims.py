"""S2 hover steady state, S3 spool-up, S4 fast decel with the BMS switch opening, S9 BMS cut-off at high rpm.  Closed loop: Python mechanics + Python FOC firmware + circuit-level
power train (pack, BMS board, ESC boards, harness, motors).  python3 flight_sims.py s2|s3|s4|s9|all

Fidelity (stated in cephalo0-power.md): averaged inverter (no PWM ripple), firmware loop at 5 kHz (window 200 us) instead of 20 kHz, ideal encoder angle (14 bit per electrical rev),
12-bit current ADC with noise, no cogging or saturation, propeller torque Kq w|w| from the body spec, pack cell resistance ASSUMED.
"""
import json
import sys
import time
from common_sim import *
import numpy as np
from plant import System, Rotor, K


def precharge(sy, t_end=0.10):
    """Run with the power stages disabled until the BMS main switch is closed (as the firmware would: wait for the BMS alert line to go low), then 5 ms more."""
    while sy.t < t_end or not (sy.out and sy.out.get("v(xbms.xu1.en)", 0) > 0.5):
        sy.step([{"enable": False}, {"enable": False}])
        if sy.t > 0.5:
            raise RuntimeError("BMS main switch did not close within 0.5 s")
    t_close = sy.t
    while sy.t < t_close + 5e-3:
        sy.step([{"enable": False}, {"enable": False}])


def hover_state(sy):
    sy.rotors[0].w = K.OM_B
    sy.rotors[1].w = K.OM_A
    for k in range(2):
        sy.fw[k].int_w = K.Q_HOVER / sy.fw[k].kt
        sy.fw[k].w_est = sy.rotors[k].w


def log_row(sy, o, f):
    return [sy.t, o["v(packp)"], o["i(vibat)"], o["v(pk_x)"], o["v(soc)"], sy.rotors[0].w, sy.rotors[1].w, f[0]["i_q"], f[1]["i_q"], f[0]["mod"], f[1]["mod"], f[0]["te"], f[1]["te"], f[0]["iq_ref"],
            f[1]["iq_ref"], o["v(xbms.xu1.en)"], 1.0 if f[0]["en"] else 0.0]


HDR = ["t_s", "v_bus_V", "i_pack_A", "v_pack_terminal_V", "soc", "w_B_rad_s", "w_A_rad_s", "iq_B_A", "iq_A_A", "mod_B", "mod_A", "te_B_Nm", "te_A_Nm", "iq_ref_B", "iq_ref_A", "bms_dsg_en", "esc_en"]


def s2(dt=100e-6, t_hold=1.0, soc0=0.5):
    sy = System(n_esc=2, bms=True, soc0=soc0, dt=dt, lite=True)
    precharge(sy)
    hover_state(sy)
    rows = []
    t_start = sy.t
    while sy.t < t_start + t_hold:
        o, f = sy.step([{"enable": True, "w_ref": K.OM_B}, {"enable": True, "w_ref": K.OM_A}])
        rows.append(log_row(sy, o, f))
    sy.close()
    a = np.array(rows)
    sel = a[:, 0] > t_start + 0.4          # steady part
    ocv = 8 * K.ocv_cell(soc0)
    res = dict(i_pack_mean_A=float(a[sel, 2].mean()), v_bus_mean_V=float(a[sel, 1].mean()), v_ocv_V=ocv, sag_V=float(ocv - a[sel, 1].mean()), mod_max_B=float(a[sel, 9].max()),
               mod_max_A=float(a[sel, 10].max()), w_err_B_pct=float(100 * (a[sel, 5].mean() - K.OM_B) / K.OM_B), w_err_A_pct=float(100 * (a[sel, 6].mean() - K.OM_A) / K.OM_A),
               te_B_Nm=float(a[sel, 11].mean()), te_A_Nm=float(a[sel, 12].mean()), q_hover_Nm=K.Q_HOVER,
               p_bus_W=float((a[sel, 1] * a[sel, 2]).mean()), p_shaft_W=float(K.Q_HOVER * (K.OM_A + K.OM_B)), v_bus_min_V=float(a[sel, 1].min()))
    res["eta_pack_terminal_to_shaft"] = res["p_shaft_W"] / (res["v_bus_mean_V"] * res["i_pack_mean_A"])
    import json
    sz = json.load(open(os.path.join(DESIGN, "sizing.json")))
    res["sizing_hover_bus_A_soc50"] = sz["headline"]["hover_bus_A_soc50"]
    crit = [("rotor speeds within 0.5 % of hover", abs(res["w_err_B_pct"]) < 0.5 and abs(res["w_err_A_pct"]) < 0.5),
            ("torque within 3 % of the hover torque", abs(res["te_B_Nm"] / K.Q_HOVER - 1) < 0.03 and abs(res["te_A_Nm"] / K.Q_HOVER - 1) < 0.03),
            ("duty headroom: modulation index <= 0.95 of the SVPWM limit", max(res["mod_max_A"], res["mod_max_B"]) <= 0.95),
            ("bus >= 26.4 V (flight cut-off)", res["v_bus_min_V"] >= 26.4),
            ("pack current within 8 % of the sizing estimate", abs(res["i_pack_mean_A"] / res["sizing_hover_bus_A_soc50"] - 1) <= 0.08)]
    write_csv("s2_hover.csv", HDR, rows[::5])
    style()
    fig, ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
    ax[0].plot(a[:, 0], a[:, 1], label="bus"); ax[0].plot(a[:, 0], a[:, 3], "--", label="pack terminal (inside BMS)"); ax[0].set_ylabel("V"); ax[0].legend(); ax[0].set_title("S2 hover steady state, SOC 50 %, pack R assumed 40 mohm")
    ax[1].plot(a[:, 0], a[:, 2]); ax[1].set_ylabel("pack current (A)")
    ax[2].plot(a[:, 0], a[:, 9], label="mod B"); ax[2].plot(a[:, 0], a[:, 10], label="mod A"); ax[2].set_ylabel("modulation index (1 = SVPWM limit)"); ax[2].set_xlabel("s"); ax[2].legend()
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s2_hover.png"))
    return record("s2_hover", "At hover (SOC 50 %), does the closed loop hold speed with duty headroom and what are the bus voltage and current (battery sag at the assumed pack resistance)?", crit, res, True)


def s3(dt=100e-6, soc0=0.9, tag="soc90", t_end=4.0, w_frac=1.0):
    sy = System(n_esc=2, bms=True, soc0=soc0, dt=dt, lite=True)
    precharge(sy)
    rows = []
    t0 = sy.t
    wref = [K.OM_B * w_frac, K.OM_A * w_frac]
    reached = [None, None]
    while sy.t < t0 + t_end:
        o, f = sy.step([{"enable": True, "w_ref": wref[0]}, {"enable": True, "w_ref": wref[1]}])
        rows.append(log_row(sy, o, f))
        for k in range(2):
            if reached[k] is None and sy.rotors[k].w >= 0.95 * wref[k]:
                reached[k] = sy.t - t0
    sy.close()
    a = np.array(rows)
    res = dict(i_pack_peak_A=float(a[:, 2].max()), v_bus_min_V=float(a[:, 1].min()), mod_max=float(max(a[:, 9].max(), a[:, 10].max())), t95_B_s=reached[0], t95_A_s=reached[1],
               iq_peak_A=float(max(a[:, 7].max(), a[:, 8].max())), w_final_B=float(a[-1, 5]), w_final_A=float(a[-1, 6]), p_bus_peak_W=float((a[:, 1] * a[:, 2]).max()), soc0=soc0)
    return a, res, rows


S3_CASES = {"soc90": 0.9, "soc15": 0.15}


def s3_case(tag):
    """Run one spool-up case (about 4.5 min each: run `s3a` and `s3b` in parallel, then `s3report`).  Writes out/s3_spoolup_<tag>.csv and out/s3_case_<tag>.json."""
    a, res, rows = s3(soc0=S3_CASES[tag], tag=tag)
    write_csv(f"s3_spoolup_{tag}.csv", HDR, rows[::10])
    json.dump(res, open(os.path.join(OUT, f"s3_case_{tag}.json"), "w"))
    return a


def s3_main():
    """Report from the two case files (run `flight_sims.py s3a` and `s3b` first)."""
    out = {}
    fig, ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
    style()
    crit = []
    for tag in S3_CASES:
        res = json.load(open(os.path.join(OUT, f"s3_case_{tag}.json")))
        a = np.array(np.genfromtxt(os.path.join(OUT, f"s3_spoolup_{tag}.csv"), delimiter=",", names=True).tolist())
        out[tag] = res
        t = a[:, 0] - a[0, 0]
        ax[0].plot(t, a[:, 5], label=f"B {tag}"); ax[0].plot(t, a[:, 6], "--", label=f"A {tag}")
        ax[1].plot(t, a[:, 2], label=tag)
        ax[2].plot(t, a[:, 1], label=tag)
        crit += [(f"{tag}: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S)", res["i_pack_peak_A"] <= 65.0),
                 (f"{tag}: bus never below 26.4 V", res["v_bus_min_V"] >= 26.4),
                 (f"{tag}: modulation <= 1.0 (current loop not voltage-starved)", res["mod_max"] <= 1.0),
                 (f"{tag}: both rotors reach 95 % of hover speed within 4 s", res["t95_B_s"] is not None and res["t95_A_s"] is not None)]
    ax[0].set_ylabel("rad/s"); ax[0].legend(); ax[0].set_title("S3 spool-up from rest to hover speed, current limit 45 A, SOC 90 % and 15 %")
    ax[1].set_ylabel("pack current (A)"); ax[1].legend()
    ax[2].set_ylabel("bus (V)"); ax[2].set_xlabel("s"); ax[2].legend()
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s3_spoolup.png"))
    return record("s3_spoolup", "What is the pack current peak and bus minimum during spool-up of both rotors at the 45 A current limit, at full and nearly empty pack?", crit, out, True)


def s4(dt=100e-6, occ=None, soc0=0.9, tag="a", t_end=0.9, verbose=True):
    sy = System(n_esc=2, bms=True, soc0=soc0, dt=dt, lite=True, bms_params=({"OCC": occ} if occ else None))
    precharge(sy)
    hover_state(sy)
    rows = []
    t0 = sy.t
    tw = time.time()
    ev = {"t_trip": None}
    while sy.t < t0 + t_end:
        tt = sy.t - t0
        wr = [K.OM_B, K.OM_A] if tt < 0.05 else [0.0, 0.0]          # step to zero speed command at 50 ms: hardest brake allowed by the current limit
        o, f = sy.step([{"enable": True, "w_ref": wr[0]}, {"enable": True, "w_ref": wr[1]}])
        rows.append(log_row(sy, o, f) + [o["v(xbms.xu1.lc)"], 1.0 if f[0].get("coast") else 0.0])
        if ev["t_trip"] is None and o["v(xbms.xu1.lc)"] > 0.5:
            ev["t_trip"] = sy.t - t0
        if verbose and len(rows) % 100 == 0:
            print(f"   [{tag}] t={tt * 1e3:6.1f} ms  wall {time.time() - tw:6.1f} s  vbus {o['v(packp)']:.2f}  ibus {o['i(vibat)']:.1f}  coast {int(bool(f[0].get('coast')))}", flush=True)
    sy.close()
    a = np.array(rows)
    return a, ev, rows


S4_CASES = {"a_bms_closed": (None, 0.6), "b_bms_charge_oc_trip_at_25A": (25.0, 0.3)}
S4_HDR = HDR + ["bms_chg_latch", "esc_coast"]


def s4_case(tag):
    """Run one case and write out/s4_decel_<tag>.csv (case a is run for 0.6 s, case b for 0.3 s: after the coast the bus decays slowly and the solver slows down at the TVS knee)."""
    occ, t_end = S4_CASES[tag]
    a, ev, rows = s4(occ=occ, tag=tag, t_end=t_end)
    write_csv(f"s4_decel_{tag}.csv", S4_HDR, rows[::5])
    json.dump(dict(t_trip=ev["t_trip"]), open(os.path.join(OUT, f"s4_case_{tag}.json"), "w"))
    return a


def s4_main():
    """Report: read both CSVs (run `flight_sims.py s4a` and `s4b` first, in parallel), plot and judge."""
    style()
    out = {}
    fig, ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
    crit = []
    for tag in S4_CASES:
        a = np.genfromtxt(os.path.join(OUT, f"s4_decel_{tag}.csv"), delimiter=",", names=True)
        a = np.array(a.tolist())
        ev = json.load(open(os.path.join(OUT, f"s4_case_{tag}.json")))
        t = a[:, 0] - a[0, 0]
        res = dict(v_bus_peak_V=float(a[:, 1].max()), i_pack_min_A=float(a[:, 2].min()), t_trip_s=ev["t_trip"], coast_any=bool(a[:, 18].max() > 0.5), t_coast_first_ms=(float(t[np.argmax(a[:, 18] > 0.5)] * 1e3) if a[:, 18].max() > 0.5 else None),
                   w_B_end=float(a[-1, 5]), w_A_end=float(a[-1, 6]), v_bus_end_V=float(a[-1, 1]), e_regen_J_to_pack=float(-np.trapezoid(np.minimum(a[:, 2], 0) * a[:, 3], a[:, 0])), t_end_s=float(t[-1]))
        out[tag] = res
        ax[0].plot(t, a[:, 1], label=tag); ax[1].plot(t, a[:, 2], label=tag); ax[2].plot(t, a[:, 5], label=f"B {tag}")
        crit += [(f"{tag}: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown)", res["v_bus_peak_V"] <= 36.0),
                 (f"{tag}: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs)", res["v_bus_peak_V"] <= 45.0)]
    ax[0].axhline(36, color="r", ls=":"); ax[0].set_ylabel("bus (V)"); ax[0].legend(); ax[0].set_title("S4 hard stop command from hover: bus with the BMS closed, and with the BMS charge switch opened (charge over-current trip)")
    ax[1].set_ylabel("pack current (A), negative = charging"); ax[1].legend(); ax[2].set_ylabel("rotor B rad/s"); ax[2].set_xlabel("s")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s4_decel.png"))
    return record("s4_decel", "How high does the bus go in a hard stop, and what clamps it when the BMS opens the charge switch during regeneration?", crit, out, True)


S9_TMAX = (20e-6, 10e-6)
S9_SOC = ((0.12, 3.45), (0.30, 3.55), (0.25, 3.50), (0.20, 3.45))      # (start SOC, trip threshold V per cell): the threshold is raised with the SOC so that the trip happens at hover


def s9(dt=100e-6, t_end=0.35, soc0=0.12, uvc=3.45):
    """BMS under-voltage cut-off (loaded cell average below the threshold for 50 ms) at hover speed on the full ESC board (12 V buck included).
    The pack starts at 12 percent SOC and the threshold is 3.45 V per cell (not the 3.3 V flight cut-off): at soc0 = 5 percent the ngspice start-up failed at the main switch closing (see notes),
    and at 12 percent the loaded cell average at hover (about 3.32 V) is below 3.45 V, so the trip happens in the same bus voltage range (about 26 V)."""
    # design2: ngspice's step control is chaotic with these stiff behavioural models (see rotor_deck.run): a run that stops early is repeated with another step limit.  The attempt that completed is recorded.
    attempt, a, sy = None, None, None
    # design2: the start-up (BMS main switch closing on the pre-discharged bus, now at VPRE 1.0 V) makes ngspice stop for some start SOC / step limit pairs (12 %, 20 kHz-class step limits: all four tmax; 50 %: t = 0.123 s).
    # The scenario parameter soc0 is therefore tried in the order of S9_SOC; the one that ran is recorded as soc0_used (the trip voltage UVC stays 3.45 V per cell, which trips at hover for all of them).
    for (soc_try, uvc), tmax_try in [(sc, tm) for sc in S9_SOC for tm in S9_TMAX]:
        soc0 = soc_try
        sy = System(n_esc=2, bms=True, soc0=soc0, dt=dt, lite=False, bms_params={"UVC": uvc, "TUV": 0.05}, tmax=tmax_try)
        try:
            precharge(sy, 0.12)
            hover_state(sy)
            rows = []
            t0 = sy.t
            while sy.t < t0 + t_end:
                o, f = sy.step([{"enable": True, "w_ref": K.OM_B}, {"enable": True, "w_ref": K.OM_A}])
                rows.append(log_row(sy, o, f) + [o["v(xe1.v12)"], o["v(xe1.v3v3)"], o["v(xbms.xu1.lu)"]])
            sy.close()
            a = np.array(rows)
            attempt = f"soc0 {soc_try}, tmax {tmax_try:g}"
            break
        except RuntimeError as e:
            print(f"s9 attempt soc0 {soc_try} tmax {tmax_try:g} stopped: {str(e)[:100]}", flush=True)
            try:
                sy.close()
            except Exception:
                pass
    if a is None:
        raise RuntimeError("s9: ngspice stopped early in every attempt")
    k_trip = int(np.argmax(a[:, 19] > 0.5)) if (a[:, 19] > 0.5).any() else None
    t_trip = a[k_trip, 0] - t0 if k_trip is not None else None
    post = a[k_trip:] if k_trip is not None else a
    res = dict(attempt=attempt, soc0_used=soc0, uvc_used=uvc, t_uv_trip_s=t_trip, v_bus_min_after_trip_V=float(post[:, 1].min()), v_bus_peak_V=float(a[:, 1].max()), v12_min_after_trip_V=float(post[:, 17].min()),
               v3v3_min_after_trip_V=float(post[:, 18].min()), w_B_at_end=float(a[-1, 5]), w_B_at_trip=float(a[k_trip, 5]) if k_trip is not None else None,
               i_pack_min_A=float(post[:, 2].min()), i_pack_pre_trip_A=float(a[max(0, k_trip - 5), 2]) if k_trip else None, mcu_resets_esc1=sy.resets[0], mcu_resets_esc2=sy.resets[1],
               v_bus_end_V=float(a[-1, 1]), t_end_after_trip_ms=float((a[-1, 0] - a[k_trip, 0]) * 1e3) if k_trip is not None else None)
    # design2 v3: resets AFTER the trip (mcu_resets_* also counts the power-up reset at t = 0)
    res["mcu_resets_after_trip"] = int(sum(1 for kk in range(len(sy.t_reset)) for tr in sy.t_reset[kk] if k_trip is not None and tr > a[k_trip, 0]))
    # logic supply after the trip: when does the 3.3 V rail leave the MCU brown-out window, and when does it come back
    dn = np.where(post[:, 18] < 2.7)[0]
    if len(dn):
        t_dn = post[dn[0], 0]
        up = np.where((post[:, 0] > t_dn) & (post[:, 18] > 3.0))[0]
        res["logic_down_after_trip_ms"] = float((t_dn - post[0, 0]) * 1e3)
        res["logic_outage_ms"] = float((post[up[0], 0] - t_dn) * 1e3) if len(up) else None
        res["logic_back_after_trip"] = bool(len(up))
        en_after = np.where((post[:, 0] > t_dn) & (post[:, 16] > 0.5))[0]
        res["bridge_enabled_again_after_trip_ms"] = float((post[en_after[0], 0] - post[0, 0]) * 1e3) if len(en_after) else None
        res["iq_peak_after_restart_A"] = float(np.abs(post[en_after[0]:, 7]).max()) if len(en_after) else None
    else:
        res["logic_down_after_trip_ms"] = None
        res["logic_outage_ms"] = 0.0
        res["logic_back_after_trip"] = True
    write_csv("s9_bms_cutoff.csv", HDR + ["v12_esc1", "v3v3_esc1", "uv_latch"], rows[::3])
    style()
    fig, ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
    t = a[:, 0] - t0
    ax[0].plot(t, a[:, 1], label="bus"); ax[0].plot(t, a[:, 17], label="ESC1 12 V rail"); ax[0].plot(t, a[:, 18], label="ESC1 3.3 V rail"); ax[0].set_ylabel("V"); ax[0].legend(); ax[0].set_title("S9 BMS under-voltage cut-off at hover speed (full ESC board incl. buck)")
    ax[1].plot(t, a[:, 2]); ax[1].set_ylabel("pack current (A)")
    ax[2].plot(t, a[:, 5], label="rotor B"); ax[2].plot(t, a[:, 6], label="rotor A"); ax[2].plot(t, a[:, 19] * 100, ":", label="UV latch (x100)"); ax[2].set_ylabel("rad/s"); ax[2].set_xlabel("s"); ax[2].legend()
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s9_bms_cutoff.png"))
    crit = [("the BMS trips and opens the discharge switch", t_trip is not None),
            ("bus never above 40 V (regeneration into the open switch)", res["v_bus_peak_V"] <= 40.0),
            ("ESC 12 V rail never above 14 V after the trip", float(post[:, 17].max()) <= 14.0),
            ("after the trip the ESC logic keeps running or comes back (control is regained)", bool(res.get("logic_back_after_trip"))),
            ("after the restart of the MCU the current stays <= 50 A (flying start does not spike)" + ("" if res.get("iq_peak_after_restart_A") is not None else "  [NOT EVALUATED: no restart happened, so this counts as not met]"),
             res.get("iq_peak_after_restart_A") is not None and res["iq_peak_after_restart_A"] <= 50.0),
            ("[new in v3, after the hold-up capacitors] no MCU reset after the trip (mcu_resets_* counts the power-up reset at t = 0 as one)", res["mcu_resets_after_trip"] == 0)]
    return record("s9_bms_cutoff", "What happens to the bus, the ESC logic rails and the regenerating motors when the BMS opens the discharge switch at hover speed?", crit, res, True,
                  notes="The MCU brown-out and restart behaviour (supervisor in plant.System: reset below 2.7 V on the 3.3 V rail or 8 V on 12 V, 10 ms boot, 5 ms flying-start estimate [assumed]) is reported, not judged. The real reset thresholds, the boot time and the firmware's behaviour after a reset are not known.")


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    t0 = time.time()
    if which in ("s2", "all"):
        s2()
    if which in ("s3a", "all"):
        s3_case("soc90")
    if which in ("s3b", "all"):
        s3_case("soc15")
    if which in ("s3", "s3report", "all"):
        s3_main()
    if which == "s4a":
        s4_case("a_bms_closed")
    if which == "s4b":
        s4_case("b_bms_charge_oc_trip_at_25A")
    if which in ("s4", "all"):
        for tg in S4_CASES:
            s4_case(tg)
        s4_main()
    if which == "s4report":
        s4_main()
    if which in ("s9", "all"):
        s9()
    print("wall", round(time.time() - t0, 1))
