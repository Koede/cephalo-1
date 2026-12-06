"""S2b: switching-level ESC at hover.  The full ESC board (12 MOSFETs, 3 gate drivers with bootstraps, 6 shunts with current-sense amplifiers, bus bank, TVS, 12 V and 3.3 V buck)
is simulated at PWM level with the motor on the mechanical side.  Questions: bus ripple, duty headroom, sampled phase current from the REAL shunt and amplifier at the PWM valley,
bootstrap voltage, board efficiency at the motor terminals, with the firmware current loop at 20 kHz.   python3 switching.py [t_ms]

Timing (what the MCU would do, one PWM period T = 50 us, centre-aligned carrier: the low sides are all on around the valley at T/2):
  t = k T          the duty registers loaded at the update event of period k are in force
  t = k T + T/2    the ADC samples ISNS_A / ISNS_B (through the 47 ohm and 1 nF filter) and the encoder code is read; the firmware computes the next duties
  t = (k+1) T      the new duties take effect (so the delay from sample to the centre of the new period is 1.0 period, not 1.5)
Fidelity: VDMOS level-1 style models with Rg, Cgd, Cgs, body diode (no vendor model), ideal dead-time driver, no layout parasitics except the harness (1 mohm, 300 nH) and the ESL of the bank,
motor L and R only (no iron loss, no cogging), shaft speed held at the hover speed (inertia is large against 20 ms), pack = stage 1 equivalent circuit, BMS switch replaced by a short.
Energy integrals are taken inside the netlist (B-source into a 1 F capacitor), so the sampling of the fast edges does not matter for power.
"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common_sim import *             # noqa: E402,F401
from plant import SOLVER_OPTIONS, board, models_text, FocFirmware, Encoder, Adc, Rotor, K   # noqa: E402
from cosim.ngspice_bridge import NgSim   # noqa: E402

T_PWM = 1.0 / 20e3
FULL_PORTS = ["VBUS", "PH_A", "PH_B", "PH_C", "PWM_AH", "PWM_AL", "PWM_BH", "PWM_BL", "PWM_CH", "PWM_CL"]


class SwitchingEsc:
    def __init__(self, soc0=0.5, which="B", tmax=0.2e-6, trace=False):
        esc_c, _s = board("esc", avg=False, lite=False)[1]
        etext, el = esc_c.spice_subckt("ESC_FULL", FULL_PORTS)
        libs = ["battery.lib", "passives.lib", "devices.lib", "drivers.lib", "motors.lib", "sensing.lib", "comms.lib", "converters.lib", "power_ext.lib"] + list(el)
        L = ["* S2b switching-level ESC"]
        L.append(K.pack_line("XPACK", "pk_p", "0", "soc", soc0))
        L.append("Vibat pk_p packp 0")
        L.append("Rh1 packp hx1 1m")
        L.append("Lh1 hx1 vb1 300n")
        L.append("XE1 vb1 pa1 pb1 pc1 pah pal pbh pbl pch pcl ESC_FULL")
        L.append("Vdd vdd 0 DC 3.3")
        for nm in ("da", "db", "dc", "ea", "eb", "ec"):
            L.append(f"V{nm} {nm} 0 DC {0.5 if nm[0] == 'd' else 1.0} external")
        L.append("XT da db dc ea eb ec pah pal pbh pbl pch pcl vdd 0 MCU_TIM3 FSW=20k TDMCU=0")
        L.append(f"XM1 pa1 pb1 pc1 w1 th1 te1 BLDC_EXT R={K.R_PH} L={K.L_PH} KE={K.KE} P={K.P_POLES} SHAPE=1")
        L += ["Vw1 w1 0 DC 0 external", "Vth1 th1 0 DC 0 external"]
        # energy integrals (J): bus input to the board, motor terminals
        L += ["Bein 0 ein I = V(vb1)*I(Lh1)", "Cein ein 0 1", "Rein ein 0 1e12",
              "Bepm 0 epm I = V(pa1)*I(v.xm1.vsa)+V(pb1)*I(v.xm1.vsb)+V(pc1)*I(v.xm1.vsc)", "Cepm epm 0 1", "Repm epm 0 1e12",
              "Bepk 0 epk I = V(packp)*I(Vibat)", "Cepk epk 0 1", "Repk epk 0 1e12"]
        L.append(SOLVER_OPTIONS)
        deck = models_text(libs) + "\n" + etext + "\n" + "\n".join(L)
        self.outputs = ["v(vb1)", "v(packp)", "i(lh1)", "i(vibat)", "v(soc)", "v(te1)", "i(v.xm1.vsa)", "i(v.xm1.vsb)", "i(v.xm1.vsc)", "v(xe1.ia)", "v(xe1.ib)", "v(xe1.ic)",
                        "v(xe1.isns_a)", "v(xe1.v12)", "v(xe1.v3v3)", "v(xe1.vb_a)", "v(pa1)", "v(ein)", "v(epm)", "v(epk)"]
        self.inputs0 = {"vda": 0.5, "vdb": 0.5, "vdc": 0.5, "vea": 1.0, "veb": 1.0, "vec": 1.0, "vw1": 0.0, "vth1": 0.0}
        self.sim = NgSim(deck, self.outputs, self.inputs0, tmax=tmax, tstep=1e-9, trace=trace)
        self.sim.stall_timeout = 900.0
        self.t = 0.0

    def advance(self, dt, duty, en, w, th):
        v = {"vda": duty[0], "vdb": duty[1], "vdc": duty[2], "vea": en, "veb": en, "vec": en, "vw1": w, "vth1": th}
        o = self.sim.advance(dt, v)
        self.t = self.sim.t
        return o

    def close(self):
        self.sim.close()


def run(t_end_ms=12.0, t_boot_ms=3.0, soc0=0.5, n_sub=5):
    """n_sub sub-steps per half period (5 us each at 20 kHz) are logged."""
    rot = Rotor("B")
    enc, adc_a, adc_b = Encoder(), Adc(seed=1), Adc(seed=2)
    fw = FocFirmware(T_PWM, rot.J, delay_samples=1.0)
    es = SwitchingEsc(soc0=soc0)
    w_h = K.OM_B
    h = T_PWM / 2 / n_sub
    t0w = time.time()
    # bootstrap and rail start-up: duty 0.5 on all legs, motor at rest, bridge enabled, zero phase current
    for k in range(int(round(t_boot_ms * 1e-3 / T_PWM))):
        es.advance(T_PWM, (0.5, 0.5, 0.5), 1.0, 0.0, 0.0)
    boot_wall = time.time() - t0w
    # operating point: speed jumps to hover, the firmware starts with its integrators at the hover values
    rot.w = w_h
    fw.int_w = K.Q_HOVER / fw.kt
    fw.w_est = w_h
    fw.int_q = K.R_PH * (K.Q_HOVER / fw.kt)
    fw.code_prev = enc.code(rot.th)
    rows = []
    force = (0.5, 0.5, 0.5)
    st = dict(i_q=0.0, i_d=0.0, mod=0.0)
    ia = ib = 0.0
    for k in range(int(round(t_end_ms * 1e-3 / T_PWM))):
        for half in (0, 1):
            for j in range(n_sub):
                o = es.advance(h, force, 1.0, rot.w, rot.th)
                rot.step(o["v(te1)"], h)
                rows.append([es.t, o["v(vb1)"], o["i(lh1)"], o["v(te1)"], rot.w, o["i(v.xm1.vsa)"], o["i(v.xm1.vsb)"], o["v(xe1.v12)"], o["v(xe1.v3v3)"],
                             o["v(xe1.vb_a)"] - o["v(pa1)"], o["v(ein)"], o["v(epm)"], o["v(epk)"], st["mod"], st["i_q"], st["i_d"], ia, ib, float(half), o["i(vibat)"]])
            if half == 0:
                # sample at the valley centre: the board's own shunt + amplifier + filter outputs
                ia = adc_a.amps((o["v(xe1.ia)"] - 1.65) / (1e-3 * 20.0))
                ib = adc_b.amps((o["v(xe1.ib)"] - 1.65) / (1e-3 * 20.0))
                duty_next, iqr, st = fw.step(enc.code(rot.th), ia, ib, max(o["v(vb1)"], 5.0), w_ref=w_h, enable=True)
        force = duty_next
    es.close()
    return np.array(rows), dict(wall_s=time.time() - t0w, boot_wall_s=boot_wall)


HDR = ["t_s", "v_bus_V", "i_in_A", "te_Nm", "w_rad_s", "ia_true_A", "ib_true_A", "v12_V", "v3v3_V", "v_boot_a_V", "E_in_J", "E_motor_J", "E_pack_J", "mod", "iq_A", "id_A", "ia_adc_A", "ib_adc_A", "second_half", "i_pack_A"]


def analyse(a, info, t_meas_ms):
    t = a[:, 0]
    sel = t > t[-1] - t_meas_ms * 1e-3
    c = {n: k for k, n in enumerate(HDR)}
    x = a[sel]
    de_in = x[-1, c["E_in_J"]] - x[0, c["E_in_J"]]
    de_pm = x[-1, c["E_motor_J"]] - x[0, c["E_motor_J"]]
    de_pk = x[-1, c["E_pack_J"]] - x[0, c["E_pack_J"]]
    dt = x[-1, 0] - x[0, 0]
    p_in, p_motor, p_pack = de_in / dt, de_pm / dt, de_pk / dt
    p_shaft = float(np.mean(x[:, c["te_Nm"]] * x[:, c["w_rad_s"]]))
    # ADC error: the sample is held for the period; compare with the true phase current at the sample instant (end of the first half of each period)
    k_s = np.where((a[:, c["second_half"]] == 0))[0]
    k_s = k_s[(k_s + 1 < len(a))]
    ends = [k for k in k_s if k + 1 < len(a) and a[k + 1, c["second_half"]] == 1 and t[k] > t[-1] - t_meas_ms * 1e-3]
    err = [a[k, c["ia_true_A"]] - a[k + 1, c["ia_adc_A"]] for k in ends]       # ia_adc updates at the first sub-step of the second half
    res = dict(
        v_bus_mean_V=float(np.mean(x[:, c["v_bus_V"]])), v_bus_pp_V=float(np.ptp(x[:, c["v_bus_V"]])), i_in_mean_A=float(np.mean(x[:, c["i_in_A"]])), i_in_pp_A=float(np.ptp(x[:, c["i_in_A"]])),
        p_board_in_W=float(p_in), p_motor_terminals_W=float(p_motor), p_shaft_W=p_shaft, board_loss_W=float(p_in - p_motor), board_efficiency=float(p_motor / p_in),
        p_pack_terminal_W=float(p_pack), harness_loss_W=float(p_pack - p_in), efficiency_pack_to_shaft=float(p_shaft / p_pack), motor_loss_W=float(p_motor - p_shaft),
        te_mean_Nm=float(np.mean(x[:, c["te_Nm"]])), q_hover_Nm=K.Q_HOVER, mod_max=float(np.max(x[:, c["mod"]])), mod_mean=float(np.mean(x[:, c["mod"]])),
        iq_mean_A=float(np.mean(x[:, c["iq_A"]])), id_mean_A=float(np.mean(x[:, c["id_A"]])), id_rms_A=float(np.sqrt(np.mean(x[:, c["id_A"]] ** 2))),
        v12_min_V=float(x[:, c["v12_V"]].min()), v12_max_V=float(x[:, c["v12_V"]].max()), v3v3_min_V=float(x[:, c["v3v3_V"]].min()), v3v3_max_V=float(x[:, c["v3v3_V"]].max()),
        boot_a_min_V=float(x[:, c["v_boot_a_V"]].min()),
        adc_err_mean_A=float(np.mean(err)) if err else None, adc_err_rms_A=float(np.sqrt(np.mean(np.square(err)))) if err else None,
        ia_peak_A=float(np.max(np.abs(x[:, c["ia_true_A"]]))), wall_s=info["wall_s"], t_meas_ms=t_meas_ms,
    )
    # compare with the sizing.py calculation of the same drive point
    import sizing as Z
    d = Z.drive_point(K.OM_B, K.Q_HOVER, res["v_bus_mean_V"])
    res["calc_p_dc_W"] = d["p_dc"]
    res["calc_p_inverter_loss_W"] = d["p_cond"] + d["p_sw"]
    res["calc_efficiency"] = d["eta"]
    return res


def main(t_end_ms=14.0):
    a, info = run(t_end_ms=t_end_ms)
    write_csv("s2b_switching.csv", HDR, a[::5])
    res = analyse(a, info, t_meas_ms=8.0)
    crit = [("bus ripple at the ESC bank <= 2 V peak to peak (6 percent of the bus)", res["v_bus_pp_V"] <= 2.0),
            ("modulation index <= 0.95", res["mod_max"] <= 0.95),
            ("bootstrap capacitor A never below 9 V (driver lock-out 7 V in the model)", res["boot_a_min_V"] >= 9.0),
            ("12 V rail within 11.4 to 12.6 V", 11.4 <= res["v12_min_V"] and res["v12_max_V"] <= 12.6),
            ("3.3 V rail within 3.2 to 3.4 V", 3.2 <= res["v3v3_min_V"] and res["v3v3_max_V"] <= 3.4),
            ("torque within 3 percent of the hover torque", abs(res["te_mean_Nm"] / K.Q_HOVER - 1) <= 0.03),
            ("current measured with the real shunt and amplifier: rms error <= 1.0 A", res["adc_err_rms_A"] is not None and res["adc_err_rms_A"] <= 1.0),
            ("mean d-axis current within 3 A of zero", abs(res["id_mean_A"]) <= 3.0)]
    style()
    fig, ax = plt.subplots(4, 1, figsize=(7.5, 9), sharex=False)
    t = (a[:, 0] - a[0, 0]) * 1e3
    m = t > t[-1] - 1.0
    ax[0].plot(t, a[:, 1]); ax[0].set_ylabel("bus at ESC (V)"); ax[0].set_title("S2b switching-level ESC at hover speed, full board, 20 kHz")
    ax[1].plot(t, a[:, 5], lw=0.7, label="phase A true"); ax[1].plot(t, a[:, 16], lw=0.7, label="ADC code from the board shunt + amplifier"); ax[1].set_ylabel("A"); ax[1].legend(fontsize=7)
    ax[2].plot(t[m], a[m, 1]); ax[2].set_ylabel("bus (V), last 1 ms"); ax[2].set_xlabel("ms")
    ax2 = ax[2].twinx(); ax2.plot(t[m], a[m, 2], "r", lw=0.7); ax2.set_ylabel("pack-side current (A)")
    ax[3].plot(t, a[:, 9], label="bootstrap A (VB-VS)"); ax[3].plot(t, a[:, 7], label="12 V"); ax[3].plot(t, a[:, 8], label="3.3 V"); ax[3].legend(fontsize=7); ax[3].set_ylabel("V"); ax[3].set_xlabel("ms")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s2b_switching.png"))
    return record("s2b_switching", "At hover speed with the real 20 kHz switching board (12 MOSFETs, drivers, shunts, bank), what are the bus ripple, the bootstrap and rail voltages, the current measurement error "
                  "and the board efficiency?", crit, res, True,
                  notes=f"Only {t_end_ms} ms are simulated ({info['wall_s']:.0f} s wall). Edge details (Vds overshoot, dead-time currents) are not read out: outputs are sampled every 5 us.")


if __name__ == "__main__":
    t_ms = float(sys.argv[1]) if len(sys.argv) > 1 else 14.0
    main(t_ms)
