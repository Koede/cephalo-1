"""S-A4  Kill chain and watchdog on the REAL flight board netlist.  python3 s_a4_kill.py   (about 1 minute)

Question: when the flight MCU hangs (stops kicking the watchdog, GPIO outputs frozen as they are), does the hardware alone (a) pull FAULT_N low to both ESCs and
(b) after a delay drive BMS DFETOFF, how fast, and does it stay latched when the MCU "recovers"?  Is the chain safe at power-up (motors disabled before the firmware runs)?
Does opening the e-stop loop pull FAULT_N low in under 1 ms without help from the MCU?  Does a software kill request (KILL_REQ) latch?
Method: the flight board netlist built from boards/flight/circuit.py (the same object that makes the KiCad schematic), the MCU pins driven by behavioural GPIO sources
(50 ohm push-pull, high impedance until the firmware "boots"), 3.3 V supply ramp.  The kill chain parts are the real nets.
Fidelity: logic gates are smooth tanh behavioural models (no propagation delay beyond 20 ohm x 3 pF), the watchdog is a behavioural counter model with TWD set to 10 ms
[assumed, a MAX6369-class part has 1 ms to 10 s settings from its SET pins, the timing here is NOT from a datasheet], the open-drain stage is a 25 ohm pull-down.
Logic thresholds are Vcc/2 with 80 mV tanh width: real parts have 1.65 V minimum supply and 30 to 70 percent thresholds, which this does not model.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from common import *          # noqa: E402,F401

SW = ".model SWG SW(Vt=0.5 Vh=0.05 Ron=50 Roff=1e9)"


def gpio(name, node, drive_expr, enable_time):
    """MCU GPIO as push-pull 50 ohm output that is high impedance before enable_time (a time) and drives drive_expr afterwards."""
    return [f"B{name}d {name}_i 0 V={drive_expr}",
            f"V{name}e {name}_e 0 PWL(0 0 {enable_time:.9g} 0 {enable_time + 1e-6:.9g} 1)",
            f"S{name} {name}_i {node} {name}_e 0 SWG"]


def deck(t_boot=0.04, t_motor_en=0.05, t_estop_open=None, t_estop_len=5e-3, t_hang=None, t_recover=None, t_killreq=None, armed=True, t_end=0.25, t_lose_3v3=None):
    c = board("flight")
    # WD_KICK: a 1 kHz square wave with 20 ns edges (PWL), from the boot time on.  A hung MCU keeps its last GPIO state: the pin is frozen low from t_hang
    # until t_recover (None: never).
    def kick_pwl():
        pts, tt, lvl = [(0, 0)], t_boot, 0
        while tt < t_end:
            if t_hang is not None and tt >= t_hang and (t_recover is None or tt < t_recover):
                tt = t_recover if t_recover is not None else t_end
                lvl = 0
                pts.append((tt, 0))
                continue
            lvl = 1 - lvl
            pts += [(tt, 3.3 * (1 - lvl)), (tt + 20e-9, 3.3 * lvl)]
            tt += 0.5e-3
        return "PWL(" + " ".join(f"{a:.9g} {b:.5g}" for a, b in pts) + ")"
    kick_expr = None
    tb = [
        SW,
        f"Vin V3V3_IN 0 " + ("PWL(0 0 1m 3.3)" if t_lose_3v3 is None else f"PWL(0 0 1m 3.3 {t_lose_3v3:.9g} 3.3 {t_lose_3v3 + 100e-6:.9g} 0)"),
        "Vsw sw_in 0 DC 3.3",
        # e-stop loop: normally closed contact between 3V3_SW and ESTOP_C; arm switch closed after the MCU is up
        ".model SWC SW(Vt=0.5 Vh=0.05 Ron=0.05 Roff=1e9)",
        "Ves es_ctl 0 DC 1" if t_estop_open is None else f"Ves es_ctl 0 PWL(0 1 {t_estop_open:.9g} 1 {t_estop_open + 1e-6:.9g} 0 {t_estop_open + t_estop_len:.9g} 0 {t_estop_open + t_estop_len + 1e-6:.9g} 1)",
        "Sest 3V3_SW ESTOP_C es_ctl 0 SWC",
        "Sarm 3V3_SW ARMSW_C ar_ctl 0 SWC",
        f"Var ar_ctl 0 {'DC 1' if armed else 'DC 0'}",
        # BMS DFETOFF line: observed through the 100k to ground that is on the board
        # supply and extra loads
        # design2: the ESC FAULT_N input network is the REAL one (esc_fault_input.cir: 10 k pull-down R33, the AND gate U14 FAULT_N AND OC_N -> BRK_N, pull-ups and decoupling of the ESC 3.3 V rail),
        # made by make_esc_fault_subckt.py from boards/esc/circuit.py; the ESC's own 3.3 V supply is a 3.3 V source here (the ESC logic supply is S-LOGIC-SAG, not this sim); OC_N is high (no over-current).
        "Vesc33 ESC33 0 DC 3.3", "Cfa ESCA_FAULT_N 0 100p",
        "XEA ESCA_FAULT_N ocn_a BRK_A ESC33 ESCFN", "XEB ESCB_FAULT_N ocn_b BRK_B ESC33 ESCFN",
    ]
    tb += open(os.path.join(HERE, "esc_fault_input.cir")).read().split("\n")
    tb += [f"BWD_KICKd WD_KICK_i 0 V=V(wdk)", f"VWDK wdk 0 {kick_pwl()}", f"VWD_KICKe WD_KICK_e 0 PWL(0 0 {t_boot:.9g} 0 {t_boot + 1e-6:.9g} 1)", "SWD_KICK WD_KICK_i WD_KICK WD_KICK_e 0 SWG"]
    tb += gpio("WD_ARM_N", "WD_ARM_N", "0", t_boot + 1e-3)
    # MOTOR_EN stays high after t_motor_en; a software kill drops it?  No: KILL_REQ is a separate pin, MOTOR_EN stays at its last value
    tb += gpio("MOTOR_EN", "MOTOR_EN", "3.3", t_motor_en)
    tb += gpio("KILL_REQ", "KILL_REQ", (f"(time>{t_killreq})*3.3" if t_killreq else "0"), t_boot)
    deck = c.spice_netlist(extra=tb, title="S-A4 kill chain")
    return deck


SAVE = ["v(brk_a)", "v(3v3d)", "v(wd_kick)", "v(wdo_n)", "v(wd_fail)", "v(klatch)", "v(kill_state)", "v(esca_fault_n)", "v(escb_fault_n)", "v(dfetoff)", "v(estop_ok)", "v(motor_en)", "v(por_ok)", "v(ea_ok)"]


def run(**kw):
    d = deck(**kw)
    t_end = kw.get("t_end", 0.25)
    return run_tran(d, t_end, 2e-6, SAVE, tmax=20e-6, options=".options method=gear reltol=0.003 itl4=200", timeout=280.0)


def main():
    style()
    # pullups on the ESC side of FAULT_N: the ESC board has its own pull-up; model 10 k to 3.3 V at each ESC [assumed, the ESC board is not in this folder]
    # added in deck() would be cleaner; we add them here through a global replacement of the testbench
    res = {}
    crit = []
    # --- run 1: normal boot, e-stop glitch, hang, recovery
    t_boot, t_men = 0.04, 0.05
    t_estop, t_hang, t_rec = 0.10, 0.15, 0.20
    r = run(t_boot=t_boot, t_motor_en=t_men, t_estop_open=t_estop, t_estop_len=3e-3, t_hang=t_hang, t_recover=t_rec, t_end=0.25)
    t = r["time"]
    fa = r["v(esca_fault_n)"]
    # power-up
    por = first_cross(t, r["v(por_ok)"], 1.65)
    res["por_ok_rises_ms"] = por * 1e3
    pu_fa = float(np.interp(0.02, t, fa))
    res["fault_n_A_at_20ms_V_mcu_in_reset"] = pu_fa
    res["dfetoff_max_before_boot_V"] = float(r["v(dfetoff)"][t < t_boot].max())
    crit.append(("power-up, MCU not booted: FAULT_N (ESC A) is low (motors disabled) at 20 ms [push-pull output, the 10 k pull-down of the ESC side is in the testbench]", pu_fa < 0.5))
    crit.append(("power-up: BMS DFETOFF stays low (pack stays closed) before the firmware runs", res["dfetoff_max_before_boot_V"] < 0.3))
    ba = r["v(brk_a)"]
    res["brk_n_A_at_20ms_V"] = float(np.interp(0.02, t, ba))
    crit.append(("design2: ESC BRK_N (TIM1_BKIN input) is low at 20 ms while FAULT_N is low (real ESC AND gate and pull-downs on the net)", res["brk_n_A_at_20ms_V"] < 0.5))
    # release after arm
    t_rel = first_cross(t, fa, 1.65, True, t0=t_men)
    res["fault_n_released_after_motor_en_ms"] = (t_rel - t_men) * 1e3
    crit.append(("MOTOR_EN with e-stop and arm closed releases FAULT_N within 1 ms", (t_rel - t_men) < 1e-3))
    # estop
    t_fall = first_cross(t, fa, 1.65, False, t0=t_estop - 1e-4)
    res["estop_open_to_fault_low_us"] = (t_fall - t_estop) * 1e6
    crit.append(("e-stop loop opened: FAULT_N low within 1 ms, no MCU involved", (t_fall - t_estop) < 1e-3))
    t_back = first_cross(t, fa, 1.65, True, t0=t_estop + 3e-3)
    res["estop_closed_to_fault_released_us"] = (t_back - (t_estop + 3e-3)) * 1e6
    res["estop_is_latched"] = bool(np.isnan(t_back))
    # hang
    # last kick edge before the hang
    k_last = t[(t < t_hang) & (r["v(wd_kick)"] > 1.65)].max()
    t_wdo = first_cross(t, r["v(wdo_n)"], 1.65, False, t0=t_hang)
    t_f = first_cross(t, fa, 1.65, False, t0=t_hang)
    t_d = first_cross(t, r["v(dfetoff)"], 1.65, True, t0=t_hang)
    res["hang_to_wdo_low_ms"] = (t_wdo - k_last) * 1e3
    res["hang_to_fault_n_low_ms"] = (t_f - k_last) * 1e3
    res["hang_to_dfetoff_high_ms"] = (t_d - k_last) * 1e3
    crit.append(("MCU hang: FAULT_N low within 15 ms of the last kick (10 ms watchdog + chain)", (t_f - k_last) < 15e-3))
    crit.append(("MCU hang: DFETOFF high (pack opened) within 50 ms of the last kick", (t_d - k_last) < 50e-3))
    # latched after recovery
    fa_end = float(np.interp(0.24, t, fa))
    res["fault_n_A_at_240ms_after_mcu_recovered_V"] = fa_end
    res["dfetoff_at_240ms_V"] = float(np.interp(0.24, t, r["v(dfetoff)"]))
    crit.append(("after the MCU kicks again at 200 ms the kill stays latched: FAULT_N still low at 240 ms", fa_end < 0.5))
    crit.append(("... and DFETOFF still high at 240 ms", res["dfetoff_at_240ms_V"] > 1.65))
    # --- run 2: software kill request
    r2 = run(t_boot=0.04, t_motor_en=0.05, t_killreq=0.12, t_end=0.2)
    t2 = r2["time"]
    tk = first_cross(t2, r2["v(esca_fault_n)"], 1.65, False, t0=0.12 - 1e-4)
    td2 = first_cross(t2, r2["v(dfetoff)"], 1.65, True, t0=0.12 - 1e-4)
    res["killreq_to_fault_low_us"] = (tk - 0.12) * 1e6
    res["killreq_to_dfetoff_high_ms"] = (td2 - 0.12) * 1e3
    crit.append(("software KILL_REQ: FAULT_N low within 1 ms and DFETOFF within 50 ms, latched", (tk - 0.12) < 1e-3 and (td2 - 0.12) < 50e-3 and float(np.interp(0.19, t2, r2["v(esca_fault_n)"])) < 0.5))
    # --- run 3: MCU hangs BEFORE it arms the watchdog (WD_ARM_N never driven low): stays a no-motor state, no kill
    r3 = run(t_boot=10.0, t_motor_en=10.0, t_end=0.1)   # MCU never boots
    t3 = r3["time"]
    res["never_booted_fault_n_V"] = float(r3["v(esca_fault_n)"][-1])
    res["never_booted_dfetoff_V"] = float(r3["v(dfetoff)"][-1])
    crit.append(("MCU never boots: FAULT_N stays low (motors off) and DFETOFF stays low (the pack is NOT killed by a dead MCU: the watchdog is armed by firmware)", res["never_booted_fault_n_V"] < 0.5 and res["never_booted_dfetoff_V"] < 0.3))
    # --- run 4: the flight 3.3 V rail is lost completely at 120 ms (power board fault, connector pulled) while the MCU runs and the motors are enabled
    r4 = run(t_boot=0.04, t_motor_en=0.05, t_lose_3v3=0.12, t_end=0.2)
    t4 = r4["time"]
    tl = first_cross(t4, r4["v(esca_fault_n)"], 1.65, False, t0=0.12 - 1e-4)
    res["supply_lost_to_fault_low_us"] = (tl - 0.12) * 1e6
    res["supply_lost_dfetoff_max_V"] = float(r4["v(dfetoff)"][t4 > 0.12].max())
    crit.append(("flight 3.3 V lost with the motors running: FAULT_N goes low within 1 ms with no firmware (dead flight board = fault)", (tl - 0.12) < 1e-3))
    crit.append(("... and the pack is NOT opened by that (DFETOFF stays below 0.3 V; the 100 k pull-down holds it)", res["supply_lost_dfetoff_max_V"] < 0.3))
    fig, ax = plt.subplots(4, 1, figsize=(8, 9), sharex=True)
    ax[0].plot(t * 1e3, r["v(3v3d)"], label="3V3D"); ax[0].plot(t * 1e3, r["v(por_ok)"], label="POR_OK"); ax[0].legend(); ax[0].set_ylabel("V")
    ax[0].set_title("S-A4 flight board kill chain, real netlist: boot at 40 ms, e-stop glitch 100 to 103 ms, MCU hang at 150 ms, MCU 'recovers' 200 ms")
    ax[1].plot(t * 1e3, r["v(wd_kick)"], lw=0.5, label="WD_KICK"); ax[1].plot(t * 1e3, r["v(wdo_n)"], label="WDO_N"); ax[1].plot(t * 1e3, r["v(motor_en)"], label="MOTOR_EN"); ax[1].legend(loc="center left"); ax[1].set_ylabel("V")
    ax[2].plot(t * 1e3, r["v(estop_ok)"], label="ESTOP_OK"); ax[2].plot(t * 1e3, r["v(klatch)"], label="KLATCH"); ax[2].plot(t * 1e3, r["v(kill_state)"], label="KILL_STATE"); ax[2].legend(loc="center left"); ax[2].set_ylabel("V")
    ax[3].plot(t * 1e3, fa, label="ESC A FAULT_N (push-pull from the flight board, 10k pull-down on the ESC)"); ax[3].plot(t * 1e3, r["v(dfetoff)"], label="BMS DFETOFF"); ax[3].legend(loc="center left"); ax[3].set_ylabel("V"); ax[3].set_xlabel("ms")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_a4_kill.png"))
    write_csv("s_a4_kill.csv", ["t_s", "wd_kick", "wdo_n", "klatch", "kill_state", "fault_n_A", "dfetoff"], np.c_[t, r["v(wd_kick)"], r["v(wdo_n)"], r["v(klatch)"], r["v(kill_state)"], fa, r["v(dfetoff)"]][::5])
    return record("s_a4_kill", "Does the hardware alone disable the motors and open the pack when the MCU hangs, and is the chain safe at power-up?", crit, res,
                  notes="Fidelity: behavioural gates and watchdog (see the module docstring). TWD 10 ms is assumed. ESC-side 10 k pull-down is a requested change to the ESC board.")


if __name__ == "__main__":
    main()
