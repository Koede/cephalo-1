"""S-BUDGET (new in design2 v3): the rotor-board current budget for the firmware (cosim D1).   python3 s_budget.py

Reads sims/out/s_standup_current.json (physics plant, run by s_standup_current.py) and computes the supply chain from the pack to the servo for one rotor board:
 servo stall and torque-limited currents -> 12 V rail -> buck -> hot-swap -> three V+ slip rings -> ring-feed switch -> fuse -> pack.
Everything is arithmetic on stated constants; the SPICE check of the same chain is s_standup_supply.py.  Output: out/s_budget.json (+ figure).

Servo model (physics/plant.py Servo.update [repo]): I = I_nl + (I_st - I_nl) * min(1, tau / tau_stall) at 12 V.  The torque limit register of the servo (MOVE9 has a torque limit field, firmware D5)
limits tau, hence the current; "stall current at a torque limit" is the worst case of a servo that is blocked while that limit is set.
"""
import json
import os
import numpy as np
from common_sim import *               # noqa: F401,F403

SERVO = {"crank": dict(model="STS3250", I_nl=0.30, I_st=4.2, tau=4.9, V=12.0), "winch": dict(model="STS3215", I_nl=0.24, I_st=2.7, tau=2.94, V=12.0),
         "sel": dict(model="SCS0009", I_nl=0.10, I_st=0.9, tau=0.23, V=6.0)}        # [repo rev5/arms_actuators.json, physics/plant.py SERVO]
# torque limits proposed for the stand-up and the swing steps [calc from the plant peaks: crank 3.68 N m, winch cord force 27 N x 10 mm spool = 0.27 N m (physics S2, sims/out/s_standup_current.json)]
LIMIT = {"crank": 3.9, "winch": 0.60}          # N m; the S2 criterion P2 is 80 percent of stall = 3.92 N m for the crank
PLANT_PEAK = {"crank": 3.68, "winch": 0.27}


def i_at(servo, tau):
    s = SERVO[servo]
    return s["I_nl"] + (s["I_st"] - s["I_nl"]) * min(1.0, tau / s["tau"])


def main():
    out = {}
    stall = {k: v["I_st"] for k, v in SERVO.items()}
    lim = {k: i_at(k, LIMIT[k]) for k in LIMIT}
    arm_stall = stall["crank"] + stall["winch"]
    arm_lim = lim["crank"] + lim["winch"]
    out["servo_stall_A"] = stall
    out["torque_limit_Nm"] = LIMIT
    out["current_at_limit_A"] = lim
    out["arm_swing_stall_A"] = arm_stall                 # 6.9
    out["arm_swing_at_limit_A"] = arm_lim                # 4.14
    out["board_two_arms_stall_sum_A"] = 2 * arm_stall     # 13.8, cosim D1
    out["board_two_arms_at_limit_A"] = 2 * arm_lim
    out["plant_peak_margin_crank"] = LIMIT["crank"] / PLANT_PEAK["crank"]
    out["plant_peak_margin_winch"] = LIMIT["winch"] / PLANT_PEAK["winch"]
    # plant (sim)
    try:
        sc = json.load(open(os.path.join(OUT, "s_standup_current.json")))
        out["plant_peak_board_A"] = {v: sc[v]["up"]["board_12V_peak_A"]["A"] for v in sc}
        out["plant_peak_board_B"] = {v: sc[v]["up"]["board_12V_peak_A"]["B"] for v in sc}
        out["plant_time_above_5A_s"] = None
    except Exception as e:                                # noqa: BLE001
        out["plant_peak_note"] = f"s_standup_current.json missing: {e}"
    BUDGET = 8.5          # A at 12 V, the number given to the firmware
    out["budget_A_at_12V"] = BUDGET
    out["budget_margin_over_two_arms_at_limit"] = BUDGET / (2 * arm_lim)
    # chain
    eta12, eta6 = 0.93, 0.90            # [assumed] 15 A class synchronous buck at 12 V out; 6 V buck behind it
    r_ring, n = 0.015, 3                # [assumed] 15 mohm per ring (a reseller listing gives <= 10 mohm at 5 rpm [web]); three V+ and three GND rings
    r_wire = 2 * 0.4 * 0.021            # 18 AWG 21 mohm/m [recall], 0.4 m each way, J9 or J10 of the power board
    r_f2, r_sw, r_hs = 8e-3, 31e-3, 31e-3
    rows = []
    for vpack in (22.4, 24.0, 26.4, 29.6, 33.6):
        for label, i12 in (("budget 8.5 A", BUDGET), ("plant peak A 7.0 A", 7.0), ("stall sum 13.8 A", 13.8), ("two arm eFuse limits 10 A", 10.0)):
            p_out = i12 * 12.0 + 0.1 * 3.3 / 0.9                                    # 12 V servos + the 25 mA MCU (3.3 V)
            i_in = p_out / eta12 / vpack
            # the input drops: iterate once
            r_tot = r_f2 + r_sw + r_hs + r_wire + 2 * r_ring / n
            v_in = vpack - i_in * r_tot
            i_in = p_out / eta12 / v_in
            rows.append(dict(v_pack=vpack, case=label, i12_A=i12, i_ring_total_A=i_in, per_vplus_ring_A=i_in / n, pct_of_2A=100 * i_in / n / 2.0, drop_V=i_in * r_tot,
                             p_contacts_W=2 * (i_in / n) ** 2 * r_ring * n, p_buck_loss_W=p_out * (1 / eta12 - 1), over_hotswap_limit=bool(i_in > 5.5)))
    out["chain"] = rows
    # firmware budget vs pack voltage: the largest 12 V current whose ring current stays at 1.6 A per V+ ring (80 percent of 2 A) and under the 5.5 A hot-swap limit
    fb = {}
    for vpack in (22.4, 24.0, 26.4, 29.6, 33.6):
        i_ring_max = min(3 * 1.6, 5.5 / 1.05)
        r_tot = r_f2 + r_sw + r_hs + r_wire + 2 * r_ring / n
        v_in = vpack - i_ring_max * r_tot
        p_out_max = i_ring_max * v_in * eta12
        fb[f"{vpack:g}"] = (p_out_max - 0.11) / 12.0
    out["max_12V_current_for_ring_80pct_A"] = fb
    out["firmware_budget_rule"] = ("budget_mA = 8500 at pack >= 26.4 V (71 percent of the ring rating); below 26.4 V the stand-up is not allowed (flight rule: land by 27 V); "
                                    "the sum counts, per moving servo, the current at its torque limit (crank 3.9 N m = 3.40 A, winch 0.60 N m = 0.74 A), not the stall current")
    # connectors and wires
    out["arm_connector"] = dict(v2="4 pins: 12 V, 6 V, GND, data; up to 5.0 + 2.0 A returns on ONE ground pin", v3="J2/J3 power pair 12 V + GND (20 AWG, 5 A eFuse), J11/J12 signal triple 6 V + GND + data (24 AWG, 2 A)",
                                 wire_drop_20AWG_V=float(4.14 * 2 * 0.3 * 0.0333), note="20 AWG 33 mohm/m [recall], 0.3 m each way")
    out["ring_feed_chain"] = dict(F2_A=15, ring_feed_ilim_A=5.5, two_feeds_A=11.0, J1_A=20, F1_A=5, fixed_rails_max_A=5, note="11 A + 5 A = 16 A of 20 A on J1; F2 does not blow in a rotor fault: the 5.5 A limit acts first")
    out["pack_sag_mV"] = {f"R{r}": float(1e3 * (r * 1e-3) * (4.2 + 2.2)) for r in (30, 40, 50, 60)}   # both boards at budget, 26.4 V: 4.2 A and 2.2 A ring [rough]
    # stand-up sequencing constraint if the hardware limit is hit (fallback)
    out["fallback_if_no_torque_limit"] = ("Without torque limits the stall sum of two arms is 13.8 A: the arm eFuses (5 A each) limit at 10 A and latch, the ring side would need 6.1 A (2.0 A per ring at 29.6 V). "
                                          "Only ONE arm per rotor board may swing at a time (6.9 A at stall); the pairs are then adjacent arms (0 and 1, then 2 and 3), cosim C2 tilt 16 deg and slip 146 mm. "
                                          "The feet stay on the floor between the pairs only if the first pair stops at a pose in which the body is supported by the other two feet.")
    json.dump(out, open(os.path.join(OUT, "s_budget.json"), "w"), indent=1, default=float)
    style()
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
    labels = ["firmware v2\nbudget", "two arms\nstall sum", "two arms at\ntorque limit", "plant peak\nrotor A", "plant peak\nrotor B", "v3 budget", "arm eFuses\n2 x 5 A", "buck limit", "v2 buck"]
    vals = [11.0, 13.8, 2 * arm_lim, 7.0, 3.2, BUDGET, 10.0, 12.0, 6.5]
    cols = ["#999", "#c44", "#48a", "#4a8", "#4a8", "#222", "#a84", "#a84", "#c88"]
    ax[0].bar(range(len(vals)), vals, color=cols)
    ax[0].set_xticks(range(len(vals))); ax[0].set_xticklabels(labels, rotation=45, ha="right", fontsize=6.5); ax[0].set_ylabel("A at 12 V, one rotor board"); ax[0].set_title("D1: what is asked and what the board can give")
    for v in (24.0, 26.4, 29.6, 33.6):
        pts = [(r["i12_A"], r["per_vplus_ring_A"]) for r in rows if r["v_pack"] == v]
        ax[1].plot([p[0] for p in pts], [p[1] for p in pts], "o-", label=f"{v} V")
    ax[1].axhline(2.0, color="r", ls=":"); ax[1].axhline(1.6, color="orange", ls=":"); ax[1].set_xlabel("A at 12 V"); ax[1].set_ylabel("A per V+ ring"); ax[1].legend(); ax[1].set_title("ring current (red: 2 A rating, orange: 80 %)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_budget.png"))
    print(json.dumps({k: out[k] for k in ("arm_swing_stall_A", "arm_swing_at_limit_A", "board_two_arms_stall_sum_A", "board_two_arms_at_limit_A", "budget_A_at_12V", "max_12V_current_for_ring_80pct_A")}, indent=1))
    for r in rows:
        if r["v_pack"] in (26.4, 29.6):
            print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items()})
    return out


if __name__ == "__main__":
    main()
