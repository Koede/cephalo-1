"""S-THERMAL (new in design2): ESC box temperature: FET losses at hover, at the climb peak and at the case given in the task (58 A bus, 22 A peak per phase), still air in the closed ball, plastic housing.  python3 s_thermal.py

Losses (calc, same formulas as sizing.py: conduction p = 3 Irms^2 R_leg with Irms = Ipk / sqrt 2, R_leg = 1.45 x 2.6 mohm / 2 parallel + 0.5 mohm shunt share (half of 1 mohm) + 0.3 mohm trace = 2.685 mohm; switching p = 3 f E_ref (V / 30) (2 Ipk / pi / 30);
logic 1.6 W) with the FET numbers of sizing.py [recall class, assumed].  Thermal model (assumptions, all [assumed]): one lumped node for the box (board, FETs, housing, 2 mm Al plate: 42 J/K), one resistance to the air inside the ball
(housing 45.6 cm2 exposed at h = 8 W/m2K natural convection plus radiation in parallel with the 2 mm Al plate through a 8 K/W pad to the deck), the air inside the closed ball warms because all the losses of the robot stay inside:
the whole robot (5.26 kg [repo body_spec], c = 0.9 J/gK) takes the heat in the 184 s of hover (the ball outside is not a sink on this time scale).  FET junction above the board: P_fet x 45 K/W [assumed in sizing.py].
Not modelled: radiation inside the ball, the plate and deck as distributed bodies, the spread between the two ESC, the motor winding heating the shell nearby (80 W each in 184 s: dT of the winding 81.5 K [repo body_spec]).
Limits: housing 60 C (PLA class: softening near 60 C [recall]; PETG about 75 C; PA12 above 100 C), FET junction 125 C (150 C class derated [assumed]), electrolytic capacitors 105 C [recall class], T ambient 25 C [assumed]."""
import math

import numpy as np

from common_sim import *          # noqa: F401,F403
import json

SZ = json.load(open(os.path.join(DESIGN, "sizing.json")))
FSW, E_REF = 20e3, 25e-6
R_LEG = 1.45 * 2.6e-3 / 2 + 0.5e-3 + 0.3e-3
P_LOGIC = 1.6
T_AMB = 25.0
C_BOX = 31.0 + 11.0            # J/K: 35 g box at 0.9 J/gK + 12 g Al plate
H_EXT, A_EXT = 8.0, 45.6e-4
R_EXT = 1.0 / (H_EXT * A_EXT)            # K/W
R_PLATE = 8.0                            # K/W through the plate and pad into the deck
R_BOX = 1.0 / (1.0 / R_EXT + 1.0 / R_PLATE)
C_ROBOT = 5.26e3 * 0.9                   # J/K
P_ROBOT = 2 * (79.5 + 6.0 + 8.2) + 14.0   # W: two windings, iron, ESC, avionics (hover) [repo body_spec thermal_v2, power]
T_HOVER = 183.8                          # s [repo body_spec thermal_v2.model.T_hover_s]
RTH_JB = 45.0


def losses(ipk, vbus):
    p_cond = 3 * (ipk / math.sqrt(2)) ** 2 * R_LEG
    p_sw = 3 * FSW * E_REF * (vbus / 30.0) * (2 * ipk / math.pi / 30.0)
    return p_cond, p_sw, P_LOGIC


def box_temp(p, t, r_box=R_BOX, t_air_rise=0.0):
    tau = r_box * C_BOX
    return p * r_box * (1 - math.exp(-t / tau)), tau


def main():
    mt = SZ["operating_points"]["max_thrust_2060rpm"]
    hv = SZ["operating_points"]["hover"]
    cases = {
        "hover_B (sizing, 35.3 A peak phase)": (hv["rows"]["soc50"]["B"]["iq_pk"], hv["rows"]["soc50"]["vbus"]),
        "max_thrust (sizing, SOC 15 %)": (SZ["headline"]["max_thrust_iq_pk"], SZ["headline"]["max_thrust_V_soc15"]),
        "task case: 22 A peak per phase": (22.0, 27.0),
        "OC trip level 58.9 A peak, 24 V (not sustained: fault)": (58.9, 24.0),
    }
    out = {}
    d_air = P_ROBOT * T_HOVER / C_ROBOT
    out["interior_air_rise_in_hover_K"] = d_air
    out["robot_loss_W"] = P_ROBOT
    out["R_box_K_per_W"] = R_BOX
    out["tau_s"] = R_BOX * C_BOX
    crit = []
    for name, (ipk, v) in cases.items():
        pc, ps, pl = losses(ipk, v)
        ptot = pc + ps + pl
        p_fet = (pc + ps) / 12.0
        d_box, tau = box_temp(ptot, T_HOVER)
        t_box = T_AMB + d_air + d_box
        t_hot_steady = T_AMB + d_air + ptot * R_BOX
        out[name] = dict(Ipk_A=ipk, vbus_V=v, p_cond_W=pc, p_sw_W=ps, p_logic_W=pl, p_total_W=ptot, p_per_fet_W=p_fet, dT_box_at_184s_K=d_box, T_box_at_184s_C=t_box, T_fet_at_184s_C=t_box + p_fet * RTH_JB,
                         T_box_steady_C=t_hot_steady, adiabatic_dT_at_184s_K=ptot * T_HOVER / C_BOX)
    hv_o = out["hover_B (sizing, 35.3 A peak phase)"]
    mt_o = out["max_thrust (sizing, SOC 15 %)"]
    # sensitivity of the hover box temperature to the unknown resistance
    sens = []
    for r in (3.0, 6.0, 12.0, 24.0):
        d, _ = box_temp(hv_o["p_total_W"], T_HOVER, r)
        sens.append(dict(R_K_per_W=r, T_box_at_184s_C=T_AMB + d_air + d))
    out["sensitivity_hover"] = sens
    out["repo_loss_W_each"] = 8.2
    out["note"] = "the task case (22 A peak) is LOWER than the repo hover phase current (35.3 A peak [repo]); all three are reported"
    crit += [("hover: housing at 184 s at most 60 C (PLA class limit [assumed])", hv_o["T_box_at_184s_C"] <= 60.0),
             ("hover: FET junction at 184 s at most 125 C", hv_o["T_fet_at_184s_C"] <= 125.0),
             ("max thrust held for 184 s: housing at most 60 C", mt_o["T_box_at_184s_C"] <= 60.0),
             ("max thrust held for 184 s: FET junction at most 125 C", mt_o["T_fet_at_184s_C"] <= 125.0),
             ("hover steady state (if it were held for ever): housing at most 60 C", hv_o["T_box_steady_C"] <= 60.0)]
    style()
    t = np.linspace(0, 600, 300)
    fig, ax = plt.subplots(figsize=(6.5, 3.6))
    for name, o in out.items():
        if isinstance(o, dict) and "p_total_W" in o:
            ax.plot(t, [T_AMB + d_air * min(1.0, tt / T_HOVER) + o["p_total_W"] * R_BOX * (1 - math.exp(-tt / (R_BOX * C_BOX))) for tt in t], label=f"{name.split(' (')[0]}  {o['p_total_W']:.1f} W")
    ax.axhline(60, color="r", ls="--", lw=0.8); ax.text(5, 61, "housing limit 60 C (PLA class)", fontsize=7)
    ax.axvline(T_HOVER, color="k", ls=":", lw=0.8); ax.set_xlabel("s"); ax.set_ylabel("ESC box temperature (C)"); ax.legend(fontsize=6); ax.set_title("S-THERMAL ESC box: lumped estimate (assumptions in the docstring)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_thermal.png"))
    return record("s_thermal", "How hot does an ESC box get in a closed ball in 184 s of hover or climb?", crit, out, True, notes="lumped estimate, all resistances [assumed]; a hot-spot test needs the real box")


if __name__ == "__main__":
    main()
