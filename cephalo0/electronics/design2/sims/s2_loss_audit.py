"""Loss audit of the closed-loop hover sim (S2): where do the watts go?  python3 s2_loss_audit.py [soc0]   (about 60 s)

The S2 sim gives 1286 W at the bus for 1026 W of propeller shaft power; the sizing.py calculation gives about 1210 W.  This script runs the same closed loop for 0.4 s of hover
and measures, in the circuit, the power at each node of the chain: pack terminal, ESC input, motor terminals, mechanical (te * w), shaft (propeller torque * w), friction.
Then the copper loss from the measured phase currents (including the d-axis current of the firmware) and the difference to the model are compared with the calculation.
"""
import sys

import numpy as np

from common_sim import *                       # noqa: F401,F403
from plant import System, K
from flight_sims import precharge, hover_state, HDR


def integrators():
    """Energy integrals (J) taken inside the circuit simulation (B source into a 1 F capacitor), so that the average powers do not depend on the 100 us sampling of the outputs."""
    L, outs = [], []
    for k in (1, 2):
        L += [f"Bein{k} 0 ein{k} I = V(vb{k})*I(Lh{k})", f"Cein{k} ein{k} 0 1", f"Rein{k} ein{k} 0 1e12",
              f"Bepm{k} 0 epm{k} I = V(pa{k})*I(v.xm{k}.vsa)+V(pb{k})*I(v.xm{k}.vsb)+V(pc{k})*I(v.xm{k}.vsc)", f"Cepm{k} epm{k} 0 1", f"Repm{k} epm{k} 0 1e12",
              f"Bemm{k} 0 emm{k} I = V(te{k})*V(w{k})", f"Cemm{k} emm{k} 0 1", f"Remm{k} emm{k} 0 1e12",
              f"Bcu{k} 0 ecu{k} I = {K.R_PH}*(I(v.xm{k}.vsa)*I(v.xm{k}.vsa)+I(v.xm{k}.vsb)*I(v.xm{k}.vsb)+I(v.xm{k}.vsc)*I(v.xm{k}.vsc))", f"Ccu{k} ecu{k} 0 1", f"Rcu{k} ecu{k} 0 1e12"]
        outs += [f"v(ein{k})", f"v(epm{k})", f"v(emm{k})", f"v(ecu{k})"]
    L += ["Bepk 0 epk I = V(packp)*I(Vibat)", "Cepk epk 0 1", "Repk epk 0 1e12", "Bepp 0 epp I = V(pk_x)*I(Vibat)", "Cepp epp 0 1", "Repp epp 0 1e12"]
    outs += ["v(epk)", "v(epp)"]
    return L, outs


def main(soc0=0.5, t_hold=0.4):
    L, outs = integrators()
    sy = System(n_esc=2, bms=True, soc0=soc0, dt=100e-6, lite=True, extra_lines=L, extra_outputs=outs)
    precharge(sy)
    hover_state(sy)
    t_start = sy.t
    first = None
    idl, iql = [], []
    wl = [[], []]
    qload = [[], []]
    while sy.t < t_start + t_hold:
        o, f = sy.step([{"enable": True, "w_ref": K.OM_B}, {"enable": True, "w_ref": K.OM_A}])
        if sy.t >= t_start + 0.2:
            if first is None:
                first = dict(o); t_a = sy.t
            idl.append((f[0]["i_d"], f[1]["i_d"])); iql.append((f[0]["i_q"], f[1]["i_q"]))
            for k in range(2):
                wl[k].append(sy.rotors[k].w); qload[k].append(sy.rotors[k].q_load)
    last = dict(o); t_b = sy.t
    sy.close()
    dt = t_b - t_a
    P = lambda key: (last[key] - first[key]) / dt
    res = dict(window_s=dt, p_pack_terminal_W=P("v(epp)"), p_bus_after_bms_W=P("v(epk)"),
               p_esc_in_W=[P("v(ein1)"), P("v(ein2)")], p_motor_terminals_W=[P("v(epm1)"), P("v(epm2)")], p_electromagnetic_W=[P("v(emm1)"), P("v(emm2)")], cu_loss_in_motor_model_W=[P("v(ecu1)"), P("v(ecu2)")],
               p_shaft_incl_friction_W=[float(np.mean(np.array(qload[k]) * np.array(wl[k]))) for k in range(2)],
               id_mean_A=[float(np.mean([x[k] for x in idl])) for k in range(2)], iq_mean_A=[float(np.mean([x[k] for x in iql])) for k in range(2)])
    res["bms_and_harness_W"] = res["p_pack_terminal_W"] - sum(res["p_esc_in_W"])
    res["esc_loss_W_in_minus_motor_terminals"] = [a - b for a, b in zip(res["p_esc_in_W"], res["p_motor_terminals_W"])]
    res["motor_copper_W_terminals_minus_em"] = [a - b for a, b in zip(res["p_motor_terminals_W"], res["p_electromagnetic_W"])]
    res["friction_W_em_minus_shaft"] = [a - b for a, b in zip(res["p_electromagnetic_W"], res["p_shaft_incl_friction_W"])]
    import sizing as Z
    v1, v2 = float(first["v(vb1)"]), float(first["v(vb2)"])
    dB, dA = Z.drive_point(K.OM_B, K.Q_HOVER, v1), Z.drive_point(K.OM_A, K.Q_HOVER, v2)
    res["calc_esc_in_W"] = [dB["p_dc"], dA["p_dc"]]
    res["calc_cu_W"] = [dB["p_cu"], dA["p_cu"]]
    res["calc_inverter_W"] = [dB["p_cond"] + dB["p_sw"], dA["p_cond"] + dA["p_sw"]]
    res["calc_logic_W"] = [dB["p_logic"], dA["p_logic"]]
    res["calc_iron_W"] = [dB["p_fe"], dA["p_fe"]]
    print(json.dumps(res, indent=1, default=float))
    json.dump(res, open(os.path.join(OUT, "s2_loss_audit.json"), "w"), indent=1, default=float)
    return res


if __name__ == "__main__":
    main(float(sys.argv[1]) if len(sys.argv) > 1 else 0.5)
