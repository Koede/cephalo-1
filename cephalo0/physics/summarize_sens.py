"""stage 6: aero sensitivity summary, static trim (aero_tables.py) plus closed-loop take-off and hold (run_sens.py).   python3 summarize_sens.py  -> out/aero_sens.json and a printed table"""
import os, json, glob
PHYS = os.path.dirname(os.path.abspath(__file__))
st = json.load(open(os.path.join(PHYS, "out", "aero_trim_sens.json")))
rows = {}
for name, v in st.items():
    if not isinstance(v, dict) or "rpm_A" not in v: continue
    r = dict(case=name, rpm_A=v["rpm_A"], rpm_B=v["rpm_B"], tau_Nm=v["tau_A"], torque_frac=v["torque_frac_of_3p6"], P_W=v["P_terminal_W"], hover_min=v["hover_min"], thrust_margin=v["thrust_margin_at_limit"])
    f = os.path.join(PHYS, "out", "sens", name, "S4_takeoff_cup.json")
    if os.path.exists(f):
        d = json.load(open(f)); h = d["hover_last8"]
        r.update(closed_loop=dict(lifted=d["lifted"], t_lift_s=d["t_lift_s"], tilt_lift_deg=d["tilt_max_lift_deg"], drift3_m=d["drift_3s_m"], reach_s=d["z_reach_s"], hold8_x_rms=h["x_rms"], hold8_y_rms=h["y_rms"], hold8_tilt_deg=h["tilt_max_deg"], stage_frac=h["steer_frac_max"],
                                  torque_max_Nm=h["torque_max"], rpm_A=h["rpm_A"], rpm_B=h["rpm_B"], z_end=d["z_end"]))
    f2 = os.path.join(PHYS, "out", "sens_cmd", name, "S4_takeoff_cup.json")
    if os.path.exists(f2):
        d = json.load(open(f2)); h = d["hover_last8"]
        r.update(closed_loop_cmd=dict(lifted=d["lifted"], t_lift_s=d["t_lift_s"], tilt_lift_deg=d["tilt_max_lift_deg"], drift3_m=d["drift_3s_m"], reach_s=d["z_reach_s"], hold8_x_rms=h["x_rms"], hold8_y_rms=h["y_rms"], hold8_tilt_deg=h["tilt_max_deg"], stage_frac=h["steer_frac_max"], torque_max_Nm=h["torque_max"], rpm_A=h["rpm_A"], rpm_B=h["rpm_B"], z_end=d["z_end"]))
    rows[name] = r
json.dump(rows, open(os.path.join(PHYS, "out", "aero_sens.json"), "w"), indent=1)
print(f"{'case':20s} static: rpmA rpmB tau frac | closed loop: lift  tilt  drift  reach  hold8 rms   tilt  stage  torque  rpmA(mean) rpmB")
for k, r in rows.items():
    c = r.get("closed_loop")
    s = f"{k:20s} {r['rpm_A']:5.0f} {r['rpm_B']:5.0f} {r['tau_Nm']:.2f} {100 * r['torque_frac']:4.0f} % | "
    if c: s += f"{str(c['lifted'])[:1]} {c['t_lift_s'] or 0:4.1f}  {c['tilt_lift_deg']:5.1f} {c['drift3_m'] or 0:5.2f} {c['reach_s'] or 0:6.1f}  {c['hold8_x_rms']:.2f}/{c['hold8_y_rms']:.2f} {c['hold8_tilt_deg']:5.1f} {100 * c['stage_frac']:4.0f} % {c['torque_max_Nm']:.2f}  {c['rpm_A']:5.0f} {c['rpm_B']:5.0f}"
    print(s)
