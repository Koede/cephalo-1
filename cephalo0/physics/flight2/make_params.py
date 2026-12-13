"""flight_params.json v3 (stage 6, rev 6 arms): loop rates, the rotor speed / torque / current envelope at the real mass, bus current by phase, sensor requirements, steering actuator rates, simulation envelope.
python3 make_params.py [SET]   (SET = the controller set in ../out/ctl and ../traces/ctl that carries the chosen controller, default cmdnom; reads identified.json, ../out/*.json and the traces; run after the scenarios)"""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); PHYS = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(PHYS, "out"); TR = os.path.join(PHYS, "traces")
sys.path.insert(0, HERE); sys.path.insert(0, PHYS)
import controller as C
RPM = 30.0 / math.pi
SET = sys.argv[1] if len(sys.argv) > 1 else "cmdnom"
def J(n, sub=None):
    p = os.path.join(OUT, n) if sub is None else os.path.join(OUT, *sub.split("/"), n)
    return json.load(open(p)) if os.path.exists(p) else None
def JS(n): return J(n, "ctl/" + SET)                           # a result of the chosen controller set
def T(n, sub=None):
    p = os.path.join(TR, n + ".npz") if sub is None else os.path.join(TR, *sub.split("/"), n + ".npz")
    return np.load(p) if os.path.exists(p) else None
def TS(n): return T(n, "ctl/" + SET)
ident = json.load(open(os.path.join(HERE, "identified.json")))
s3 = J("S3_deploy.json") or {}
EFF = 0.90                                    # 12 V and 6 V buck converters [assumed]
def rail_bus(d, m):
    return d["pack_I"][m] + (12.0 * d["servo12_I"][m] + 6.0 * d["servo6_I"][m]) / (EFF * 29.6)
def phase(d, m, name):
    if d is None or not m.any(): return None
    b = rail_bus(d, m)
    return dict(phase=name, duration_s=float(d["t"][m][-1] - d["t"][m][0]), esc_pack_A_mean=float(d["pack_I"][m].mean()), esc_pack_A_peak=float(d["pack_I"][m].max()), servo12_A_mean=float(d["servo12_I"][m].mean()), servo12_A_peak=float(d["servo12_I"][m].max()),
                servo6_A_mean=float(d["servo6_I"][m].mean()), bus_total_A_mean=float(b.mean()), bus_total_A_peak=float(b.max()))
phases = []
d = T("S3_deploy")
if d is not None:
    w = np.maximum(np.abs(d["wA"]), np.abs(d["wB"])) * RPM; t = d["t"]
    t200 = t[np.argmax(w > 150.0)]; thov = t[np.argmax(w > 1500.0)]
    phases += [phase(d, t < t200 - 1.5, "stowed to deployed swing (A arms, selectors, B bolts), rotors stopped"),
               phase(d, (t >= t200) & (t < thov - 3.5), "200 rpm, cord payout, bolts in"), phase(d, (t >= thov - 3.5) & (t < thov + 3.0), "spool 200 rpm to hover speed"), phase(d, (t >= thov + 1.0) & (t < thov + 3.0), f"hover speed on the stand ({ident['hover_rpm'][0]:.0f} / {ident['hover_rpm'][1]:.0f} rpm)"), phase(d, t >= thov + 5.0, f"maximum speed on the stand at the 3.6 N m torque limit (A {np.abs(d['wA'])[t >= thov + 5.0].max() * RPM:.0f} / B {np.abs(d['wB'])[t >= thov + 5.0].max() * RPM:.0f} rpm)")]
d = TS("takeoff_cup")
if d is not None:
    md = d["mode"]; t = d["t"]
    phases += [phase(d, (md == 0) & (t > t[0] + 1.5), "spool on the floor (mode 0)"), phase(d, md == 1, "lift (mode 1)"), phase(d, (md == 2) & (t < t[-1] - 10.0), "climb to 1 m"), phase(d, (md == 2) & (t >= t[-1] - 10.0), "hover at 1 m")]
d = T("S6_return")
if d is not None:
    w = np.maximum(np.abs(d["wA"]), np.abs(d["wB"])) * RPM; t = d["t"]
    phases += [phase(d, w > 100.0, "return: spin down with ESC brake (regen: pack_I is negative)"), phase(d, w <= 100.0, "return: park, bolts, cord reel-in, arms back")]
phases = [p for p in phases if p]
# steering use in hover
st = {}
d = TS("takeoff_cup")
if d is not None:
    m = d["mode"] == 2; t = d["t"][m]
    for ax in ("steerx", "steery"):
        y = d[ax][m]; dy = np.abs(np.gradient(y, t))
        st[ax] = dict(rms_deg=float(np.sqrt(np.mean(y ** 2))), peak_deg=float(np.max(np.abs(y))), slew_peak_deg_s=float(np.percentile(dy, 99.9)), slew_rms_deg_s=float(np.sqrt(np.mean(dy ** 2))))
hov = s3.get("hover", {}); mx = s3.get("max", {})
tk = JS("S4_takeoff_cup.json") or {}
CONST = dict(GAINS=dict(C.GAINS), KGYRO=C.KGYRO, KGYRO_CMD=C.KGYRO_CMD, HZ0=C.HZ0, I_A_MAST=C.I_A_MAST, I_B_MAST=C.I_B_MAST, TRIM_RATE=C.TRIM_RATE, TRIM_MAX=C.TRIM_MAX, OM_A0=C.OM_A0, OM_B0=C.OM_B0, OM_MAX=C.OM_MAX, MIX=[list(r) for r in C.MIX], M_TOTAL=C.M_TOTAL, CG_MAX=C.CG_MAX,
             provenance="[sim] read from flight2/controller.py at the time this file was made; the tuning items are the integral gains GAINS kith, kiv, int_th_max (not settled, see gain_candidates)")
_tal = J("ctl_tally.json") or {}
GAINCAND = {"note": "integral gain candidates run through the whole campaign with the delivered cross-feed (KGYRO_CMD 1), one seed each (cephalo0-physics.md A5.1). The delivered controller keeps 0.5 / 0.2; the written tally prefers 0.35 / 0.14. Not settled: tune in the tethered hover.",
            "0.25 / 0.1, clamp 0.06 (set refcmd)": dict(kith=0.25, kiv=0.1, int_th_max=0.06, checks_passed=_tal.get("refcmd", {}).get("n_pass"), of=_tal.get("refcmd", {}).get("n")),
            "0.35 / 0.14, clamp 0.23 (set midcmd)": dict(kith=0.35, kiv=0.14, int_th_max=0.23, checks_passed=_tal.get("midcmd", {}).get("n_pass"), of=_tal.get("midcmd", {}).get("n")),
            "0.5 / 0.2, clamp 0.23 (set cmdnom, delivered)": dict(kith=0.5, kiv=0.2, int_th_max=0.23, checks_passed=_tal.get("cmdnom", {}).get("n_pass"), of=_tal.get("cmdnom", {}).get("n"))}
P = dict(
    version=3, controller_set=SET, controller="flight2/controller.py", controller_constants=CONST, gain_candidates=GAINCAND, provenance_note="[sim] = measured in the MuJoCo plant of physics/; constants of the plant [CAD]/[datasheet]/[assumed] as in physics/cephalo0-physics.md section 2",
    mass_kg=ident["mass_kg"], inertia=dict(I_transverse_kgm2=ident["I_t_kgm2"], I_body_yaw_kgm2=ident["I_body_yaw"], I_rotor_A_mast_kgm2=ident["I_A_mast"], I_rotor_B_mast_kgm2=ident["I_B_mast"], provenance="[CAD] masses and inertias of the assembled model + 0.25 kg margin lumped at the CG"),
    loop_rates_Hz=dict(controller_tick=500, imu_gyro_accel_sample_to_controller=500, imu_internal=2000, optical_flow=50, range_tof=30, baro=50, esc_cmd_frame=500, esc_telemetry=500, stage_servo_goal_update=500, stage_servo_internal_position_loop=1000, esc_watchdog_ms=20,
                       note="[assumed] from flight/params.py; the plant runs at these rates and the S4 results use them.  Controller at 250 Hz or lower was NOT tested."),
    rotor_envelope=dict(
        hover_rpm=dict(A=ident["hover_rpm"][0], B=ident["hover_rpm"][1], provenance="[sim] identified.json, plan polar, CAD blade frames (16.0 deg incidence, rev 6), 5.26 kg, free air.  Stage 5 (18 deg assumed): 1625 / 1878 rpm; body2 mass loop 1658 / 1900 rpm"),
        hover_speed_on_stand=dict(rpm_A=hov.get("rpm_A"), rpm_B=hov.get("rpm_B"), torque_A_Nm=hov.get("tau_A"), torque_B_Nm=hov.get("tau_B"), iq_A=hov.get("iq_A"), iq_B=hov.get("iq_B"), bus_A_A=hov.get("ibus_A"), bus_B_A=hov.get("ibus_B"), winding_C=[hov.get("Tw_A"), hov.get("Tw_B")], provenance="[sim] S3 spool_hover, 1 s mean, stand welded"),
        limit_case_3p6_Nm=dict(rpm_A=mx.get("rpm_A"), rpm_B=mx.get("rpm_B"), torque_A_Nm=mx.get("tau_A"), torque_B_Nm=mx.get("tau_B"), reached_2060_rpm=mx.get("reached_2060"), provenance="[sim] S3, command 2060 rpm both rotors with the ESC torque limit 3.6 N m; rotor A saturates first"),
        flight_hover_last_8s=tk.get("hover_last8"), esc_limits=dict(torque_limit_cmd_Nm=3.6, torque_peak_Nm=3.9, current_limit_A=50.0, Kt=0.0788, Ke=0.0525, R_ohm=0.0425, provenance="[assumed] RO80-class motor and ESC of flight/params.py"),
        margin_note="rev 6: both rotors at hover 2.74 N m = 76 % of the 3.6 N m limit in free air (2.9 N m on the stand with ground effect); speed margin to the limit 14.6 % (A 1998 rpm, B 2343 rpm), thrust margin 31 %.  +0.25 kg of payload: 80 %.  Worst-case aero combination: 103 %, no hover.  See torque_headroom.json"),
    bus_current_by_phase=phases,
    bus_note="ESC pack current from the plant ESC model plus the 12 V and 6 V servo rails through 90 % converters [assumed] referred to the 29.6 V pack.  Peak servo currents are the stall currents of the servos driving the arm and the stage.",
    sensor_requirements=dict(
        imu=dict(rate_Hz=2000, gyro_noise_rad_s=0.004, gyro_bias_rad_s=[0.006, -0.008, 0.004], gyro_bias_walk="2e-6 rad/s per sample", accel_noise_m_s2=0.15, accel_bias_m_s2=0.03, rotor_vibration="0.25 m/s2 at the rotor frequencies, 0.002 rad/s per m/s2 in the gyro", provenance="[assumed] ICM-42688 class, as flight/sim.py"),
        calibration="1 s at rest in ball mode, rotors stopped, before the deployment (controller.calibrate).  The yaw rate bias must be known to 5e-4 rad/s or better (the 1 s mean gives 1.8e-4 rad/s from the plant noise): the heading drifts at the residual bias and there is no compass.",
        optical_flow=dict(rate_Hz=50, delay_s=0.04, scale_error="3 % [assumed]", valid_above_belly_m=0.10, note="the position loop integrates this: the S4 hold position error is 0.043 / 0.019 m rms over 12 s (controller estimate against truth); the estimate was not checked over longer times, and the flow scale error is not swept"),
        range=dict(rate_Hz=30, delay_s=0.03, noise_m="see plant.py", valid=True, note="belly height, tilt corrected"),
        esc_telemetry=dict(rate_Hz=500, fields="angle_raw 14 bit, speed, iq, vbus, ibus, temperature, fault bits", note="speed loop and the park sequence use angle_raw; the 14 bit encoder gives 0.022 deg per count"),
        lock_sense="bolt-in-jaw switch per bolt, read every tick before spool and before every speed step (S7 F2)",
        servo_status="position, load, current, temperature of every servo, read at 50 Hz or more during the deployment (S7 F1: a dead winch shows as a supply current below 0.05 A with the goal more than 5 deg away)",
        sweeps_stage6="gyro and accel noise x2, flow delay x2 (80 ms), range dropout (10 % of samples plus 0.3 s every 2 s) and all three together were run for hold and tap: see simulation_envelope.sensor_sweeps.  Not swept: flow scale error, flow dropout, IMU bias."),
    steering_actuator=dict(servo="STS3215 x2 (stage X and Y)", stall_Nm=2.94, no_load_deg_s=270.0, slide=dict(arm_m=0.040, slide_mm_per_deg_near_zero=0.698, stroke_mm=30.7, cg_per_mm_slide=[C.KCG_X, C.KCG_Y]), cg_limit_m=C.CG_MAX, cg_authority_Nm=C.CG_MAX * C.M_TOTAL * C.G, in_hover=st, provenance="[datasheet] [CAD] [sim]"),
    simulation_envelope=dict(
        hold=(JS("S4_hold.json") or {}).get("stats"), tap=(JS("S4_impulse.json") or {}).get("stats"), yaw_step=(JS("S4_yaw.json") or {}).get("stats"), draught_1ms=JS("S4_draught_1.json"), draught_edge=JS("S4_draught_hi.json"), cg_error_1_2mm=JS("S4_cg.json"), cg_error_3mm=JS("S4_cg_3.json"),
        landing_flat=JS("S5_landing_bare.json"), landing_cup_flat=J("S4_seeds_land_cup.json", "ctl/final_seeds"), seeds_takeoff_cup=J("S4_seeds_takeoff.json", "ctl/final_seeds"), seeds_landing_flat=J("S4_seeds_land_bare.json", "ctl/final_seeds"), takeoff_cup=JS("S4_takeoff_cup.json"),
        esc_loss_1s=J("S7_f3_seeds.json", "ctl/final_s7"), bms_cut=J("S7_f4_seeds.json", "ctl/final_s7"), esc_loss_policies=J("S7_policies.json", "ctl/final_pol"), esc_loss_policies_z0p5=J("S7_policies_z0.5.json", "ctl/final_pol"),
        integral_gain_study=J("ctl_tally.json"), ctl_summary=J("ctl_summary.json"), second_flight_trim=J("S4_cg.json", "ctl/trim2"), cg_trim_estimator=J("S4_cg.json", "ctl/trim"),
        aero_sensitivity=J("aero_sens.json"), thrust_table=J("thrust_table.json"), torque_headroom=J("torque_headroom.json"),
        sensor_sweeps={n: {c: J(c + ".json", "ctl/" + n) for c in ("S4_hold", "S4_impulse")} for n in ("sw_imu2", "sw_flow2", "sw_rdrop", "sw_all")},
        note="every number [sim], rev 6 plant, controller v3.  CG error: 1 and 2 mm hold with a wander of 0.7 to 1.4 m, 3 mm is lost (tilt 35 deg) unless the trim is preloaded.  Noise, delay and dropout sweeps and the aero sensitivity are in the keys above (stage 6 runs)."))
json.dump(P, open(os.path.join(HERE, "flight_params.json"), "w"), indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
print("wrote flight_params.json", len(json.dumps(P, default=str)), "bytes;", len(phases), "phases")
for p in phases: print(f"  {p['phase'][:60]:60s} bus mean {p['bus_total_A_mean']:.1f} A peak {p['bus_total_A_peak']:.1f} A")
