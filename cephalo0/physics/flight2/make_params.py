"""flight_params.json v2: loop rates, the rotor speed / torque / current envelope at the real mass, bus current by phase, sensor requirements, steering actuator rates, simulation envelope.
python3 make_params.py   (reads identified.json, ../out/*.json and the traces; run after the scenarios)"""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); PHYS = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(PHYS, "out"); TR = os.path.join(PHYS, "traces")
sys.path.insert(0, HERE); sys.path.insert(0, PHYS)
import controller as C
RPM = 30.0 / math.pi
def J(n):
    p = os.path.join(OUT, n)
    return json.load(open(p)) if os.path.exists(p) else None
def T(n):
    p = os.path.join(TR, n + ".npz")
    return np.load(p) if os.path.exists(p) else None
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
               phase(d, (t >= t200) & (t < thov - 3.5), "200 rpm, cord payout, bolts in"), phase(d, (t >= thov - 3.5) & (t < thov + 3.0), "spool 200 rpm to hover speed"), phase(d, (t >= thov + 1.0) & (t < thov + 3.0), "hover speed on the stand (1625 / 1878 rpm)"), phase(d, t >= thov + 5.0, "maximum speed on the stand at the 3.6 N m torque limit (A 1873 / B 2060 rpm)")]
d = T("takeoff_cup")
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
d = T("takeoff_cup")
if d is not None:
    m = d["mode"] == 2; t = d["t"][m]
    for ax in ("steerx", "steery"):
        y = d[ax][m]; dy = np.abs(np.gradient(y, t))
        st[ax] = dict(rms_deg=float(np.sqrt(np.mean(y ** 2))), peak_deg=float(np.max(np.abs(y))), slew_peak_deg_s=float(np.percentile(dy, 99.9)), slew_rms_deg_s=float(np.sqrt(np.mean(dy ** 2))))
hov = s3.get("hover", {}); mx = s3.get("max", {})
tk = J("S4_takeoff_cup.json") or {}
P = dict(
    version=2, controller="flight2/controller.py", provenance_note="[sim] = measured in the MuJoCo plant of physics/; constants of the plant [CAD]/[datasheet]/[assumed] as in physics/cephalo0-physics.md section 2",
    mass_kg=ident["mass_kg"], inertia=dict(I_transverse_kgm2=ident["I_t_kgm2"], I_body_yaw_kgm2=ident["I_body_yaw"], I_rotor_A_mast_kgm2=ident["I_A_mast"], I_rotor_B_mast_kgm2=ident["I_B_mast"], provenance="[CAD] masses and inertias of the assembled model + 0.25 kg margin lumped at the CG"),
    loop_rates_Hz=dict(controller_tick=500, imu_gyro_accel_sample_to_controller=500, imu_internal=2000, optical_flow=50, range_tof=30, baro=50, esc_cmd_frame=500, esc_telemetry=500, stage_servo_goal_update=500, stage_servo_internal_position_loop=1000, esc_watchdog_ms=20,
                       note="[assumed] from flight/params.py; the plant runs at these rates and the S4 results use them.  Controller at 250 Hz or lower was NOT tested."),
    rotor_envelope=dict(
        hover_rpm=dict(A=ident["hover_rpm"][0], B=ident["hover_rpm"][1], provenance="[sim] identified.json, plan polar, 18 deg incidence, 5.26 kg, free air (body2 mass loop: 1658 / 1900 rpm)"),
        hover_speed_on_stand=dict(rpm_A=hov.get("rpm_A"), rpm_B=hov.get("rpm_B"), torque_A_Nm=hov.get("tau_A"), torque_B_Nm=hov.get("tau_B"), iq_A=hov.get("iq_A"), iq_B=hov.get("iq_B"), bus_A_A=hov.get("ibus_A"), bus_B_A=hov.get("ibus_B"), winding_C=[hov.get("Tw_A"), hov.get("Tw_B")], provenance="[sim] S3 spool_hover, 1 s mean, stand welded"),
        limit_case_3p6_Nm=dict(rpm_A=mx.get("rpm_A"), rpm_B=mx.get("rpm_B"), torque_A_Nm=mx.get("tau_A"), torque_B_Nm=mx.get("tau_B"), reached_2060_rpm=mx.get("reached_2060"), provenance="[sim] S3, command 2060 rpm both rotors with the ESC torque limit 3.6 N m; rotor A saturates first"),
        flight_hover_last_8s=tk.get("hover_last8"), esc_limits=dict(torque_limit_cmd_Nm=3.6, torque_peak_Nm=3.9, current_limit_A=50.0, Kt=0.0788, Ke=0.0525, R_ohm=0.0425, provenance="[assumed] RO80-class motor and ESC of flight/params.py"),
        margin_note="rotor A at hover 2.7 to 2.9 N m = 75 to 80 % of the 3.6 N m limit; its speed margin above hover is 15 % (1873 rpm).  Rotor B has more margin."),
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
        not_swept="noise and delay were run at the nominal values only.  A sweep (noise x2, delay x1.5) was not done: unproven."),
    steering_actuator=dict(servo="STS3215 x2 (stage X and Y)", stall_Nm=2.94, no_load_deg_s=270.0, slide=dict(arm_m=0.040, slide_mm_per_deg_near_zero=0.698, stroke_mm=30.7, cg_per_mm_slide=[C.KCG_X, C.KCG_Y]), cg_limit_m=C.CG_MAX, cg_authority_Nm=C.CG_MAX * C.M_TOTAL * C.G, in_hover=st, provenance="[datasheet] [CAD] [sim]"),
    simulation_envelope=dict(
        hold=(J("S4_hold.json") or {}).get("stats"), tap=(J("S4_impulse.json") or {}).get("stats"), yaw_step=(J("S4_yaw.json") or {}).get("stats"), draught=J("S4_draught.json"), draught_edge=J("S4_draught_hi.json"), cg_error=J("S4_cg.json"), cg_error_edge=J("S4_cg_hi.json"), cg_gain_sweep=J("S4_cg_gain_sweep.json"), incidence_0=J("S4_incid0.json"),
        landing_flat=J("S5_landing_bare.json"), landing_flat_slick=J("S5_landing_bare_slick.json"), landing_cup=J("S5_landing_cup.json"), landing_bowl_offset=J("S5_landing_bowl.json"), landing_bowl_centred=J("S5_landing_bowl_centred.json"), takeoff_bare=J("S5_takeoff_bare_mu0.6.json"), takeoff_cup=J("S4_takeoff_cup.json"),
        esc_loss=J("S7_f3.json"), bms_cut=J("S7_f4.json"),
        note="every number [sim].  The envelope is whatever the S4 cases showed; the failure edge was found for the CG error (3 to 4 mm: position lost) but not for the draught (2.0 m/s still flying, 69 % stage); no sweep of noise, delay, mass or incidence. Position hold with a CG error of 1 to 2 mm wanders by 0.9 to 2 m (see cg_gain_sweep)"))
json.dump(P, open(os.path.join(HERE, "flight_params.json"), "w"), indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
print("wrote flight_params.json", len(json.dumps(P, default=str)), "bytes;", len(phases), "phases")
for p in phases: print(f"  {p['phase'][:60]:60s} bus mean {p['bus_total_A_mean']:.1f} A peak {p['bus_total_A_peak']:.1f} A")
