"""Build flight_params.json, the interface file of the flight study.  python3 make_params.py   (about 1 minute; run after sim.py)
Reads mass_loop.json, design_gains.json, stability.json, steering.json, sim_*.npz, sim_results_*.json and controller.py.
Every number is tagged in the 'provenance' maps: calc = this study's blade-element model (aero.py, rigid.py), sim = closed-loop sim.py,
assumed = chosen here, repo = read from a repo file, recall = unverified memory."""
import os, sys, json, glob, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import aero, params as PR, controller as C, rigid
from mass_loop import trim_at, loop

V_BUS_LOADED = 21.0                      # 6S under load [assumed]
ETA = PR.DRIVE_ETA

def load(name):
    p = os.path.join(HERE, name)
    return json.load(open(p)) if os.path.exists(p) else None

ml = load("mass_loop.json"); dg = load("design_gains.json"); st = load("stability.json"); sj = load("steering.json")
plan = ml["plan_polar"]
V = rigid.Vehicle()
tot = ml["totals_final"]

# ---- envelope versus mass (planning polar = the design basis; BEMT-only polar = optimistic bound)
env = []
for m in (3.8, 4.0, 4.25, 4.5, 4.75, 5.0):
    e = trim_at(m, plan, tip_scale=aero.HINGE_SCALE)
    b = trim_at(m, aero.POLAR_STUDY, tip_scale=aero.HINGE_SCALE)
    env.append(dict(mass_kg=m,
                    rotor_A=dict(rpm=round(e["rpmA"]), rad_s=round(e["rpmA"] * math.pi / 30, 2), torque_Nm=round(e["Q"], 3), tip_speed_m_s=round(e["tipA"], 1), thrust_N=round(e["TA"], 2)),
                    rotor_B=dict(rpm=round(e["rpmB"]), rad_s=round(e["rpmB"] * math.pi / 30, 2), torque_Nm=round(e["Q"], 3), tip_speed_m_s=round(e["tipB"], 1), thrust_N=round(e["TB"], 2)),
                    shaft_power_W=round(e["P_shaft"], 1), electrical_power_W=round(e["P_shaft"] / ETA, 1), bus_current_A=round(e["P_shaft"] / ETA / V_BUS_LOADED, 1),
                    bemt_only=dict(rpm_A=round(b["rpmA"]), rpm_B=round(b["rpmB"]), torque_each_Nm=round(b["Q"], 3), shaft_power_W=round(b["P_shaft"], 1), bus_current_A=round(b["P_shaft"] / ETA / V_BUS_LOADED, 1))))

# ---- load cases at the design mass: the same rotors at other collective scales (fixed geometry: T and Q go as speed^2, power as speed^3)
m0 = tot["m"]
def at_scale(sc):
    e0 = trim_at(m0, plan, tip_scale=aero.HINGE_SCALE)
    return dict(sc=sc, rpm_A=e0["rpmA"] * sc, rpm_B=e0["rpmB"] * sc, torque_each_Nm=e0["Q"] * sc ** 2, shaft_W=e0["P_shaft"] * sc ** 3)
hov = at_scale(1.0)
phases = {}
def add_phase(name, sc, note):
    p = at_scale(sc); P_el = p["shaft_W"] / ETA
    phases[name] = dict(speed_scale=round(sc, 3), rpm_A=round(p["rpm_A"]), rpm_B=round(p["rpm_B"]), torque_each_Nm=round(p["torque_each_Nm"], 2), shaft_power_W=round(p["shaft_W"]),
                        electrical_power_W=round(P_el), bus_current_A=round(P_el / V_BUS_LOADED, 1), note=note)
add_phase("hover", 1.0, "steady, planning polar [calc]")
add_phase("max_climb_accel_3_m_s2", math.sqrt(1 + C.GAINS["az_max"] / C.G), "controller limit az_max: thrust 1.31 W [calc]; peak lasts 1 to 2 s")
add_phase("max_descent_accel_-3_m_s2", math.sqrt(1 - C.GAINS["az_max"] / C.G), "thrust 0.69 W [calc]")
add_phase("take_off_lift_stage", 0.93, "collective from 0.88 to 0.97 at 0.02 per s, ground effect helps [sim]")
add_phase("landing_final_descent", 0.90, "thrust about 0.8 W near the floor [sim]")
# peaks from the sim logs
def sim_power(name):
    p = os.path.join(HERE, f"sim_{name}.npz")
    if not os.path.exists(p): return None
    d = np.load(p); c = list(d["cols"]); a = d["data"]
    ix = {n: i for i, n in enumerate(c)}
    t = a[:, ix["t"]]; P = a[:, ix["tauA"]] * a[:, ix["OmA"]] + a[:, ix["tauB"]] * a[:, ix["OmB"]]
    return t, P, a[:, ix["tauA"]], a[:, ix["tauB"]], a[:, ix["OmA"]], a[:, ix["OmB"]]
sp = sim_power("takeoff_cup25_mu0.05")
if sp:
    t, P, tA, tB, oA, oB = sp
    sp_ = t < 10.0                                   # spool and lift stages (lift-off at 9.5 s)
    w_ = int(0.1 / (t[1] - t[0]))                    # 0.1 s moving average: the raw ESC torque carries speed-noise ripple of about 0.4 N m rms
    ma = lambda x: np.convolve(x, np.ones(w_) / w_, mode="same")
    Pm_s = ma(P)[sp_]; k = int(np.argmax(Pm_s)); Pm = float(Pm_s[k])
    phases["spool_up_peak"] = dict(shaft_power_W=round(Pm), electrical_power_W=round(Pm / ETA), bus_current_A=round(Pm / ETA / V_BUS_LOADED, 1), peak_torque_A_Nm=round(float(ma(tA)[sp_].max()), 2), peak_torque_B_Nm=round(float(ma(tB)[sp_].max()), 2),
                                   time_s=round(float(t[sp_][k]), 1), note="0.1 s average over the spool and lift stages; the torque limit 3.6 N m is binding at the end of the spool [sim]; includes the energy that goes into rotor spin")
    fl_ = t > 14.0
    phases["flight_torque_ripple"] = dict(torque_rms_ripple_Nm=round(float(np.std(tA[fl_])), 2), torque_raw_peak_Nm=round(float(max(tA[fl_].max(), tB[fl_].max())), 2), note="ESC speed-loop ripple from 0.3 % speed noise through a 10 ms filter, kp 2.5 N m per rad/s [sim, assumed]; a real ESC filters harder")
    phases["spool_up_energy"] = dict(rotor_kinetic_energy_J=round(0.5 * V.I_A * V.OmA0 ** 2 + 0.5 * V.I_B * V.OmB0 ** 2), note="1/2 I Om^2 summed over A and B at hover speed [calc]")
sc_ = sim_power("climb")
if sc_:
    t, P, tA, tB, oA, oB = sc_
    w_ = int(0.1 / (t[1] - t[0])); Ps = np.convolve(P, np.ones(w_) / w_, mode="same")
    phases["climb_0.25_m_s_sim_peak"] = dict(shaft_power_W=round(float(Ps.max())), bus_current_A=round(float(Ps.max()) / ETA / V_BUS_LOADED, 1), note="0.8 to 1.8 m ramp at 0.25 m/s, 0.1 s average [sim]")
ld = sim_power("landing_bare_floor_mu0.6")
if ld:
    t, P, tA, tB, oA, oB = ld
    phases["landing_brake"] = dict(peak_braking_torque_Nm=round(float(-min(tA.min(), tB.min())), 2), rotor_energy_to_dissipate_J=round(0.5 * V.I_A * (oA[0]) ** 2 + 0.5 * V.I_B * (oB[0]) ** 2),
                                   note="dissipative phase-short braking, no current back into the pack [assumed]; the aerodynamic drag does most of the work")
phases["idle_avionics"] = dict(electrical_power_W=8, bus_current_A=0.4, note="compute, IMU, flow, ToF, servos holding [assumed]")

# ---- sim envelope (read what sim.py wrote)
simres = {}
for f in glob.glob(os.path.join(HERE, "sim_results_*.json")):
    simres.update(json.load(open(f)))
def brief(s):
    if not isinstance(s, dict): return s
    if "x" in s and "theta" in s:
        return dict(xy_rms_m=[round(s["x"]["rms"], 3), round(s["y"]["rms"], 3)], tilt_max_deg=round(math.degrees(max(s["theta"]["max"], s["phi"]["max"])), 2),
                    slide_max_mm=[round(s["dx"]["max"] * 1e3, 1), round(s["dy"]["max"] * 1e3, 1)], slide_mean_mm=[round(s["dx"]["mean"] * 1e3, 1), round(s["dy"]["mean"] * 1e3, 1)], lost=s.get("lost"))
    return s
sim_env = {k: brief(v) for k, v in simres.items()}

# ---- mass and power summary
design = ml["cases"]["design"]; d80 = ml["cases"]["design_80Wh"]
bemt = loop(aero.POLAR_STUDY, "BEMT-only with the design additions", tip_scale=aero.HINGE_SCALE, steer_g=150, extra=[("ballast on rotor B (h = 0)", 25, 0.0, 0.32 ** 2, "B")], verbose=False)

out = dict(
    meta=dict(file="flight_params.json", purpose="Interface file of the Cephalo-0 propeller-mode flight study. Read by the electronics, motor, battery and firmware work.",
              tags="calc = flight/aero.py + rigid.py blade-element and rigid-body model; sim = flight/sim.py closed loop; repo = existing repo file; assumed = chosen here; recall = unverified memory",
              fidelity="Quasi-steady blade element with annular momentum and a coaxial wake contraction (kappa 0.7), rigid blades, no flapping, no dynamic stall. Planning polar (profile drag cd0 0.114) calibrated to the study's 630 W shaft power at 3.82 kg. Expect power within about +-20 % and rotor damping within a factor of 2 until a rotor stand test."),
    vehicle=dict(closed_loop_mass_kg=round(tot["m"], 3), z_cg_from_ball_centre_m=round(tot["z_cg"], 4), I_rotor_A_kg_m2=round(tot["I_A"], 5), I_rotor_B_kg_m2=round(tot["I_B"], 5),
                 I_transverse_kg_m2=round(tot["I_t"], 5), I_z_total_kg_m2=round(tot["I_z"], 5), I_body_z_kg_m2=round(tot["I_body_z"], 5), ballast_on_rotor_B_g=25.0, net_spin_momentum_Nms=round(V.h0, 5),
                 rotor_A_plane_m=PR.Z_A, rotor_B_plane_m=PR.Z_B, rotor_A_tip_radius_m=round(V.P.A.R, 4), rotor_B_tip_radius_m=round(V.P.B.R, 4), provenance="calc from the repo mass list (params.py) and CAD radii; ballast sized so I_A OmA = I_B OmB"),
    mass_loop=dict(cases={k: dict(mass_kg=round(v["m"], 3), rpm_A=round(v["rpmA"]), rpm_B=round(v["rpmB"]), torque_each_Nm=round(v["Q"], 3), shaft_W=round(v["P_shaft"]), electrical_W=round(v["P_el"]), bus_A=round(v["I_bus"], 1),
                                       motor_g_each=round(v["motor_g_each"]), hover_min=round(v["hover_min"], 2)) for k, v in ml["cases"].items()},
                   closed_loop_mass_kg=round(design["m"], 3), hover_time_min_60Wh=round(design["hover_min"], 2), hover_time_min_80Wh_pack=round(d80["hover_min"], 2), mass_80Wh_pack_kg=round(d80["m"], 3),
                   hover_time_min_60Wh_bemt_only_polar=round(bemt["hover_min"], 2), mass_bemt_only_kg=round(bemt["m"], 3), study_mass_kg=3.82, study_drive_g_both=173,
                   motor_g_each_required=round(design["motor_g_each"]), note="motors sized from the hover torque at a 180 s rating of 8.6 N m per kg and 80 % duty, ESC 35 g, coupling 30 g each, margin 1.08. Anchor 8.6 N m/kg is from search-result text of a vendor listing (page not opened) [recall]."),
    envelope_vs_mass=env,
    motor_requirements=dict(per_motor=dict(continuous_180s_torque_Nm=round(design["Q"] / PR.HOVER_DUTY, 2), peak_torque_Nm=3.6, peak_duration_s=10, max_speed_rad_s=C.OM_MAX, max_speed_rpm=round(C.OM_MAX * 30 / math.pi),
                                           hover_speed_rpm=[round(design["rpmA"]), round(design["rpmB"])], direct_drive=True, mass_g=round(design["motor_g_each"]), esc_continuous_A=40, esc_peak_A_per_motor=round(phases["max_climb_accel_3_m_s2"]["bus_current_A"] / 2 * 1.1),
                                           kv_6S=120, kv_8S=90, note="KV from no-load speed >= 1.1 x max speed at 21 V (6S) or 28 V (8S) [calc]"),
                            bus=dict(chemistry="LiPo", cells=6, nominal_V=22.2, loaded_V=V_BUS_LOADED, hover_current_A=phases["hover"]["bus_current_A"], hover_C_rate_on_60Wh=round(phases["hover"]["bus_current_A"] / (60 / 22.2), 1),
                                     peak_current_A=phases["max_climb_accel_3_m_s2"]["bus_current_A"], note="the pack must be a high-drain type; no cell is chosen [assumed]")),
    bus_current_by_phase=phases,
    loop_rates=dict(control_Hz=500, gyro_sample_Hz=1000, gyro_to_controller_Hz=500, flow_Hz=50, range_Hz=30, accel_Hz=500, esc_speed_loop_Hz=2000, esc_telemetry_Hz=500, slide_command_Hz=100,
                    slide_command_target_Hz=500, host_set_point_Hz=10, provenance="assumed; the sim runs the controller at 500 Hz with these sensor rates"),
    sensors=[dict(name="gyro (3 axis, on the fixed body)", range_dps=2000, noise_rad_s_rms=0.004, noise_note="at 500 Hz bandwidth, white [assumed]", bias_rad_s=[0.006, -0.008, 0.004], bias_note="turn-on bias used in the sim, calibrated in the 1 s floor average [assumed]",
                  delay_ms=1, requirement="sampling >= 1 kHz, low-pass 250 Hz, notch at the 1P and 2P rotor frequencies (26 to 30 Hz and 52 to 60 Hz) if the mount transmits them [calc]"),
             dict(name="accelerometer (on the fixed body)", range_g=8, noise_m_s2_rms=0.15, use="floor tilt calibration and vertical acceleration only; not used for tilt in flight (tilt is unobservable from it in hover)", provenance="assumed"),
             dict(name="optical flow (down-looking)", rate_Hz=50, noise_m_s_rms=0.03, delay_ms=40, scale_error=0.03, valid_range_m=[0.10, 4.0], requirement="velocity in the yaw-aligned body frame, rotation-compensated with the gyro; must look at the floor from the fixed mast axis through the pole hole of the turning cap, or from a fixed window", provenance="assumed"),
             dict(name="time-of-flight range (down-looking)", rate_Hz=30, noise_m_rms=0.004, delay_ms=30, valid_range_m=[0.02, 4.0], requirement="belly height; same placement problem as the flow sensor", provenance="assumed"),
             dict(name="rotor speed telemetry (ESC)", rate_Hz=500, noise_fraction_rms=0.003, requirement="speed of rotor A and B, bus voltage and current", provenance="assumed")],
    steering=dict(choice="moving mass: pack on a two-axis hanging gimbal or cross slide", mass_g=150, moving_mass_kg=C.M_SLIDE, travel_each_way_m=C.D_MAX, moment_authority_Nm=round(C.M_SLIDE * C.G * C.D_MAX, 3), rate_limit_m_s=0.25, lag_s=0.05,
                  actuators=[dict(name="slide axis x (pitch)", part="Feetech STS3215 class servo [repo servos.py: 2.94 N m stall, 269 deg/s]", arm_m=0.10, angle_each_way_deg=17.5, speed_needed_deg_s=143, holding_torque_Nm=0.13, force_needed_N_peak=1.4, update_Hz=100),
                             dict(name="slide axis y (roll)", part="same", arm_m=0.10, angle_each_way_deg=17.5, speed_needed_deg_s=143, holding_torque_Nm=0.13, force_needed_N_peak=1.4, update_Hz=100)],
                  closed_loop_mass_kg=round(tot["m"], 3), volume_cm3=330, power_W_peak=12, power_W_hold=3, provenance="calc and assumed; the volume is the swept pack envelope inside the upper shell"),
    plant=dict(derivatives=st["derivs"], c_damp_N_m_s_per_rad=dg["c_damp"], kd_1_per_s=dg["kd"], open_loop="unstable slow oscillation about 0.17 Hz, doubling time about 2 s; pitch and roll rate modes time constant 0.19 s", provenance="calc"),
    controller=dict(file="controller.py", spec="controller_spec.md", test_vectors="test_vectors.json", gains={k: (round(v, 5) if isinstance(v, float) else v) for k, v in C.GAINS.items()},
                    constants=dict(OM_A0=C.OM_A0, OM_B0=C.OM_B0, OM_MAX=C.OM_MAX, M_SLIDE=C.M_SLIDE, D_MAX=C.D_MAX, MIX=C.MIX, OBS_L=C.OBS_L, KD=C.KD, NEAR_ENTER=C.NEAR_ENTER, NEAR_EXIT=C.NEAR_EXIT, LAND_CUT_RANGE=C.LAND_CUT_RANGE, LAND_CUT_TIME=C.LAND_CUT_TIME, LAND_TARGET=C.LAND_TARGET,
                                   T_SPOOL=C.T_SPOOL, SC_SPOOL=C.SC_SPOOL, LIFT_RATE=C.LIFT_RATE, CAL_T=C.CAL_T), provenance="sim (tuned in tune_lin.py, verified in sim.py)"),
    sim_envelope=sim_env,
    ground=dict(blade_clearance_rotor_A_mm=48, tilt_that_loses_clearance_deg=7.6, ground_effect_thrust_gain_at_fixed_rpm="+10 % on the floor, +3 % at 0.2 m belly", launch_cup="required for belly take-off in the sim; capture radius 25 mm", provenance="calc from CAD radii; ground effect is a Cheeseman-Bennett form with k_min 0.55 [assumed]"),
)
def clean(o):
    if isinstance(o, dict): return {k: clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)): return [clean(v) for v in o]
    if isinstance(o, float) and not math.isfinite(o): return None
    return o
json.dump(clean(out), open(os.path.join(HERE, "flight_params.json"), "w"), indent=1, default=float, allow_nan=False)
print("wrote flight_params.json:", len(json.dumps(out)), "bytes")
print("closed-loop mass", out["vehicle"]["closed_loop_mass_kg"], "hover min", out["mass_loop"]["hover_time_min_60Wh"], "BEMT-only hover min", out["mass_loop"]["hover_time_min_60Wh_bemt_only_polar"])
for k, v in phases.items(): print(f"  {k:32s}", {kk: vv for kk, vv in v.items() if kk != "note"})
