"""M3: battery time of the walking claw tetrapod (standing, slow walk, idle) on the repo pack.
Inputs: repo constants copied below with file names; pack model (OCV table, 40 mohm, 8S 2.7 Ah, cut-off 26.4 V) from
cephalo0/body3/body_mass_loop.py and electronics/design2/common.py; fixed loads from electronics/design2/power_budget.py.
Two servo-power models are run and reported side by side (see the note in the output).
Writes results/m3_battery.json.  Run: PYTHONDONTWRITEBYTECODE=1 python3 m3_battery.py
"""
import sys, json, os, math
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"

R = "/home/user/cephalo-1/cephalo0/claws/mass/results"

# ---------------- servo constants [repo cephalo0/arms/actuators.json, joint-study/sim/servos.py], supply 12 V
V = 12.0
SERVO = {
    "STS3215": dict(tau_st=2.94, I_st=2.7, I_nl=0.24, mass_g=55.0),
    "STS3250": dict(tau_st=4.90, I_st=4.2, I_nl=0.30, mass_g=74.5),
}
I_Q = 0.06            # A, torque enabled and stationary, no load [assumed in repo electronics/design2/sizing.py I_HOLD_STS]
ETA_GEAR = 0.65       # [repo actuators.json gear_efficiency]
ETA_BUCK = 0.92       # 29.6 V -> 12 V [assumed in repo sizing.py BUCK_ETA]
ETA_5 = 0.88          # 12 V -> 5 V [assumed in repo power_budget.py]
CONT_FRACTION = 1.0 / 3.0   # repo: "rated stall / 3 assumed" continuous torque [repo legs_up note, rev6 R3]

# ---------------- fixed loads [repo electronics/design2/power_budget.py + sizing.py], W at the bus
R5 = dict(compute=1.0, camera=0.4, fc_imu_baro=0.15, flow_tof=0.12)       # A at 5 V [repo sizing.json fixed_rails]
def p5(*names): return sum(R5[n] for n in names) * 5.0 / (ETA_BUCK * ETA_5)
P_AV_IDLE = p5("compute", "fc_imu_baro", "flow_tof")      # camera off: 7.84 W [repo power_budget.json avionics_idle]
P_AV_ACTIVE = p5("compute", "camera", "fc_imu_baro", "flow_tof")   # 10.31 W [repo avionics_flight]
P_BMS = 0.15          # [repo, assumed there]
P_PB_Q = 0.30         # [repo, assumed there]
P_BOARD_OVERHEAD = 2 * 0.35   # W, rotor-board MCU + RS-485 + converter quiescent, 2 boards [repo sizing.py rb p_idle_W: "+ 0.35"]
P_ELEC_IDLE = P_AV_IDLE + P_BMS + P_PB_Q + P_BOARD_OVERHEAD
P_ELEC_ACTIVE = P_AV_ACTIVE + P_BMS + P_PB_Q + P_BOARD_OVERHEAD
N_SERVO = 12          # 3 per leg [brief, assumed]
N_LOCK = 4            # SCS0009 claw locks (6 V), torque off when not moving
P_LOCK_ENABLED = 6.0 * 0.02 / 0.88 / ETA_BUCK    # W each if left torque-enabled (I_HOLD_SCS 0.02 A [assumed in repo])

# ---------------- pack [repo body_spec.json pack, body_mass_loop.py]
OCV = [(0.0, 3.00), (0.02, 3.30), (0.10, 3.52), (0.25, 3.65), (0.50, 3.80), (0.75, 3.98), (0.90, 4.10), (1.0, 4.20)]
R_PACK = 8 * (3.5e-3 + 1.5e-3)      # 40 mohm [assumed in repo common.py]
CAP_AH, V_CUT, N_S = 2.7, 26.4, 8
WH_NOM = 79.92
def ocv_pack(soc):
    for (a, va), (b, vb) in zip(OCV[:-1], OCV[1:]):
        if soc <= b: return N_S * (va + (vb - va) * (max(soc, a) - a) / (b - a))
    return N_S * OCV[-1][1]
def runtime_pack_model(P, soc0=1.0, dt=1.0):
    """constant power P at the bus until the loaded voltage falls to 26.4 V; minutes, Wh at terminal, current at start and end"""
    soc, t, E, I0, I = soc0, 0.0, 0.0, None, 0.0
    cap = CAP_AH * 3600.0
    while soc > 0 and t < 3 * 24 * 3600:
        V0 = ocv_pack(soc); disc = V0 * V0 - 4 * R_PACK * P
        if disc <= 0: break
        I = (V0 - math.sqrt(disc)) / (2 * R_PACK); Vt = V0 - I * R_PACK
        if Vt < V_CUT: break
        if I0 is None: I0 = I
        soc -= I * dt / cap; E += Vt * I * dt / 3600.0; t += dt
    return dict(minutes=t / 60.0, Wh_terminal=E, I_start_A=I0, I_end_A=I)

# ---------------- servo power models, W at the servo supply (12 V rail), per servo
def p_hold_A(tau, s):
    """A: repo linear current law I = I_nl + (I_st - I_nl) tau/tau_st (reproduces repo current_at_limit 3.404 A at 3.9 N m, 0.742 A at 0.6 N m); P = V I. Conservative: treats the supply as duty 100 %."""
    x = min(tau, s["tau_st"]) / s["tau_st"]
    return V * (s["I_nl"] + (s["I_st"] - s["I_nl"]) * x)
def p_hold_B(tau, s):
    """B: chopper-driven motor held at stall torque: supply power = copper loss I_m^2 R (V_supply x duty x I_m, duty = I_m R / V) + electronics quiescent 0.06 A.
    I_m = I_st tau/tau_st, R = V / I_st. Needs a bench check: not measured."""
    x = min(tau, s["tau_st"]) / s["tau_st"]
    return (V / s["I_st"]) * (s["I_st"] * x) ** 2 + V * I_Q
def p_move_A(tau, mot_factor, s):
    return p_hold_A(min(mot_factor * tau, s["tau_st"]), s)
def p_move_B(tau, mot_factor, s, omega=1.0):
    t_m = min(mot_factor * tau, s["tau_st"])
    return p_hold_B(t_m, s) + t_m * omega / ETA_GEAR       # + mechanical output at omega rad/s through a 0.65 gear [repo], omega [assumed]

def servo_current_12V_A(model, tau, s):
    P = (p_hold_A if model == "A" else p_hold_B)(tau, s)
    return P / V

def scenario(tau, model, servo="STS3215", duty=0.30, mot_factor=2.0, omega=1.0):
    s = SERVO[servo]
    ph = (p_hold_A if model == "A" else p_hold_B)(tau, s)
    pm = p_move_A(tau, mot_factor, s) if model == "A" else p_move_B(tau, mot_factor, s, omega)
    p_stand_servos = N_SERVO * ph / ETA_BUCK
    p_walk_servos = N_SERVO * ((1 - duty) * ph + duty * pm) / ETA_BUCK
    return dict(P_servo_hold_each_W=ph, P_servo_move_each_W=pm, I_servo_hold_each_A_at_12V=ph / V,
                P_stand_W=P_ELEC_ACTIVE + p_stand_servos, P_walk_W=P_ELEC_ACTIVE + p_walk_servos,
                I_12V_rail_stand_total_A=N_SERVO * ph / V, I_12V_per_rotor_board_stand_A=N_SERVO / 2 * ph / V,
                tau_over_continuous=tau / (CONT_FRACTION * s["tau_st"]), tau_over_stall=tau / s["tau_st"])

# idle: all 12 servos torque-enabled, unloaded, camera off; locks torque off. (a) and deep idle (b) servos torque off.
P_SERVO_ENABLED_IDLE = N_SERVO * V * I_Q / ETA_BUCK
P_IDLE = P_ELEC_IDLE + P_SERVO_ENABLED_IDLE
P_DEEP_IDLE = P_ELEC_IDLE

# today's repo numbers for comparison (legs mode: toggles hold, servos unpowered)  [repo power_budget.json leg_stand]
P_TODAY_LEG_STAND = json.load(open("/home/user/cephalo-1/cephalo0/electronics/design2/baseline/power_budget.json"))["phases"][[p["name"] for p in json.load(open("/home/user/cephalo-1/cephalo0/electronics/design2/baseline/power_budget.json"))["phases"]].index("leg_stand")]["mean_bus_power_W"]
P_TODAY_BALL_IDLE = json.load(open("/home/user/cephalo-1/cephalo0/electronics/design2/baseline/power_budget.json"))["fixed_loads_W"]["ball_idle_total"]

def times(P):
    pm = runtime_pack_model(P)
    return dict(P_W=P, min_pack_model=pm["minutes"], h_pack_model=pm["minutes"] / 60, Wh_terminal=pm["Wh_terminal"], I_pack_start_A=pm["I_start_A"],
                min_80pct=0.8 * WH_NOM / P * 60, min_90pct=0.9 * WH_NOM / P * 60)

res = dict(
    note=("Runtime of the no-flight claw tetrapod on the repo pack (8S 2.7 Ah, 79.92 Wh nominal). Pack-model time: repo OCV table, 40 mohm [assumed in repo], from SOC 1.00 to the 26.4 V cut-off under load. "
          "'80 pct' = repo flight usable fraction (63.9 Wh), '90 pct' = repo ball-idle usable fraction. Two servo-power models: A = repo linear current law (conservative); "
          "B = copper-loss law of a chopper-driven motor held at torque (my derivation, not measured). The truth is between and needs one bench measurement of a servo holding a known lever load."),
    constants=dict(servo=SERVO, I_Q_A=I_Q, eta_buck=ETA_BUCK, eta_5V=ETA_5, eta_gear=ETA_GEAR, V_servo=V, n_servo=N_SERVO, n_lock=N_LOCK,
                   P_elec_idle_W=P_ELEC_IDLE, P_elec_active_W=P_ELEC_ACTIVE, P_av_idle_W=P_AV_IDLE, P_av_active_W=P_AV_ACTIVE, P_bms_W=P_BMS, P_powerboard_q_W=P_PB_Q,
                   P_board_overhead_W=P_BOARD_OVERHEAD, P_servo_enabled_unloaded_total_W=P_SERVO_ENABLED_IDLE, continuous_fraction_of_stall=CONT_FRACTION,
                   continuous_torque_Nm={k: CONT_FRACTION * v["tau_st"] for k, v in SERVO.items()}, walk_duty=0.30, walk_motion_torque_factor=2.0, walk_omega_rad_s=1.0,
                   prov="[repo] actuators.json/servos.py servo numbers; [repo] power_budget.py fixed loads; [assumed] duty 0.30, motion factor 2, omega 1 rad/s"),
    law_check=dict(A_current_at_3p9Nm_STS3250_A=SERVO["STS3250"]["I_nl"] + (SERVO["STS3250"]["I_st"] - SERVO["STS3250"]["I_nl"]) * 3.9 / 4.9, repo_value_3p9Nm_STS3250_A=3.4040816326530607,
                   A_current_at_0p6Nm_STS3215_A=SERVO["STS3215"]["I_nl"] + (SERVO["STS3215"]["I_st"] - SERVO["STS3215"]["I_nl"]) * 0.6 / 2.94, repo_value_0p6Nm_STS3215_A=0.7420408163265306),
    idle=dict(servos_enabled_unloaded=times(P_IDLE), servos_torque_off=times(P_DEEP_IDLE), today_ball_idle_W=P_TODAY_BALL_IDLE),
    today_legs_stand_W=P_TODAY_LEG_STAND,
    today_legs_stand_time=times(P_TODAY_LEG_STAND),
    grid={},
)
for servo in ("STS3215", "STS3250"):
    for tau in (0.5, 1.0, 2.0):
        for model in ("A", "B"):
            sc = scenario(tau, model, servo)
            sc["stand"] = times(sc["P_stand_W"]); sc["walk"] = times(sc["P_walk_W"])
            res["grid"][f"{servo}|{tau}|{model}"] = sc

# walk sensitivities for the planned case (STS3215, 1 N m)
sens = {}
for label, kw in {"duty 0.15": dict(duty=0.15), "duty 0.30 (brief)": dict(duty=0.30), "duty 0.60": dict(duty=0.60),
                  "motion torque x1.5": dict(mot_factor=1.5), "motion torque x2 (used)": dict(mot_factor=2.0), "motion torque x3": dict(mot_factor=3.0),
                  "motion = stall level, reading 2": dict(mot_factor=1e3)}.items():
    for model in "AB":
        sc = scenario(1.0, model, **kw); sens[f"{label}|{model}"] = dict(P_walk_W=sc["P_walk_W"], min_pack_model=runtime_pack_model(sc["P_walk_W"])["minutes"])
res["walk_sensitivity_planned_1Nm_STS3215"] = sens

# supply checks against the repo rotor-board budget
chk = {}
for tau in (0.5, 1.0, 2.0):
    for model in "AB":
        sc = scenario(tau, model)
        i_board = sc["I_12V_per_rotor_board_stand_A"]
        chk[f"{tau}|{model}"] = dict(I_per_rotor_board_12V_A=i_board, budget_8p5A_ok=i_board <= 8.5, flag_9A_ok=i_board <= 9.0, buck_12A_ok=i_board <= 12.0, per_leg_bus_A=sc["I_12V_rail_stand_total_A"] / 4)
res["rotor_board_supply_check_STS3215"] = dict(rows=chk, repo_limits_A=dict(budget=8.5, I12_HI_flag=9.0, buck=12.0, arm_efuse_each_bus=5.0), prov="[repo] hw_interface_power_v3.json current_budget/limits; each board feeds 2 legs x 3 servos = 6 servos")
# worst case: all 12 servos at stall (should the firmware allow it)
p_stall = N_SERVO * V * SERVO["STS3215"]["I_st"] / ETA_BUCK
res["all_stalled_worst_case"] = dict(P_bus_W=p_stall + P_ELEC_ACTIVE, I_pack_A_at_26p4V=(p_stall + P_ELEC_ACTIVE) / 26.4, I_12V_total_A=N_SERVO * SERVO["STS3215"]["I_st"],
                                      repo_bms_ocd_A=110, repo_pack_continuous_A=80, prov="[calc] 12 x 2.7 A x 12 V / 0.92 + electronics; BMS trip numbers [repo, assumed there]")
json.dump(res, open(f"{R}/m3_battery.json", "w"), indent=1)

def fmt(t): return f"{t['P_W']:6.1f} W  {t['min_pack_model']:6.1f} min ({t['h_pack_model']:.2f} h) pack model | 80 %: {t['min_80pct']:6.1f} min"
print("P_elec idle/active", round(P_ELEC_IDLE, 2), round(P_ELEC_ACTIVE, 2), "servo enabled idle", round(P_SERVO_ENABLED_IDLE, 2))
print("law check", res["law_check"])
print("IDLE servos enabled:", fmt(res["idle"]["servos_enabled_unloaded"]))
print("IDLE servos off:    ", fmt(res["idle"]["servos_torque_off"]))
print("today legs stand:   ", fmt(res["today_legs_stand_time"]), "today ball idle W", round(P_TODAY_BALL_IDLE, 2))
for k, v in res["grid"].items():
    print(f"{k:16s} hold/servo {v['P_servo_hold_each_W']:5.1f} W ({v['I_servo_hold_each_A_at_12V']:.2f} A) tau/cont {v['tau_over_continuous']:.2f} | STAND {fmt(v['stand'])} | WALK {fmt(v['walk'])}")
print("rotor board supply check:", {k: (round(v['I_per_rotor_board_12V_A'], 2), v['budget_8p5A_ok']) for k, v in chk.items()})
print("all stalled:", res["all_stalled_worst_case"])
