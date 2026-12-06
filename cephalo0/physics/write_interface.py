"""Writes plant_interface.json: the command and sensor dictionaries of RobotPlant, the time step, what is stiffest, and the measured speed.   python3 write_interface.py   (about 30 s)"""
import os, sys, json, time, math
import numpy as np
PHYS = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, PHYS)
import plant as PL, esc as ESCM

def speed(aero, n=1500):
    p = PL.RobotPlant(aero=aero, extra_mass_kg=0.25)
    if aero:
        p.pin_cmd = {"A": 1.0, "B": 1.0}
    cmd = dict(esc={g: dict(mode=1, omega_cmd=100.0, torque_limit=3.6, arm=True) for g in "AB"}) if aero else None
    t0 = time.time()
    for i in range(n): p.step(0.002, cmd if (aero and i % 1 == 0) else None)
    return n * 0.002 / (time.time() - t0)

I = dict(
    name="RobotPlant", file="physics/plant.py", version=2, interface_changes_from_v1="backward compatible: every v1 call works.  New (v2): constructor kwargs aero_opts and sensor_opts, attribute plant.sopt (sensor options at run time), sensors range.valid now goes False on dropouts (v1: always True), default incidence_deg is -1.0 (CAD frames of rev 6, 16.0 deg; v1: 18.0 fixed pitch on a horizontal chord; pass incidence_deg=18.0 to get the v1 aero), default detent set is DETENTS_DA (stow detents on the exit hinges, B body hinge and knuckles).  Model is built from rev 6 (v1: rev 5).",
    name_note="same class and file as v1",
    model="physics/mjcf/cephalo0_phys.xml (built by physics/build_phys.py from body2 and rev6; variants *_noslot, *_slot*, *_cup, *_bowl)",
    constructor="RobotPlant(xml=None, dt=2.0e-4, mu=0.6, aero=False, incidence_deg=-1.0, imbalance=True, aero_every=5, gyro_bias=(0.006, -0.008, 0.004), extra_mass_kg=0.0, polar=None, aero_opts=None, sensor_opts=None)",
    reset="reset(seed=0, mu=None): resets MuJoCo, servos, ESCs, supply, noise generator (numpy default_rng(seed)); returns nothing.  Same seed and same commands give bit-identical sensors (tests/test_plant.py).",
    step="step(dt, commands=None) -> sensors dict.  dt is the control period (the scenario scripts use 0.002 s, the 500 Hz controller tick); the plant runs round(dt / 0.2 ms) physics steps.  Commands are applied once at the start of the call and stay latched (servo goals, selector goals, pin, supply, wind, faults) except the ESC CMD frame, which must be re-sent at least every 20 ms (watchdog).",
    other_methods=dict(snapshot="snapshot() -> dict (state, servos, ESCs, faults); restore(snap, seed) -> sensors.  Used to start a scenario from a state that the simulation itself produced.", hold="hold(True/False): weld the fixed body to the world (test stand, the load cell is stand_force())",
                       kick="kick(dv, dw_body): initial-condition impulse for the tap test (not a robot command)", set_cg_error="set_cg_error(x, y): moves the fixed-body CG by (x, y) m (test set-up)", coupler_force="coupler_force(k): coupler pin load of arm k (N)", cord_tension="cord_tension(k): cord tension of arm k (N)",
                       bolt_forces_limit_forces_stand_force="bolt_forces(), limit_forces(), stand_force(): load read-outs for the scenario recorders"),
    commands=dict(
        servo="{name: dict(goal_deg, speed_dps, acc_dps2, torque_frac, enable)}  names: a{k}.winch, a{k}.crank (k = 0..3), steer.x, steer.y.  Goal in output-shaft degrees; winch angle = -x / 10 mm (payout is positive), crank angle from the stowed pose.  The servo model has the 1 kHz position loop, 4096 counts per turn, trapezoid profile, torque register as a fraction of stall, supply scaling.",
        selector="{'a0': goal_deg, ...}  the SCS0009 cam selector of each arm.  A arms: bolt L2 out at 90 deg.  B arms: L1 out at 90 deg, L0 and L0n out at 170 deg.",
        esc="{'A'|'B': dict(mode, omega_cmd, torque_limit, arm)}  mode 0 coast, 1 speed (rad/s, sign as the rotor turns: A +, B -), 2 torque, 3 creep speed for park, 4 brake.  omega_cmd in rad/s of the rotor, torque_limit in N m.  Watchdog 20 ms.",
        esc_torque="{'A'|'B': torque N m or None}  direct torque override (test bench)",
        pin="{'A'|'B': 0 or 1}  park pin puller: 1 pulls the pin out (A -9.5 mm, B +10.5 mm), 0 releases it to the spring",
        supply="{'v12', 'v6', 'vbus'} rail voltages (V).  Default 12.0, 6.0, 29.6.  vbus below 12 V disables the ESC drive.",
        wind="[wx, wy, wz] m/s uniform draught in the world frame (aero only)",
        faults="{'servo_dead': [names], 'servo_alive': [names], 'bolt_stuck': ['a0.L2', ...] (freezes the bolt at its present position), 'esc_gain': {'A': 0..1} (scales the delivered torque), 'esc_reset': 'A'}",
        ext="{'force': [x,y,z] N, 'torque': [x,y,z] N m} test disturbance on the fixed body (world frame); not a robot command"),
    sensors=dict(
        t="s, plant time",
        imu="gyro (rad/s, body axes, bias 0.006/-0.008/0.004 rad/s + random walk, noise 0.004 rad/s per sample, rotor vibration), accel (specific force m/s2, noise 0.15, bias 0.03, rotor imbalance 0.25 m/s2 at the rotor frequencies), rate_Hz 2000.  The value is refreshed every 0.5 ms of plant time.",
        flow="v_body (vx, vy) m/s in the yaw-aligned body frame, valid (false below 0.10 m belly or when the quality drops), rate_Hz 50, delay_s 0.04",
        range="m: belly height (corrected for tilt), valid (False during a dropout, see sensor_opts), rate_Hz 30, delay_s 0.03",
        baro="Pa, rate_Hz 50",
        rotor="per rotor 'A' and 'B': the ESC telemetry frame: angle_raw (14 bit), angle_rad, omega (rad/s), iq_A, vbus_V, ibus_A, temp_C (winding), state, fault_bits (bit0 watchdog, bit1 over-current), seq_echo; the park pin: pin_pos_mm, pin_in, index",
        servo="per servo: pos_deg, goal_deg, load_permille (of stall torque), temp_C, current_A, moving, enable",
        lock="per bolt ('a0.L2', 'a1.L0', 'a1.L0n', 'a1.L1', ...): x_mm (0 = in the jaw, about 8 = retracted), in_jaw, retracted.  These are the lock-sense switches.",
        power="ibus_esc_A, ibus_esc_B, iservo_12V, iservo_6V, vbus, pack_I (A)",
        aero="per rotor: T (N), Mz (N m), k_ground, v_mean (induced velocity, m/s); only when aero=True",
        truth="pos, quat, R, v_world, w_body, rotor angles and speeds.  NOT available to a controller: for the scenario scripts."),
    options=dict(aero_opts="dict for AeroMJ: kappa (coaxial wake factor on rotor A from rotor B, default 0.7), enable_ground (True), inc_offset_deg (extra blade incidence about the span, both rotors), inc_offset_rotor ({'A': deg, 'B': deg}), inflow ('dynamic' | 'static' | 'none'), kmin (ground effect floor, 0.55), n_sub.  polar= replaces the plan polar (a, cd0, clmax, k).",
                 sensor_opts="dict, also plant.sopt[...] at run time: gyro_noise, accel_noise (scale of 0.004 rad/s and 0.15 m/s2 per sample), flow_delay_n (flow samples of 20 ms, default 2 = 40 ms), flow_noise, flow_scale (1.03), range_drop (probability per 30 Hz sample that the range sample is invalid), range_burst ((period s, duration s): invalid for duration at the start of every period)",
                 note="defaults reproduce the nominal plant"),
    time_step=dict(physics_dt_s=2.0e-4, control_chunk_s=2.0e-3, aero_every_steps=5, servo_every_steps=5,
                   stiffest="the bolt-in-jaw and joint-stop contacts (solref 2 ms with light bodies: sliders carry 0.3 kg armature) and the 1 ms ESC speed filter.  Contact solref 2 ms needs dt below 1 ms; 0.2 ms gives 10 steps per contact time constant.  Not tested at 0.1 ms.  Do not raise dt above 0.5 ms (the S2 coupler chatter and the winch cord return at 1 ms) [sim, not systematically tested]",
                   integrator="implicitfast, elliptic friction cones, solver Newton (the MJCF option block)"),
    speed=dict(ball_mode_no_aero_sim_s_per_wall_s=None, deployed_with_aero_sim_s_per_wall_s=None, note="measured on 4 shared cores while other jobs ran, python 3.13, MuJoCo 4.1.0"),
    determinism="all randomness comes from the default_rng(seed) of reset()/restore(); no wall-clock use.  The aero uses numba kernels with fixed order sums.",
    provenance="[sim] the plant; servo and ESC numbers [datasheet]/[assumed] as listed in cephalo0-physics.md section 2")
I["speed"]["ball_mode_no_aero_sim_s_per_wall_s"] = round(speed(False), 2)
I["speed"]["deployed_with_aero_sim_s_per_wall_s"] = round(speed(True), 2)
json.dump(I, open(os.path.join(PHYS, "plant_interface.json"), "w"), indent=1)
print(json.dumps(I["speed"]), "written plant_interface.json")
