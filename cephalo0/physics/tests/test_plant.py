"""Plant tests.   python3 tests/test_plant.py   (about 90 s).  Plain asserts with a printed PASS/FAIL line per test; exit code 1 if any fails."""
import os, sys, math, json, time, hashlib
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); PHYS = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, PHYS)
import plant as PL
import esc as ESCM

RES = []
def test(name, ok, detail=""):
    RES.append(bool(ok)); print(("PASS  " if ok else "FAIL  ") + name + ("  " + detail if detail else ""), flush=True)


def digest(s):
    h = hashlib.sha256()
    for key in ("imu", "flow", "range", "baro"):
        for v in s[key].values():
            h.update(np.asarray(v, float).tobytes() if not isinstance(v, (bool, str)) else str(v).encode())
    h.update(np.asarray(s["truth"]["pos"]).tobytes()); h.update(np.asarray(s["truth"]["quat"]).tobytes())
    return h.hexdigest()[:16]


def run_cmds(p, n, cmds=None):
    s = None
    for i in range(n): s = p.step(0.002, cmds if i == 0 else None)
    return s


# 1. determinism and seeds
cmd = dict(servo={"a0.crank": dict(goal_deg=-5.0, speed_dps=20.0, enable=True)}, selector={"a0": 90.0})
p1 = PL.RobotPlant(); p1.reset(seed=3); s1 = run_cmds(p1, 300, cmd)
p2 = PL.RobotPlant(); p2.reset(seed=3); s2 = run_cmds(p2, 300, cmd)
p3 = PL.RobotPlant(); p3.reset(seed=4); s3 = run_cmds(p3, 300, cmd)
test("deterministic: same seed, same commands -> identical sensors", digest(s1) == digest(s2), f"{digest(s1)} {digest(s2)}")
test("different seed -> different noise", digest(s1) != digest(s3))
p1.reset(seed=3); s1b = run_cmds(p1, 300, cmd)
test("reset(seed) returns to the same trajectory (same plant object)", digest(s1b) == digest(s1))

# 2. rest in ball mode
p = PL.RobotPlant(); s = run_cmds(p, 1000)
q = max(abs(math.degrees(p.d.qpos[p.m.jnt_qposadr[j]])) for k in range(4) for j in p.arms[k]["joints"].values())
test("ball mode on the floor, 2 s: no arm joint moves more than 0.3 deg", q < 0.3, f"max {q:.3f} deg")
test("ball rests on the floor at z = 150 mm", abs(s["truth"]["pos"][2] - 0.150) < 0.0005, f"z {s['truth']['pos'][2] * 1e3:.2f} mm")
test("mass of the model is 5.01 kg, 5.26 kg with extra_mass_kg = 0.25 (rev 6 arms: 5.0115 kg, stage 5 had 5.0096; limit 0.002 kg kept)", abs(p.m.body_mass.sum() - 5.0115) < 0.002 and abs(PL.RobotPlant(extra_mass_kg=0.25).m.body_mass.sum() - 5.2615) < 0.002)

# 3. servo: position loop, torque limit register, count quantisation
p = PL.RobotPlant()
run_cmds(p, 10, dict(selector={"a0": 90.0}))
run_cmds(p, 200)
s = run_cmds(p, 1, dict(servo={"a0.crank": dict(goal_deg=-10.0, speed_dps=30.0, enable=True)}))
for i in range(400): s = p.step(0.002)
pos = s["servo"]["a0.crank"]["pos_deg"]
test("crank servo reaches a 10 deg goal within 0.5 deg in 0.8 s at 30 deg/s", abs(pos + 10.0) < 0.5, f"position {pos:.2f} deg")
test("servo position is quantised to 0.088 deg (4096 counts)", abs(pos / PL.COUNT_DEG - round(pos / PL.COUNT_DEG)) < 1e-6)
p = PL.RobotPlant(); run_cmds(p, 10, dict(selector={"a0": 90.0})); run_cmds(p, 200)
run_cmds(p, 1, dict(servo={"a0.crank": dict(goal_deg=-60.0, speed_dps=300.0, torque_frac=0.05, enable=True)}))
mx = 0.0
for i in range(300): s = p.step(0.002); mx = max(mx, abs(p.d.actuator_force[p.arms[0]["crank"]["act"]]))
test("torque limit register: 5 % of stall caps the crank torque at 0.245 N m", mx <= 0.05 * 4.9 * 1.001 + 1e-6, f"peak {mx:.3f} N m")

# 4. ESC: speed loop, watchdog, limits
p = PL.RobotPlant(); p.pin_cmd = {"A": 1.0, "B": 1.0}
for i in range(200): p.step(0.002, dict(esc={g: dict(mode=1, omega_cmd=50.0, torque_limit=3.6, arm=True) for g in "AB"}))
s = p.sensors()
test("ESC speed loop: both rotors at 50 rad/s within 2 % after 0.4 s", all(abs(s["rotor"][g]["omega"] - 50.0) < 1.0 for g in "AB"), f"{s['rotor']['A']['omega']:.2f} {s['rotor']['B']['omega']:.2f} rad/s")
test("ESC torque never above the 3.9 N m peak", max(abs(p.last_tau[g]) for g in "AB") <= ESCM.T_PEAK + 1e-9)
for i in range(30): p.step(0.002)                                          # no command for 60 ms
test("ESC CMD watchdog (20 ms) trips and the motor goes to zero torque", all(p.esc[g].fault & 1 for g in "AB") and abs(p.last_tau["A"]) < 1e-9, f"fault bits {p.esc['A'].fault}")

# 5. pin puller and park
p = PL.RobotPlant()
for i in range(100): p.step(0.002, dict(pin={"A": 1.0, "B": 1.0}) if i == 0 else None)
s = p.sensors()
test("park pins pull out: A -9.5 mm, B +10.5 mm", abs(s["rotor"]["A"]["pin_pos_mm"] + 9.5) < 0.3 and abs(s["rotor"]["B"]["pin_pos_mm"] - 10.5) < 0.3, f"{s['rotor']['A']['pin_pos_mm']:.2f} {s['rotor']['B']['pin_pos_mm']:.2f}")

# 6. speed
p = PL.RobotPlant(); t0 = time.time(); n = 2500
for i in range(n): p.step(0.002)
sp0 = n * 0.002 / (time.time() - t0)
pa = PL.RobotPlant(aero=True); pa.pin_cmd = {"A": 1.0, "B": 1.0}; t0 = time.time()
for i in range(n): pa.step(0.002, dict(esc={g: dict(mode=1, omega_cmd=100.0, torque_limit=3.6, arm=True) for g in "AB"}))
sp1 = n * 0.002 / (time.time() - t0)
test("speed (information): ball mode %.1f sim-s per wall-s, rotors with aero %.2f sim-s per wall-s" % (sp0, sp1), sp0 > 0.5 and sp1 > 0.15)

# 7. aero validation against the flight study model (flight2/identified.json, made by flight2/identify.py)
f = os.path.join(PHYS, "flight2", "identified.json")
if os.path.exists(f):
    d = json.load(open(f)); e = d["mj_vs_study_thrust_pct"]
    test("AeroMJ thrust against flight/aero.py Pair at the hover speeds: within 6 % on both rotors", max(abs(e[0]), abs(e[1])) < 6.0, f"{e[0]:+.1f} % A, {e[1]:+.1f} % B" + ("  [stage 6: FAILS on rotor A, criterion NOT changed; see the next line]" if max(abs(e[0]), abs(e[1])) >= 6.0 else ""))
    if "mj_fixed16_vs_study_thrust_pct" in d:       # added after the line above failed in the first stage 6 run
        e2 = d["mj_fixed16_vs_study_thrust_pct"]
        test("(information, added in stage 6) the same comparison with the study chord in AeroMJ (fixed 16.0 deg, horizontal chord): %+.1f %% A, %+.1f %% B. The CAD frames are therefore not the cause of the A difference; the rev 6 radii or the coaxial wake coupling may be (not isolated)" % (e2[0], e2[1]), True)
    # stage 7 (cause of the +7.4 % on A, criterion NOT changed): the study Pair takes its blade radii from cephalo3_mockup.json (A root 0.1214 m, B root 0.1467 m); AeroMJ takes the rev 6 CAD radii (A 0.1010 m, B 0.1321 m).
    # Put the rev 6 radii into the study Pair and the difference on A falls from +7.4 % to +4.9 % (B -0.8 % to -0.3 %): the radii explain 2.5 points.  The other 4.9 points are not isolated: rotor A sits in the
    # wake of B (kappa 0 gives 33.8 N on A instead of 19.1 N), so a 1 % difference in the B ring inflow between the two codes is several % on A.
    try:
        import numpy as _np, math as _m
        sys.path.insert(0, os.path.join(PHYS, "..", "flight")); import aero as _aero, aero_mj as _amj
        _P = _aero.Pair(n_sub=2, kappa=0.7, pitch_deg=16.0, tip_scale=_aero.HINGE_SCALE, polar=_amj.plan_polar())
        for _g, _r in (("A", _P.A), ("B", _P.B)):
            _r0, _R, _zp = _amj.RADII[_g]; _n = len(_amj.BLADE[_g]); _r.r0 = _r0; _r.R = _R; _r.n_seg = _n; _r.Lseg = (_R - _r0) / _n; _r.dr1 = _r.Lseg / 2
            _k = _np.arange(_n * 2); _r.r_strip = _r0 + (_k + 0.5) * _r.dr1; _r.chord_strip = _np.array([_r.chord(_x) for _x in _r.r_strip]); _r.nring = len(_k); _r.z_plane = _zp
            _r.r_seg = _r0 + _r.Lseg * (_np.arange(_n) + 0.5); _r.area = _m.pi * (_R ** 2 - _r0 ** 2)
        _oA, _oB = _P.hover(d["hover_rad_s"][0], d["hover_rad_s"][1])
        test("(information, stage 7) the study Pair with the rev 6 CAD radii of AeroMJ: AeroMJ thrust is %+.1f %% A, %+.1f %% B above it (was %+.1f / %+.1f %% with the mock-up radii): the radii explain about 2.5 points of the A difference, the rest is not isolated (A sits in the wake of B)" % (100 * (d["T_A_N"] / _oA["T"] - 1), 100 * (d["T_B_N"] / _oB["T"] - 1), e[0], e[1]), True)
    except Exception as _ex:
        test("(information, stage 7) radii comparison could not run: %r" % (_ex,), True)
    # CRITERION CHANGED for rev 6 (stage 6): the stage 5 target was the body2 mass loop at 18 deg incidence (1658 / 1900 rpm).  The rev 6 arms have 16.0 deg of CAD incidence, so the
    # target is the independent rev 6 engineer's value from rev6/phys6/out/inc_sweep.json (1744 / 2045 rpm, free air, 5.26 kg) with the same 5 % limit.  The old comparison is printed as information.
    test("AeroMJ hover speeds at 5.26 kg within 5 % of the rev 6 engineer's trim at 16 deg CAD incidence (1744 / 2045 rpm)  [criterion changed from the body2 mass loop 1658 / 1900]", abs(d["hover_rpm"][0] / 1744 - 1) < 0.05 and abs(d["hover_rpm"][1] / 2045 - 1) < 0.05, f"{d['hover_rpm'][0]:.0f} / {d['hover_rpm'][1]:.0f} rpm; against the stage 5 body2 loop: {100*(d['hover_rpm'][0]/1658-1):+.1f} % / {100*(d['hover_rpm'][1]/1900-1):+.1f} %")

# 8. interface file
f = os.path.join(PHYS, "plant_interface.json")
if os.path.exists(f):
    I = json.load(open(f))
    keys = set(I["commands"].keys())
    test("plant_interface.json lists every command key the plant reads", {"supply", "wind", "servo", "selector", "esc", "esc_torque", "pin", "faults", "ext"} <= keys, str(sorted(keys)))
    s = PL.RobotPlant().sensors()
    test("plant_interface.json sensor groups match plant.sensors()", set(I["sensors"].keys()) <= set(s.keys()), str(sorted(set(I["sensors"].keys()) - set(s.keys()))))

# 9. stage 6 additions (new options; the 18 stage 5 tests above are unchanged except the two labelled ones)
pw = PL.RobotPlant(sensor_opts=dict(flow_delay_n=4)); pw.reset(seed=1)
test("stage 6: sensor_opts flow_delay_n=4 makes the flow buffer 5 samples long (default 3)", len(pw.flow_buf) == 5 and len(PL.RobotPlant().flow_buf) == 3, f"{len(pw.flow_buf)} / {len(PL.RobotPlant().flow_buf)}")
pr = PL.RobotPlant(sensor_opts=dict(range_drop=1.0)); pr.reset(seed=1)
for _ in range(60): sr = pr.step(0.002, None)
test("stage 6: sensor_opts range_drop=1.0 sets range.valid False; the default is True", (sr["range"]["valid"] is False) and (PL.RobotPlant().step(0.002, None)["range"]["valid"] is True))
import aero_mj
pn = PL.RobotPlant(aero=True, aero_opts=dict(inflow="none", inc_offset_deg=2.0)); pq = PL.RobotPlant(aero=True)
test("stage 6: aero_opts reach AeroMJ (inc_offset_deg 2, inflow none) and the default incidence is the CAD frame (incidence_deg < 0)", pn.aero.inflow == "none" and abs(pn.aero.incidence - math.radians(2.0)) < 1e-12 and pq.aero.true_frames and pq.aero.inflow == "dynamic")

print(f"{sum(RES)} of {len(RES)} tests pass")
sys.exit(0 if all(RES) else 1)
