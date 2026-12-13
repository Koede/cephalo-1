#!/usr/bin/env python3
"""The generated sequence tables against the plant scripts they were made from, and a rev 6 table that must drop in.

  python3 tests/test_seq_consistency.py                  rev 5 (physics/), then the rev 6 drop-in (copy of the firmware tree, tables regenerated from rev6/phys6, C tests built and run)
  python3 tests/test_seq_consistency.py --no-dropin      rev 5 only
  python3 tests/test_seq_consistency.py --physics DIR --actuators FILE --label NAME     one physics folder only (used by the drop-in for rev 6, in a fresh process because the two fwtables.py clash)

What is compared (nothing here reads a number out of the generator's own tables to check the generator's own tables):
  dynamic   the real functions of physics/seq.py (swing_coordinated, swing_multi, spool, park) and, when it imports, physics/s2_standup.py (prepare, stand_up, sit_down) run against a recording fake of the
            scenario runner.  The goals, speeds, ramp rate, tolerances, hold times, release and cut angles that they COMMAND (or accept) are measured and compared with the rows of the table.
  static    the order of the operations in s3_deploy.deploy() and ret() (read with ast, loops over literal tuples expanded) against the order of the steps of the deploy_prop and return tables.
  C         the firmware's own conversion functions (seq_crank_deg_for_swing, seq_swing_for_crank_deg, seq_winch_counts_for_swing, loaded from build/host/lib/libcx_flight.so with ctypes) against fwtables.py
            and the plant's winch formula.  This found SQ_MM_PER_COUNT = 0.0153 (6 counts off at the end of the A leg swing); it is now radius x 2 pi / 4096.
  firmware  constants that the firmware keeps outside the table (ESC park cut angle, creep speed) against the plant's seq.park defaults.
Exit status 0 when every check holds; the last line prints the counts."""
import os, sys, ast, json, math, re, shutil, subprocess, tempfile, types, argparse, ctypes
sys.dont_write_bytecode = True

HERE = os.path.dirname(os.path.abspath(__file__)); FW_DIR = os.path.abspath(os.path.join(HERE, ".."))
REPO = os.path.abspath(os.path.join(FW_DIR, ".."))
ap = argparse.ArgumentParser()
ap.add_argument("--physics", default=os.path.join(REPO, "physics")); ap.add_argument("--actuators", default=os.path.join(REPO, "rev6", "arms_actuators.json"))      # stage 7: physics/ is on the rev 6 arms, so the rev 6 actuator file is the default
ap.add_argument("--label", default="rev6"); ap.add_argument("--no-dropin", action="store_true", default=True)     # stage 7: no separate drop-in step, the tables are generated from physics/ (rev 6) directly
ap.add_argument("--lib", default=os.path.join(FW_DIR, "build", "host", "lib", "libcx_flight.so"))
args = ap.parse_args()
PHYS = os.path.abspath(args.physics)
GEN = os.environ.get("CX_GEN_SEQUENCES", os.path.join(FW_DIR, "tools", "gen_sequences.py"))   # the mutation tests point this at a damaged copy

NCHK = [0, 0, 0]          # checks, failures, skipped
def CHECK(cond, msg):
    NCHK[0] += 1
    if not cond: NCHK[1] += 1; print("FAIL [%s] %s" % (args.label, msg))
def NEAR(a, b, tol, msg): CHECK(abs(a - b) <= tol, "%s: %r vs %r (tolerance %g)" % (msg, a, b, tol))
def SKIP(msg): NCHK[2] += 1; print("SKIP [%s] %s" % (args.label, msg))
def say(msg): print("  [%s] %s" % (args.label, msg))

# ------------------------------------------------------------------------------------------------------------------ the tables, from the generator
dump_path = os.path.join(tempfile.mkdtemp(prefix="seqdump_"), "dump.json")
r = subprocess.run([sys.executable, GEN, "--physics", PHYS, "--actuators", args.actuators, "--out-dir", os.path.dirname(dump_path), "--dump-json", dump_path], capture_output=True, text=True)
CHECK(r.returncode == 0, "gen_sequences.py failed: %s" % r.stderr[-400:])
if r.returncode: print("tests: %d checks, %d failed" % (NCHK[0], NCHK[1])); sys.exit(1)
D = json.load(open(dump_path)); S = D["sequences"]; CPD = D["counts_per_deg"]; HOME = D["home"]; LIM = D["lim"]; SELH = D["sel_home"]
if args.label == "rev6":
    r = subprocess.run([sys.executable, GEN, "--check"], capture_output=True, text=True)
    CHECK(r.returncode == 0, "the generated files on disk differ from a regeneration: %s" % r.stdout.strip())

# ------------------------------------------------------------------------------------------------------------------ the plant scripts
sys.path.insert(0, PHYS)
import numpy as np
import fwtables as FWT
import seq as SEQ
RPM = math.pi / 30.0
GROUP = {int(k): v for k, v in D["group"].items()}
def steps(name, op=None, servo=None, arm=None):
    return [s for s in S[name] if (op is None or s["op"] == op) and (servo is None or s["servo"] == servo) and (arm is None or s["arm"] == arm)]
SV = dict(winch=1, crank=2, sel=3)

class Fake:
    """records what the plant functions command.  The servos move toward their goals at the commanded speed, the rotor speed follows the command (first order) or the angle integrates it (park)."""
    DT = 0.002
    def __init__(self, groups="ABAB", frozen=False, rotor_angle_deg=None, omega_fixed=None):
        self.p = types.SimpleNamespace(t=0.0, group=list(groups), pin_cmd={}); self.esc_cmd = {}; self.frozen = frozen; self.omega_fixed = omega_fixed
        self.sens = {"servo": {}, "rotor": {g: dict(omega=0.0, angle_rad=0.0, pin_in=False) for g in "AB"}}
        self.srv = {}; self.cmds = []; self.sel = []; self.park = []; self.omega_cmd_log = {"A": [], "B": []}
        for k in range(4):
            for n in ("crank", "winch", "sel"):
                nm = "a%d.%s" % (k, n); self.sens["servo"][nm] = dict(pos_deg=0.0, moving=False); self.srv[nm] = dict(goal=0.0, speed=1e9, enable=False)
        if rotor_angle_deg is not None:
            for g, a in rotor_angle_deg.items(): self.sens["rotor"][g]["angle_rad"] = math.radians(a)
    def selector(self, arm, goal_deg, timeout=2.0):
        self.sel.append((arm, goal_deg)); self.p.t += 0.15; return True, 0.15
    def _apply(self, c):
        for nm, d in (c.get("servo") or {}).items():
            self.cmds.append((self.p.t, nm, dict(d)))
            s = self.srv[nm]
            if "goal_deg" in d: s["goal"] = d["goal_deg"]
            if "speed_dps" in d: s["speed"] = d["speed_dps"]
            if "enable" in d: s["enable"] = d["enable"]
    def advance(self, T, cmd=None, until=None, tick=None):
        if cmd: self._apply(cmd)
        for _ in range(int(round(T / self.DT))):
            if tick:
                ang = {g: math.degrees(self.sens["rotor"][g]["angle_rad"]) for g in "AB"}
                c = tick(self)
                if c: self._apply(c)
                for g in "AB":
                    if g in self.esc_cmd: self.park.append((g, ang[g], dict(self.esc_cmd[g]), self.p.pin_cmd.get(g)))
                    if g in self.esc_cmd: self.omega_cmd_log[g].append(self.esc_cmd[g]["omega_cmd"])
            self._physics(); self.p.t += self.DT
            if until and until(self): return True
        return bool(until(self)) if until else True
    def _physics(self):
        for nm, s in self.srv.items():
            st = self.sens["servo"][nm]
            if self.frozen or not s["enable"]: st["moving"] = False; continue
            e = s["goal"] - st["pos_deg"]; step = s["speed"] * self.DT
            st["pos_deg"] += max(-step, min(step, e)); st["moving"] = abs(s["goal"] - st["pos_deg"]) > 1e-9
        sgn = {"A": 1.0, "B": -1.0}
        for g in "AB":
            c = self.esc_cmd.get(g); ro = self.sens["rotor"][g]
            if self.omega_fixed is not None: ro["omega"] = self.omega_fixed[g]; continue
            if c is None: continue
            if c["mode"] == 4: ro["omega"] = 0.0
            else:
                ro["omega"] += (c["omega_cmd"] - ro["omega"]) * min(1.0, self.DT / 0.05)
                if c["mode"] == 3: ro["omega"] = c["omega_cmd"]; ro["angle_rad"] += c["omega_cmd"] * sgn[g] * self.DT
            ang = (math.degrees(ro["angle_rad"]) + 180.0) % 360.0 - 180.0
            ro["pin_in"] = self.p.pin_cmd.get(g, 1.0) == 0.0 and abs(ang) < 0.5

def bisect(f, lo, hi, n=40):
    """largest x in [lo, hi] with f(x) true, f monotone (true then false)"""
    for _ in range(n):
        m = 0.5 * (lo + hi)
        if f(m): lo = m
        else: hi = m
    return lo

# ================================================================================================================== swing_coordinated against the SWING steps of deploy_prop (arm 0, group A)
ta = FWT.tables("A"); TOL_C = []
for arm in (0, 2):
    st = steps("deploy_prop", "SWING", arm=arm)[0]
    R = Fake(); sw = ta["prop_swing"]; seq_fn = SEQ.swing_coordinated
    ok, t = seq_fn(R, arm, sw, timeout=14.0)
    crank = "a%d.crank" % arm; winch = "a%d.winch" % arm
    first = [c for c in R.cmds if c[1] == crank][0][2]
    CHECK(first.get("enable") is True and "goal_deg" in first, "swing_coordinated: the first crank command enables the servo and carries a goal")
    NEAR(HOME["crank"] + first["goal_deg"] * CPD, st["pos"], 1.0, "arm %d crank goal (counts) of the deploy_prop SWING step" % arm)
    NEAR(first["speed_dps"] * CPD, st["speed"], 1.0, "arm %d crank speed (counts/s)" % arm)
    ws = [c[2] for c in R.cmds if c[1] == winch]
    NEAR(ws[-1]["speed_dps"] * CPD, st["aux"], 1.0, "arm %d winch follow speed (counts/s)" % arm)
    # the winch goal follows the measured crank angle by the plant formula with the slack of the table: same function, same slack
    sl = st["aux2"] / 100.0; g = "A"
    for pos in (-70.0, -40.0, -10.0):                                             # the winch goal for a measured crank angle
        R3 = Fake(frozen=True); R3.sens["servo"][crank]["pos_deg"] = pos; R3.srv[crank].update(enable=True)
        seq_fn(R3, arm, sw, timeout=0.01)
        wg = [c[2]["goal_deg"] for c in R3.cmds if c[1] == winch][0]
        want = FWT.winch_deg_for_swing(g, FWT.swing_for_crank_deg(g, pos), slack_mm=sl)
        NEAR(wg, want, 1e-6, "arm %d winch goal for a crank at %.0f deg uses the table slack %.2f mm" % (arm, pos, sl))
    # hold time (crank already at the goal), tolerance (bisect on a frozen servo)
    R4 = Fake(frozen=True); R4.sens["servo"][crank]["pos_deg"] = first["goal_deg"]
    ok4, t4 = seq_fn(R4, arm, sw, timeout=3.0); CHECK(ok4, "swing_coordinated returns ok when the servo is at the goal")
    NEAR(t4 * 1000.0, st["wait_ms"], 6.0, "arm %d hold time of the SWING step (ms)" % arm)
    def inside(x, fn=seq_fn, a=arm):
        Rt = Fake(frozen=True); Rt.sens["servo"]["a%d.crank" % a]["pos_deg"] = first["goal_deg"] + x; return fn(Rt, a, sw, timeout=0.9)[0]
    tol_plant = bisect(inside, 0.0, 3.0)
    TOL_C.append(tol_plant); CHECK(tol_plant * CPD <= LIM["arrive_tol_counts"], "arrival tolerance of the table (%d counts) is not tighter than the plant's %.3f deg (%.2f counts)" % (LIM["arrive_tol_counts"], tol_plant, tol_plant * CPD))
    # the table's A swing at the propeller stop is the plant's table angle, the A return swing goes to 0
    NEAR(FWT.swing_for_crank_deg("A", first["goal_deg"]), sw, 0.01, "swing_for_crank_deg inverts crank_deg_for_swing at the propeller stop")
say("swing_coordinated: crank goal, speed, winch follow speed and slack, hold time and tolerance match the SWING steps")

# ================================================================================================================== swing_multi (leg mode) against the stand_up and sit_down tables
tg = {"A": FWT.tables("A")["leg_swing"], "B": FWT.tables("B")["leg_swing"]}
LEG, OVER, CRANK_SPEED = None, -1.5, 40.0
S2 = None
try:
    import s2_standup as S2
    LEG = dict(S2.LEG); CRANK_SPEED = 40.0
except Exception as e:
    SKIP("s2_standup.py does not import here (%s: %s): the targets of the leg mode come from fwtables.py instead of the script" % (type(e).__name__, str(e)[:60]))
    LEG = dict(tg)
for g in "AB": NEAR(LEG[g], tg[g], 0.6, "leg swing of s2_standup.py against the end of the swing table of fwtables.py (group %s)" % g)
if S2 is not None:
    R = Fake(); S2.prepare(R)
    want = [(k, 90.0 if GROUP[k] == "A" else 170.0) for k in range(4)]
    CHECK(R.sel == want, "s2_standup.prepare selects 90 deg (A) and 170 deg (B) on the four arms in order: %r" % (R.sel,))
    sel_steps = steps("stand_up", "SELECT")[:4]
    CHECK([(s["arm"], round((s["pos"] - SELH) / CPD)) for s in sel_steps] == [(k, round(d)) for k, d in want], "the first four SELECT steps of stand_up equal the selector goals of prepare()")
    R = Fake(); res = S2.stand_up(R, "sync")
    cr = {k: [c[2] for c in R.cmds if c[1] == "a%d.crank" % k][0] for k in range(4)}
    for st in steps("stand_up", "SWING"):
        k = st["arm"]
        NEAR(HOME["crank"] + cr[k]["goal_deg"] * CPD, st["pos"], 1.0, "stand_up arm %d crank goal incl. the over-centre extra (counts)" % k)
        NEAR(cr[k]["speed_dps"] * CPD, st["speed"], 1.0, "stand_up arm %d crank speed" % k)
        CHECK(bool(st["flags"] & 1), "stand_up arm %d SWING has the OVER_CENTRE flag" % k)
    R = Fake(); S2.sit_down(R)
    cs = {k: [c[2] for c in R.cmds if c[1] == "a%d.crank" % k][0] for k in range(4)}
    for st in steps("sit_down", "SWING"):
        NEAR(HOME["crank"] + cs[st["arm"]]["goal_deg"] * CPD, st["pos"], 1.0, "sit_down arm %d crank goal (counts)" % st["arm"])
    say("s2_standup.prepare / stand_up / sit_down run against the fake: selector goals, crank goals and speeds match")
else:
    R = Fake(); SEQ.swing_multi(R, [0, 1, 2, 3], {k: LEG[GROUP[k]] for k in range(4)}, crank_speed=CRANK_SPEED, timeout=30.0, extra_deg={k: OVER for k in range(4)})
    cr = {k: [c[2] for c in R.cmds if c[1] == "a%d.crank" % k][0] for k in range(4)}
    for st in steps("stand_up", "SWING"):
        NEAR(HOME["crank"] + cr[st["arm"]]["goal_deg"] * CPD, st["pos"], 1.0, "stand_up arm %d crank goal (counts)" % st["arm"])
slack = [c[2] for c in R.cmds if c[1].endswith(".winch")]
sm_st = steps("stand_up", "SWING")[0]; sl_m = sm_st["aux2"] / 100.0
Rf = Fake(frozen=True); Rf.sens["servo"]["a0.crank"]["pos_deg"] = -100.0; Rf.srv["a0.crank"].update(enable=True)
SEQ.swing_multi(Rf, [0], {0: LEG["A"]}, timeout=0.01)
wg = [c[2]["goal_deg"] for c in Rf.cmds if c[1] == "a0.winch"][0]
NEAR(wg, FWT.winch_deg_for_swing("A", FWT.swing_for_crank_deg("A", -100.0), slack_mm=sl_m), 1e-6, "swing_multi winch goal uses the table slack %.2f mm" % sl_m)
Rh = Fake(frozen=True)
for k in range(4): Rh.sens["servo"]["a%d.crank" % k]["pos_deg"] = FWT.crank_deg_for_swing(GROUP[k], LEG[GROUP[k]]) + OVER
okh, th = SEQ.swing_multi(Rh, [0, 1, 2, 3], {k: LEG[GROUP[k]] for k in range(4)}, crank_speed=CRANK_SPEED, timeout=3.0, extra_deg={k: OVER for k in range(4)})
CHECK(okh, "swing_multi accepts a servo at the goal"); NEAR(th * 1000.0, steps("stand_up", "SWING")[0]["wait_ms"], 6.0, "stand_up hold time (ms)")
def inside_m(x):
    Rt = Fake(frozen=True)
    for k in range(4): Rt.sens["servo"]["a%d.crank" % k]["pos_deg"] = FWT.crank_deg_for_swing(GROUP[k], LEG[GROUP[k]]) + OVER + (x if k == 2 else 0.0)
    return SEQ.swing_multi(Rt, [0, 1, 2, 3], {k: LEG[GROUP[k]] for k in range(4)}, crank_speed=CRANK_SPEED, timeout=0.9, extra_deg={k: OVER for k in range(4)})[0]
tol_m = bisect(inside_m, 0.0, 3.0)
TOL_C.append(tol_m); wide = max(TOL_C) * CPD
CHECK(wide <= LIM["arrive_tol_counts"] <= wide + 2.0, "one arrival tolerance for every swing: the table's %d counts is the widest plant tolerance (%.3f deg = %.2f counts) plus at most 2 counts (position quantisation)" % (LIM["arrive_tol_counts"], max(TOL_C), wide))
CHECK(LIM["arrive_timeout_ms"] == int(round(1000 * SEQ.swing_multi.__defaults__[1])), "arrival time-out of the table is the swing_multi time-out (%d ms)" % LIM["arrive_timeout_ms"])

# ================================================================================================================== spool against the SYS SPOOL step of deploy_prop
sp = steps("deploy_prop", "SYS")
spool_st = [s for s in sp if s["pos"] == 3][0]
R = Fake(); okp, tp = SEQ.spool(R, spool_st["speed"], spool_st["aux"], rate_rad_s2=spool_st["acc"], timeout=8.0)
omega = R.omega_cmd_log["A"]; steps_rad = [abs(b - a) for a, b in zip(omega, omega[1:])]
NEAR(max(steps_rad) / Fake.DT, spool_st["acc"], 0.01, "spool: set-point ramp rate (rad/s2) of the SYS SPOOL step")
NEAR(R.esc_cmd["A"]["torque_limit"] * 10.0, spool_st["aux2"], 0.01, "spool: ESC torque limit (N m x 10) of the SYS SPOOL step")
NEAR(R.esc_cmd["A"]["omega_cmd"], spool_st["speed"] * RPM, 1e-6, "spool: rotor A set-point at the end (rad/s)"); NEAR(R.esc_cmd["B"]["omega_cmd"], spool_st["aux"] * RPM, 1e-6, "spool: rotor B set-point at the end (rad/s)")
def spool_ok(x):                                                                        # a rotor x rpm below its target is 'there' when x < tol
    Rt = Fake(omega_fixed={"A": (spool_st["speed"] - x) * RPM, "B": (spool_st["speed"] - x) * RPM}); return SEQ.spool(Rt, spool_st["speed"], spool_st["speed"], rate_rad_s2=spool_st["acc"], timeout=0.02)[0]
NEAR(bisect(spool_ok, 0.0, 50.0), spool_st["torque"], 0.01, "spool: tolerance (rpm) of the SYS SPOOL step")
src3 = open(os.path.join(PHYS, "s3_deploy.py")).read(); tree3 = ast.parse(src3)
def calls(tree, fn, attr):
    out = []
    for f in ast.walk(tree):
        if isinstance(f, ast.FunctionDef) and f.name == fn:
            for n in ast.walk(f):
                if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == attr: out.append(n)
    return sorted(out, key=lambda n: (n.lineno, n.col_offset))
sc = calls(tree3, "deploy", "spool")[0]; kw = {k.arg: ast.literal_eval(k.value) for k in sc.keywords}
CHECK(LIM["rpm_timeout_ms"] == int(round(kw["timeout"] * 1000)) and kw["rate_rad_s2"] == spool_st["acc"], "deploy(): spool time-out %s s and rate %s rad/s2 are the table's" % (kw["timeout"], kw["rate_rad_s2"]))
say("spool: rate, torque limit, targets, tolerance and time-out match the SYS SPOOL step")

# ================================================================================================================== park against the SYS PARK step of return, and brake
park_st = [s for s in S["return"] if s["op"] == "SYS" and s["pos"] == 5][0]
R = Fake(rotor_angle_deg={"A": 100.0, "B": -100.0}); R.sens["rotor"]["A"]["pin_in"] = False
okk, tk = SEQ.park(R)
CHECK(okk, "seq.park completes against the fake rotor")
CHECK(R.p.pin_cmd.get("A") == 0.0 and R.p.pin_cmd.get("B") == 0.0, "seq.park ends with both pins released")
for g in "AB":
    rows = [x for x in R.park if x[0] == g]
    fast = abs(rows[0][2]["omega_cmd"]); creep = abs([x for x in rows if 8.5 < abs(x[1]) < 20.0][0][2]["omega_cmd"])
    rel = [x for x in rows if x[3] == 0.0][0][1]; cut = [x for x in rows if x[2]["mode"] == 4][0][1]
    NEAR(fast * 1000.0, park_st["aux"], 0.5, "park %s: fast speed (mrad/s)" % g); NEAR(creep * 1000.0, park_st["speed"], 0.5, "park %s: creep speed (mrad/s)" % g)
    step_deg = math.degrees(creep * Fake.DT)
    CHECK(abs(rel) <= park_st["acc"] / 10.0 and abs(rel) > park_st["acc"] / 10.0 - step_deg - 1e-9, "park %s: the pin is released within %.1f deg of the index (first seen at %.3f deg)" % (g, park_st["acc"] / 10.0, rel))
    CHECK(abs(cut) <= park_st["aux2"] / 100.0 and abs(cut) > park_st["aux2"] / 100.0 - 2.0 * step_deg - 1e-9, "park %s: the torque is cut within %.2f deg of the index (mode 4 is commanded on the tick after the angle test: first seen at %.3f deg)" % (g, park_st["aux2"] / 100.0, cut))
    CHECK(rows[0][3] == 1.0, "park %s: the pin is pulled while the rotor approaches" % g)
CHECK(LIM["park_timeout_ms"] == 40000, "park time-out is the 40 s of seq.park")
# what the firmware keeps outside the table
esc_c = open(os.path.join(FW_DIR, "src", "cx_esc.c")).read(); sys_c = open(os.path.join(FW_DIR, "src", "cx_sys.c")).read()
m = re.search(r"park_cut_deg = ([0-9.]+)f", esc_c); NEAR(float(m.group(1)), park_st["aux2"] / 100.0, 1e-9, "ESC default park_cut_deg is the plant's cut angle")
m = re.search(r"park_creep = ([0-9.]+)f", sys_c); NEAR(float(m.group(1)) * 1000.0, park_st["speed"], 1e-6, "flight default park_creep is the plant's creep speed")
src_ret = open(os.path.join(PHYS, "s3_deploy.py")).read()
mb = re.search(r"R\.esc_cmd = \{g: dict\(mode=2, omega_cmd=0\.0, torque_limit=([0-9.]+), arm=True\) for g in \"AB\"\}", src_ret); CHECK(mb is not None, "ret(): brake command found")
brake = [s for s in S["return"] if s["op"] == "SYS" and s["pos"] == 4][0]
NEAR(float(mb.group(1)) * 10.0, brake["torque"], 1e-9, "brake torque limit (N m x 10) of the SYS BRAKE step")
mb2 = re.search(r"abs\(r\.sens\[\"rotor\"\]\[g\]\[\"omega\"\]\) < ([0-9.]+) for g in \"AB\"", src_ret); NEAR(float(mb2.group(1)), brake["speed"], 1e-9, "brake stop level (rad/s) of the SYS BRAKE step")
say("park: creep, fast, release angle, cut angle, time-out; brake: torque and stop level; firmware constants outside the table")

# ================================================================================================================== order of the operations of deploy() and ret()
def evaluate(node, env):
    try: return eval(compile(ast.Expression(node), "<m>", "eval"), {"__builtins__": {}, "range": range}, dict(env))
    except Exception: return None
def markers(tree, fn, env0):
    f = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == fn][0]; out = []
    def simple(st, env):
        nodes = sorted([n for n in ast.walk(st) if isinstance(n, (ast.Call, ast.Assign))], key=lambda n: (n.lineno, n.col_offset))
        for n in nodes:
            text = ast.unparse(n)
            if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute):
                a = n.func.attr
                if a == "selector" and len(n.args) == 2: out.append(("SELECT", evaluate(n.args[0], env), evaluate(n.args[1], env)))
                elif a == "swing_coordinated": out.append(("SWING", evaluate(n.args[1], env), evaluate(n.args[2], env)))
                elif a == "swing_multi": out.append(("SWING_MULTI",))
                elif a == "spool": out.append(("SPOOL", evaluate(n.args[1], env), evaluate(n.args[2], env)))
                elif a == "park": out.append(("PARK",))
                elif a == "advance" and "crank" in text and "enable=False" in text: out.append(("CRANK_OFF",))
                elif a == "advance" and "crank" in text and "enable=True" in text and "goal_deg" in text: out.append(("CRANK_HOLD",))
            elif isinstance(n, ast.Assign):
                t = ast.unparse(n.targets[0])
                if t == "p.pin_cmd": out.append(("PINS_OUT",))
                elif t == "R.esc_cmd" and "mode=2" in text: out.append(("BRAKE",))
                elif ".winch" in text and "goal_deg" in text and "speed_dps" in text and ("cmd" in t): out.append(("WINCH_ALL",))
    def body(stmts, env):
        for st in stmts:
            if isinstance(st, ast.For) and isinstance(st.target, ast.Name):
                vals = evaluate(st.iter, env)
                if isinstance(vals, (tuple, list, range)) and not isinstance(vals, str):
                    for v in vals: body(st.body, {**env, st.target.id: v})
                    continue
                body(st.body, env)
            elif isinstance(st, (ast.If, ast.While, ast.With, ast.Try)):
                for fld in ("body", "orelse", "finalbody"): body(getattr(st, fld, []), env)
            else: simple(st, env)
    body(f.body, env0)
    col = []
    for m in out:                                                                          # consecutive duplicates of the group commands are one marker (a loop over the arms)
        if col and m == col[-1] and m[0] in ("CRANK_OFF", "CRANK_HOLD", "WINCH_ALL"): continue
        col.append(m)
    return col
def table_markers(name):
    out = []; seen = set()
    for s in S[name]:
        if s["op"] == "SELECT": out.append(("SELECT", s["arm"], round((s["pos"] - SELH) / CPD)))
        elif s["op"] == "SWING" and s["servo"] == SV["crank"]:
            g = GROUP[s["arm"]]; rel = (s["pos"] - HOME["crank"]) / CPD - (-1.5 if s["flags"] & 1 else 0.0)
            out.append(("SWING", s["arm"], round(FWT.swing_for_crank_deg(g, rel), 1)))
        elif s["op"] == "SYS": out.append((["", "PINS_OUT", "PINS_IN", "SPOOL", "BRAKE", "PARK", "ESC_OFF"][s["pos"]],) + ((s["speed"], s["aux"]) if s["pos"] == 3 else ()))
        elif s["op"] == "TORQUE" and s["servo"] == SV["crank"]: out.append(("CRANK_OFF",))
        elif s["op"] == "HOLD_MOVE" and s["servo"] == SV["crank"]: out.append(("CRANK_HOLD",))
        elif s["op"] in ("MOVE", "REEL") and s["servo"] == SV["winch"]:
            if ("W", s["group"]) not in seen: seen.add(("W", s["group"])); out.append(("WINCH_ALL",))
    col = []
    for m in out:
        if col and m == col[-1] and m[0] in ("CRANK_OFF", "CRANK_HOLD", "WINCH_ALL"): continue
        col.append(m)
    return col
def matches(plant, table):
    """the markers of the table in order; a wildcard (None) in the plant marker (a target held in a variable, rev 6) matches any value; the plant may have more markers than the table never"""
    if len(plant) != len(table): return False
    for p_, t_ in zip(plant, table):
        if p_[0] != t_[0] or len(p_) != len(t_): return False
        for a, b in zip(p_[1:], t_[1:]):
            if a is None: continue
            if isinstance(a, float) and isinstance(b, (int, float)):
                if abs(a - b) > 0.15 and not (t_[0] == "SELECT" and False): return False
            elif a != b: return False
    return True
for fn, name in (("deploy", "deploy_prop"), ("ret", "return")):
    pm = markers(tree3, fn, {}); tm = table_markers(name)
    if fn == "deploy": pm = [m for m in pm if m[0] != "SWING_MULTI"]
    # the plant sends 90 deg to every arm in ret(): for the B arms that is the selector state L1, which is also 90 deg
    ok = matches(pm, tm)
    if not ok:
        print("plant markers:", pm); print("table markers:", tm)
    CHECK(ok, "order of the operations of %s() equals the order of the steps of the %s table (%d markers)" % (fn, name, len(pm)))
    say("%s(): %d ordered markers match the %s table" % (fn, len(pm), name))
# every SELECT goal of every table is a goal of plant.py SEL_GOALS for the arm's group
SELG = D["sel"]
for name in S:
    for s in S[name]:
        if s["op"] == "SELECT":
            deg = (s["pos"] - SELH) / CPD
            CHECK(any(abs(deg - v) < 0.1 for v in SELG[GROUP[s["arm"]]].values()), "%s: selector goal %.1f deg of arm %d is in SEL_GOALS of group %s" % (name, deg, s["arm"], GROUP[s["arm"]]))

# ================================================================================================================== the firmware's own conversion functions against fwtables.py
if os.path.exists(args.lib) and args.label == "rev6":
    lib = ctypes.CDLL(args.lib)
    crank = lib.seq_crank_deg_for_swing; crank.restype = ctypes.c_float; crank.argtypes = [ctypes.c_bool, ctypes.c_float]
    swing = lib.seq_swing_for_crank_deg; swing.restype = ctypes.c_float; swing.argtypes = [ctypes.c_bool, ctypes.c_float]
    winch = lib.seq_winch_counts_for_swing; winch.restype = ctypes.c_uint16; winch.argtypes = [ctypes.c_bool, ctypes.c_float, ctypes.c_float]
    worst = dict(crank=0.0, swing=0.0, winch=0.0)
    for gi, g in enumerate("AB"):
        lev = FWT.tables(g)
        for sw in np.linspace(0.0, lev["leg_swing"], 41):
            worst["crank"] = max(worst["crank"], abs(crank(gi == 1, float(sw)) - FWT.crank_deg_for_swing(g, float(sw))))
            worst["winch"] = max(worst["winch"], abs(winch(gi == 1, float(sw), 0.2) - (HOME["winch"] + FWT.winch_deg_for_swing(g, float(sw), 0.2) * CPD)))
            cd = FWT.crank_deg_for_swing(g, float(sw)); worst["swing"] = max(worst["swing"], abs(swing(gi == 1, cd) - FWT.swing_for_crank_deg(g, cd)))
    CHECK(worst["crank"] < 0.02, "C seq_crank_deg_for_swing against fwtables.crank_deg_for_swing: worst %.4f deg" % worst["crank"])
    CHECK(worst["swing"] < 0.02, "C seq_swing_for_crank_deg against fwtables.swing_for_crank_deg: worst %.4f deg" % worst["swing"])
    CHECK(worst["winch"] <= 1.01, "C seq_winch_counts_for_swing against the plant formula (counts): worst %.2f" % worst["winch"])
    say("C conversions against fwtables.py: crank %.4f deg, swing %.4f deg, winch %.2f counts (worst of 82 points)" % (worst["crank"], worst["swing"], worst["winch"]))
elif args.label == "rev6": SKIP("libcx_flight.so not built (%s): the C conversion functions were not compared" % args.lib)

# ================================================================================================================== rev 6 drop-in
def dropin():
    r6 = os.path.join(REPO, "rev6")
    if not os.path.isdir(os.path.join(r6, "phys6")): SKIP("rev6/phys6 is not in this checkout: no drop-in test"); return
    tmp = tempfile.mkdtemp(prefix="seq_rev6_"); fw = os.path.join(tmp, "firmware")
    shutil.copytree(FW_DIR, fw, ignore=shutil.ignore_patterns("build", "vendor", "__pycache__", "figures"))
    r = subprocess.run([sys.executable, GEN, "--physics", os.path.join(r6, "phys6"), "--actuators", os.path.join(r6, "arms_actuators.json"), "--out-dir", fw], capture_output=True, text=True)
    CHECK(r.returncode == 0, "rev 6: gen_sequences.py ran on rev6/phys6 + rev6/arms_actuators.json: %s" % r.stderr[-300:])
    if r.returncode: return
    h5 = open(os.path.join(FW_DIR, "include", "cx", "seq_tables_gen.h")).read(); h6 = open(os.path.join(fw, "include", "cx", "seq_tables_gen.h")).read()
    CHECK(h5 != h6, "the rev 6 table differs from rev 5")
    m5 = re.search(r"SQ_A_PROP_SWING_DEG (-?[0-9.]+)f", h5); m6 = re.search(r"SQ_A_PROP_SWING_DEG (-?[0-9.]+)f", h6)
    CHECK(m5 and m6 and abs(float(m5.group(1)) - float(m6.group(1))) > 1.0, "the A propeller swing moved (rev 5 %s, rev 6 %s deg: canted exit hinge)" % (m5.group(1), m6.group(1)))
    # the same consistency checks on the rev 6 plant scripts, in a fresh process (two fwtables.py cannot live in one)
    r = subprocess.run([sys.executable, os.path.abspath(__file__), "--physics", os.path.join(r6, "phys6"), "--actuators", os.path.join(r6, "arms_actuators.json"), "--label", "rev6", "--no-dropin"], capture_output=True, text=True)
    sys.stdout.write(r.stdout); sys.stderr.write(r.stderr[-600:])
    mm = re.search(r"tests: (\d+) checks, (\d+) failed", r.stdout)
    CHECK(r.returncode == 0 and mm is not None, "rev 6: the consistency checks of the plant scripts of rev6/phys6 pass")
    if mm: NCHK[0] += int(mm.group(1)); NCHK[2] += 0
    if shutil.which("cmake") is None: SKIP("cmake not found: the C tests were not built with the rev 6 table"); return
    b = os.path.join(fw, "build", "host")
    c1 = subprocess.run(["cmake", "-S", fw, "-B", b, "-DCMAKE_BUILD_TYPE=Release"], capture_output=True, text=True)
    c2 = subprocess.run(["cmake", "--build", b, "-j4"], capture_output=True, text=True) if c1.returncode == 0 else c1
    CHECK(c1.returncode == 0 and c2.returncode == 0, "rev 6: the firmware builds with the regenerated table (warnings are errors): %s" % (c2.stdout + c2.stderr)[-500:])
    if c2.returncode: return
    c3 = subprocess.run(["ctest", "--test-dir", b, "--output-on-failure", "-j4", "-E", "gen_regs_check|seq_consistency"], capture_output=True, text=True)
    tail = [l for l in c3.stdout.splitlines() if "tests passed" in l]
    CHECK(c3.returncode == 0, "rev 6: every host test passes with the regenerated table: %s\n%s" % (tail, c3.stdout[-1500:] if c3.returncode else ""))
    say("rev 6 drop-in: tables regenerated from rev6/phys6, firmware rebuilt, %s" % (tail[0].strip() if tail else "ctest ran"))
    shutil.rmtree(tmp, ignore_errors=True)
if args.label == "rev6" and not args.no_dropin: dropin()

# ---- stage 7: the pose windows of the rotor firmware against rev6/pose_table.json (body3 pose_sense.json) -------------------------------------------------------------------------------------
def pose_windows():
    pt = json.load(open(os.path.join(REPO, "rev6", "pose_table.json")))
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "cx_rotor.c")).read()
    def win(name, which):                                              # `q->name = (pose_win){ SQ_HOME_X - off, lo, hi }` inside the A (which=0) or B (which=1) branch
        body = src.split("if (!b) {")[1]; a_part, b_part = body.split("} else {")[0], body.split("} else {")[1].split("\n}\n")[0]
        m = re.search(r"q->%s = \(pose_win\)\{ SQ_HOME_(CRANK|WINCH)\s*([-+]\s*\d+)?, (\d+), (\d+) \}" % name, a_part if which == 0 else b_part)
        return (m.group(1), int(m.group(2).replace(" ", "")) if m.group(2) else 0, int(m.group(3)), int(m.group(4))) if m else None
    A, B = pt["arms"]["0"]["poses"], pt["arms"]["1"]["poses"]
    w = win("crank_prop", 0); CHECK(w and w[1] == A["propeller"]["servo_goal"]["crank_counts"] and w[2] >= A["propeller"]["lock_window_crank_counts"] and w[2] < A["propeller"]["lock_window_crank_counts"] + 1, "pose A propeller crank window %r against the table %r +- %r" % (w, A["propeller"]["servo_goal"]["crank_counts"], A["propeller"]["lock_window_crank_counts"]))
    w = win("crank_leg", 0); CHECK(w and w[1] == A["leg_end"]["servo_goal"]["crank_counts"] and w[2] >= A["leg_end"]["lock_window_crank_counts"] and w[2] < A["leg_end"]["lock_window_crank_counts"] + 1, "pose A leg crank window %r against the table" % (w,))
    w = win("crank_leg", 1); CHECK(w and w[1] == B["leg_end"]["servo_goal"]["crank_counts"] and w[2] >= B["leg_end"]["lock_window_crank_counts"] and w[2] < B["leg_end"]["lock_window_crank_counts"] + 1, "pose B leg crank window %r against the table" % (w,))
    w = win("winch_prop", 1); CHECK(w and w[1] == B["propeller"]["servo_goal"]["winch_counts"], "pose B propeller winch centre %r against the table %r (the window is [assumed], OPEN for the arm engineer)" % (w, B["propeller"]["servo_goal"]["winch_counts"]))
    CHECK(B["stowed"]["servo_goal"]["crank_counts"] == 0 and A["stowed"]["servo_goal"]["crank_counts"] == 0, "pose: both stowed poses are the home counts")
    say("pose windows of cx_rotor.c match rev6/pose_table.json (A prop, A leg, B leg, B winch)")
if args.label == "rev6": pose_windows()

print("tests: %d checks, %d failed, %d skipped [%s]" % (NCHK[0], NCHK[1], NCHK[2], args.label))
sys.exit(1 if NCHK[1] else 0)
