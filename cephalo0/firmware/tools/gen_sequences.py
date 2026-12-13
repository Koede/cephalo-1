#!/usr/bin/env python3
"""Generate the arm and system sequence tables of the Cephalo-0 flight firmware from the plant that was simulated.

  python3 tools/gen_sequences.py                       write include/cx/seq_tables_gen.h and src/seq_tables_gen.c
  python3 tools/gen_sequences.py --check               regenerate in memory and compare with the files on disk (exit 1 on a difference)
  python3 tools/gen_sequences.py --physics DIR --actuators FILE --out-dir DIR     use another physics folder or another arms_actuators.json (a rev 6 table drops in)
  python3 tools/gen_sequences.py --dump-json FILE      also write the table content as JSON (used by tests/test_seq_consistency.py)

Inputs (read only):
  physics/seq.py          the command sequences of the plant: swing_coordinated, swing_multi, spool, park.  The default arguments and the numbers in the bodies are read with ast, with their line numbers.
  physics/fwtables.py     crank angle <-> swing tables of the arm linkage, winch lever (imported, it needs numpy only)
  physics/s3_deploy.py    deploy() and ret(): order of the steps, payout (PAY), spool 200 rpm, winch speed 115 dps (read with ast)
  physics/s2_standup.py   prepare(), stand_up(), sit_down(): leg angles (LEG), over-centre -1.5 deg, crank speed 40 dps
  physics/s7_faults.py    the detection rules of the fault tests (docstring; numbers are checked to be present)
  physics/plant.py        selector goals SEL_GOALS, the servo register defaults (acc 2000 dps2, torque 100 %), COUNT_DEG
  rev6/arms_actuators.json  stall currents, torques, travel, position resolution of the six servos per arm

Everything that is not in these files is marked [assumed] or [recall] in the output comments.  Servo register scaling (speed in counts/s, ACC in 100 counts/s2, torque in permille) is [recall] of the
Feetech STS documentation: no datasheet was read.  The home counts (where the stowed pose sits in the servo's 0 to 4095 turn) are [assumed]: the real values come from assembly and a bench calibration."""
import os, sys, ast, json, math, hashlib, argparse, re

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.abspath(os.path.join(HERE, ".."))
REPO = os.path.abspath(os.path.join(FW, ".."))

ap = argparse.ArgumentParser()
ap.add_argument("--physics", default=os.path.join(REPO, "physics"))
ap.add_argument("--actuators", default=os.path.join(REPO, "rev6", "arms_actuators.json"))      # stage 7: rev 6 (physics/ is on the rev 6 arms)
ap.add_argument("--out-dir", default=FW)
ap.add_argument("--check", action="store_true")
ap.add_argument("--dump-json", default=None)
args = ap.parse_args()
PHYS = os.path.abspath(args.physics)

# ----------------------------------------------------------------------------------------------------------------- sources
def read(p): return open(p, encoding="utf-8").read()
SRC = {n: read(os.path.join(PHYS, n)) for n in ("seq.py", "s3_deploy.py", "s2_standup.py", "s7_faults.py", "plant.py", "fwtables.py")}
ACT_TEXT = read(args.actuators); ACT = json.loads(ACT_TEXT)
TREE = {n: ast.parse(t) for n, t in SRC.items()}

def func(tree, name):
    for n in ast.walk(tree):
        if isinstance(n, ast.FunctionDef) and n.name == name: return n
    raise KeyError(name)
def defaults(fn):
    a = fn.args; names = [x.arg for x in a.args]; out = {}
    for nm, d in zip(names[len(names) - len(a.defaults):], a.defaults): out[nm] = ast.literal_eval(d)
    return out
def module_consts(tree):
    out = {}
    for n in tree.body:
        if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name):
            try: out[n.targets[0].id] = ast.literal_eval(n.value)
            except Exception:
                try: out[n.targets[0].id] = eval(compile(ast.Expression(n.value), "<const>", "eval"), {"__builtins__": {}, "math": math})   # arithmetic on literals and math only
                except Exception: pass
    return out
def line_of(name, fn, key, value):
    """line number in `name` of the first keyword or default `key` = value inside function fn (for provenance)"""
    for n in ast.walk(func(TREE[name], fn)):
        if isinstance(n, ast.keyword) and n.arg == key:
            try:
                if ast.literal_eval(n.value) == value: return n.value.lineno
            except Exception: pass
    return func(TREE[name], fn).lineno

SEQ = {f: defaults(func(TREE["seq.py"], f)) for f in ("swing_coordinated", "spool", "park", "swing_multi")}
def kw_consts(name, fn, call_suffix):
    """keyword constants of every call to *.call_suffix inside function fn, in source order"""
    out = []
    for n in ast.walk(func(TREE[name], fn)):
        if isinstance(n, ast.Call):
            f = n.func; nm = f.attr if isinstance(f, ast.Attribute) else getattr(f, "id", "")
            if nm == call_suffix:
                kw = {}
                for k in n.keywords:
                    try: kw[k.arg] = ast.literal_eval(k.value)
                    except Exception: pass
                pos = []
                for a in n.args:
                    try: pos.append(ast.literal_eval(a))
                    except Exception: pos.append(None)
                out.append(dict(line=n.lineno, kw=kw, pos=pos))
    return sorted(out, key=lambda c: c["line"])
S3 = module_consts(TREE["s3_deploy.py"]); S2 = module_consts(TREE["s2_standup.py"]); PL = module_consts(TREE["plant.py"])
WINCH_FOLLOW_DPS = None
for n in ast.walk(func(TREE["seq.py"], "swing_coordinated")):
    if isinstance(n, ast.keyword) and n.arg == "speed_dps":
        try: WINCH_FOLLOW_DPS = ast.literal_eval(n.value); WINCH_FOLLOW_LINE = n.value.lineno
        except Exception: pass
assert WINCH_FOLLOW_DPS == 240.0, "seq.py: the winch follow speed (240 dps) was not found where the generator expects it"
SLACK_MM = SEQ["swing_multi"]["slack_mm"]
PAY = S3["PAY"]; MM_DEG = S3["MM_DEG"]
SEL = PL["SEL_GOALS"]
dep_spool = kw_consts("s3_deploy.py", "deploy", "spool")[0]; dep_pay = [c for c in kw_consts("s3_deploy.py", "deploy", "dict") if c["kw"].get("speed_dps") == 115.0][0]
PAY_SPEED_DPS = dep_pay["kw"]["speed_dps"]
SPOOL_DEPLOY = dict(rpm=dep_spool["pos"][1], rate=dep_spool["kw"]["rate_rad_s2"], timeout=dep_spool["kw"]["timeout"])
RET_REEL_DPS = [c for c in kw_consts("s3_deploy.py", "ret", "dict") if c["kw"].get("speed_dps") == 115.0][0]["kw"]["speed_dps"]
OVER = [c for c in kw_consts("s2_standup.py", "stand_up", "swing_multi")][0]
STAND_SPEED = func(TREE["s2_standup.py"], "stand_up").args.defaults[0].value if False else defaults(func(TREE["s2_standup.py"], "stand_up"))["crank_speed"]
OVER_DEG = -1.5
for n in ast.walk(func(TREE["s2_standup.py"], "stand_up")):
    if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "over" for t in n.targets):
        OVER_DEG = ast.literal_eval(n.value.value) if isinstance(n.value, ast.DictComp) else OVER_DEG
S7DOC = ast.get_docstring(TREE["s7_faults.py"])
for must in ("below 0.05 A", "more than 5 deg", "within 0.1 s", "x > 2 mm", "within 0.3 s", "10 % below", "within 0.2 s", "under 5 rpm within 20 s"):
    assert must in S7DOC, "s7_faults.py docstring no longer contains %r: the fault table must be re-read" % must

# ----------------------------------------------------------------------------------------------------------------- servo data from arms_actuators.json
act = {a["id"]: a for a in ACT["actuators"]}
def by(arm, role):
    for a in ACT["actuators"]:
        if a["arm"] == arm and a["id"].endswith(role): return a
    raise KeyError((arm, role))
W, C, K = by(0, "_W"), by(0, "_SL"), by(0, "_LK")
SERVO = {r: dict(model=a["model"], stall_Nm=a["stall_torque_Nm"], stall_A=a["stall_current_A"], noload_A=a["no_load_current_A"], res_deg=a["position_resolution_deg"], supply_V=a["supply_V"])
         for r, a in (("winch", W), ("crank", C), ("sel", K))}
CORD_TRAVEL = {g: [a["cord_travel_mm"] for a in ACT["actuators"] if a["group"] == g and a["id"].endswith("_W")][0] for g in "AB"}
COUNTS_PER_DEG = 4096.0 / 360.0                 # [repo] position_resolution_deg 0.087890625 = 360/4096 for the STS servos and, in the repo file, for the SCS0009 too (D3)
assert abs(SERVO["winch"]["res_deg"] - 360.0 / 4096.0) < 1e-9 and abs(SERVO["crank"]["res_deg"] - 360.0 / 4096.0) < 1e-9
GROUP = {k: ("A" if k in (0, 2) else "B") for k in range(4)}             # arms 0, 2 on rotor A (group A, cap); arms 1, 3 on rotor B (group B, band)  [repo arms_actuators.json]
for a in ACT["actuators"]: assert GROUP[a["arm"]] == a["group"]

# ----------------------------------------------------------------------------------------------------------------- the linkage tables
sys.path.insert(0, PHYS)
import fwtables as FWT
TAB = {g: FWT.tables(g) for g in "AB"}
# leg-mode swing of the exit hinge.  rev 5: a literal in s2_standup.py (LEG = {"A": -134.0, "B": -156.0}).  rev 6: computed from rev6_joints.EXIT_ANGLE (not a literal), so the end of the swing table of fwtables.tables() is used;
# in rev 5 the two are asserted to be the same number, which is what makes the fall-back safe.
LEG_FW = {g: round(float(TAB[g]["leg_swing"]), 3) for g in "AB"}
if "LEG" in S2:
    LEG = S2["LEG"]; LEG_FROM = "s2_standup.py LEG"
    for g in "AB": assert abs(LEG[g] - LEG_FW[g]) < 0.01, "s2_standup.py LEG[%s] = %s but fwtables leg_swing = %s" % (g, LEG[g], LEG_FW[g])
else:
    LEG = LEG_FW; LEG_FROM = "fwtables.py leg_swing (s2_standup.py computes LEG from rev6_joints.EXIT_ANGLE, not a literal)"
HOME = dict(crank=2400, winch=300)                                         # [assumed] counts of the stowed pose: crank sweeps to -2055 counts (B, 180.6 deg), winch pays out up to +2941 counts (45 mm)
for g in "AB":
    assert HOME["crank"] + FWT.crank_deg_for_swing(g, TAB[g]["leg_swing"]) * COUNTS_PER_DEG >= 0
assert HOME["winch"] + CORD_TRAVEL["A"] / 0.0153 <= 4095       # [repo] travel at the rounded value: a conservative bound
SEL_HOME = 256                                                              # [assumed] selector home in the 4096 count scale (the 1024 count scale of CX_SCS0009_RES_WEB uses SEL_HOME / 4)
CRANK_ACC = int(round(PL.get("ACC_DEFAULT", 2000.0) / (360.0 / 4096.0) / 100.0)) if False else int(round(2000.0 / (360.0 / 4096.0) / 100.0))   # plant Servo.acc default 2000 dps2 -> ACC register in 100 counts/s2 [recall]
assert re.search(r"self\.acc = 2000\.0", SRC["plant.py"]), "plant.py servo acc default changed"
TORQUE_PERMILLE = 1000 if re.search(r"self\.torque_frac = 1\.0", SRC["plant.py"]) else None
assert TORQUE_PERMILLE == 1000
# stage 7, D1/D5: torque limits of the board engineer (electronics/design2/hw_interface_power_v3.json answers D5, torque limits of body3 rev 6.1): crank 3.9 N m, winch 0.60 N m.  Permille of the stall torque.
# The selector (SCS0009) stays at 100 percent; it is on the 6 V branch and does not count in the 12 V budget.
TQ = dict(sel=1000, crank=int(round(3.9 / SERVO["crank"]["stall_Nm"] * 1000)), winch=int(round(0.60 / SERVO["winch"]["stall_Nm"] * 1000)))

def c_counts(deg, home): return int(round(home + deg * COUNTS_PER_DEG))
def dps_to_cps(dps): return int(round(dps * COUNTS_PER_DEG))
def sel_deg(g, name): return SEL[g][name]

# ----------------------------------------------------------------------------------------------------------------- vocabulary
OPS = ["END", "MOVE", "SELECT", "SWING", "TORQUE", "WAIT", "SYS", "HOLD_MOVE", "REEL"]
SYS = ["NONE", "PINS_OUT", "PINS_IN", "SPOOL", "BRAKE", "PARK", "ESC_OFF"]
SV = {"winch": 1, "crank": 2, "sel": 3}
GUARDS = ["NONE", "LOCK_STOW_CLEAR", "LOCK_PROP_SET", "LOCK_STOW_SET", "LOCK_LEG_SET", "RPM_DEPLOY", "RPM_STOPPED", "PARKED", "ARRIVED"]
MONS = {"LOAD": 1, "DEAD": 2, "TEMP": 4, "VIN": 8, "VOLT": 16, "WINDING": 32}
FLAGS = {"OVER_CENTRE": 1, "DELEGATED": 2, "HOLD_CURRENT": 4, "FOLLOW_CRANK": 8}
class Seq:
    def __init__(s, name, src): s.name, s.src, s.steps = name, src, []
    def add(s, op, arm=255, servo=0, group=0, pos=0, speed=0, acc=0, torque=0, wait_ms=0, guard="NONE", mon=0, flags=0, aux=0, aux2=0, load_max=0, load_max2=0, why="", line=0):
        s.steps.append(dict(op=op, arm=arm, servo=servo, group=group, pos=pos, speed=speed, acc=acc, torque=torque, wait_ms=wait_ms, guard=guard, mon=mon, flags=flags, aux=aux, aux2=aux2, load_max=load_max, load_max2=load_max2, why=why, line=line))
seqs = []
gid = [0]
def G(): gid[0] += 1; return gid[0]
LEG_LOADS = (800, 800)      # s2_standup.py P2: crank torque below 80 % of the STS3250 stall (3.9 of 4.9 N m) and winch force below 80 % of the STS3215 stall (235 of 294 N) [sim criterion].  The return swing uses it too (A exit hinge back to stowed under the blade weight)
MON_BIG = MONS["LOAD"] | MONS["DEAD"] | MONS["TEMP"] | MONS["VIN"] | MONS["VOLT"]
MON_SEL = MONS["DEAD"] | MONS["TEMP"] | MONS["VIN"]
SEL_WAIT = 150                                                                  # ms: R.selector() advances 0.15 s after the goal is reached  [repo physics/scen_common.py selector]

def sel_step(S, k, name, guard, line, group=None):
    g = GROUP[k]
    if name == "retract" and g == "B": name = "L1"          # the return sequence sends 90 deg to every arm: for the B arms that is bolt L1 (s3_deploy.py ret())
    deg = sel_deg(g, name)
    S.add("SELECT", arm=k, servo=SV["sel"], group=group or G(), pos=c_counts(deg, SEL_HOME), speed=0, acc=0, torque=TQ["sel"], wait_ms=SEL_WAIT, guard=guard, mon=MON_SEL,
          why="R.selector(%d, %.0f): group %s %s [repo plant.py SEL_GOALS]" % (k, deg, g, name), line=line)

def swing_step(S, k, swing_deg, group, speed_dps, guard="NONE", line=0, extra_deg=0.0, hold_ms=500, tol_deg=0.35, loads=None):
    g = GROUP[k]; goal = FWT.crank_deg_for_swing(g, swing_deg) + extra_deg
    S.add("SWING", arm=k, servo=SV["crank"], group=group, pos=c_counts(goal, HOME["crank"]), speed=dps_to_cps(speed_dps), acc=CRANK_ACC, torque=TQ["crank"], wait_ms=hold_ms,
          guard=guard, mon=MON_BIG, flags=FLAGS["FOLLOW_CRANK"] | (FLAGS["OVER_CENTRE"] if extra_deg else 0), aux=dps_to_cps(WINCH_FOLLOW_DPS), aux2=int(round(SLACK_MM * 100)), load_max=(loads or (400, 272))[0], load_max2=(loads or (400, 272))[1],
          why="seq.swing: crank goal %.3f deg for a swing of %.1f deg at %.0f dps, winch follows the measured crank at %.0f dps with %.1f mm slack [sim seq.py:%d]" % (goal, swing_deg, speed_dps, WINCH_FOLLOW_DPS, SLACK_MM, WINCH_FOLLOW_LINE), line=line)

# ---- deploy-prop: s3_deploy.deploy()  (stand-alone order of the plant)
D = Seq("deploy_prop", "physics/s3_deploy.py deploy()"); seqs.append(D)
sw = SEQ["swing_coordinated"]; sel_calls = kw_consts("s3_deploy.py", "deploy", "selector")
for k in (0, 2):
    sel_step(D, k, "retract", "LOCK_STOW_CLEAR", func(TREE["s3_deploy.py"], "deploy").lineno)
    swing_step(D, k, TAB["A"]["prop_swing"], G(), sw["crank_speed"], guard="ARRIVED", line=line_of("seq.py", "swing_coordinated", "crank_speed", 40.0), hold_ms=int(sw["hold"] * 1000), tol_deg=sw["tol"])
    sel_step(D, k, "locked", "LOCK_PROP_SET", 0)
    D.add("TORQUE", arm=k, servo=SV["crank"], group=G(), pos=0, wait_ms=400, why="R.advance(0.4, servo crank enable False): the crank servo is released after the bolt is in [sim s3_deploy.py]")
for k in (1, 3): sel_step(D, k, "L1", "LOCK_STOW_CLEAR", 0)
D.add("SYS", group=G(), servo=0, pos=SYS.index("PINS_OUT"), wait_ms=400, why="p.pin_cmd = pull both park pins, R.advance(0.4) [sim s3_deploy.py]")
D.add("SYS", group=G(), pos=SYS.index("SPOOL"), speed=int(SPOOL_DEPLOY["rpm"]), acc=int(SPOOL_DEPLOY["rate"]), aux=int(SPOOL_DEPLOY["rpm"]), aux2=int(round(SEQ["spool"]["torque_limit"] * 10)), torque=int(round(SEQ["spool"]["tol_rpm"])),
      wait_ms=1000, guard="RPM_DEPLOY", mon=MONS["VOLT"] | MONS["WINDING"], why="seq.spool(R, 200, 200, rate 60 rad/s2, tol 8 rpm, torque limit 3.6 N m), R.advance(1.0) [sim s3_deploy.py, seq.py spool defaults]")
pg = G()
for k in range(4):
    g = GROUP[k]
    D.add("MOVE", arm=k, servo=SV["winch"], group=pg, pos=c_counts(PAY[g] * MM_DEG, HOME["winch"]), speed=dps_to_cps(PAY_SPEED_DPS), acc=CRANK_ACC, torque=TQ["winch"], wait_ms=500, guard="ARRIVED", mon=MON_BIG, load_max=800,
          why="payout %.1f mm of cord = %.1f deg at %.0f dps, all four winches in one command [sim s3_deploy.py PAY, MM_DEG]" % (PAY[g], PAY[g] * MM_DEG, PAY_SPEED_DPS))
for k in (1, 3): sel_step(D, k, "locked", "LOCK_PROP_SET", 0)
D.add("END", group=G())

# ---- return: s3_deploy.ret()
R_ = Seq("return", "physics/s3_deploy.py ret()"); seqs.append(R_)
R_.add("SYS", group=G(), pos=SYS.index("BRAKE"), torque=int(round(3.6 * 10)), speed=4, guard="RPM_STOPPED", flags=FLAGS["DELEGATED"], mon=MONS["VOLT"],
       why="ESC brake to < 4 rad/s, torque limit 3.6 N m [sim s3_deploy.py ret()].  Skipped when the ESCs already report stopped or parked (the FSM states SPINDOWN and PARK did it)")
pk = SEQ["park"]
R_.add("SYS", group=G(), pos=SYS.index("PARK"), speed=int(round(pk["creep"] * 1000)), aux=int(round(pk["fast"] * 1000)), acc=int(round(pk["release_deg"] * 10)), aux2=int(round(pk["cut_deg"] * 100)), guard="PARKED", wait_ms=300, flags=FLAGS["DELEGATED"],
       why="seq.park: creep %.2f rad/s, fast %.1f rad/s, release %.0f deg, cut %.2f deg; pins in; then 0.3 s [sim seq.py park defaults]" % (pk["creep"], pk["fast"], pk["release_deg"], pk["cut_deg"]))
for k in (0, 2): R_.add("HOLD_MOVE", arm=k, servo=SV["crank"], group=G(), speed=dps_to_cps(40.0), acc=CRANK_ACC, torque=TQ["crank"], wait_ms=50, flags=FLAGS["HOLD_CURRENT"], why="crank servo takes hold of the exit hinge at its present angle BEFORE the bolt leaves the bore [sim s3_deploy.py ret()]")
for k in range(4): sel_step(R_, k, "retract", "LOCK_STOW_CLEAR" if False else "NONE", 0)
pg = G()
for k in (1, 3): R_.add("MOVE", arm=k, servo=SV["winch"], group=pg, pos=c_counts(0.0, HOME["winch"]), speed=dps_to_cps(RET_REEL_DPS), acc=CRANK_ACC, torque=TQ["winch"], wait_ms=500, guard="ARRIVED", mon=MON_BIG, load_max=800, why="reel-in to home at %.0f dps [sim s3_deploy.py ret()]" % RET_REEL_DPS)
for k in (0, 2): R_.add("REEL", arm=k, servo=SV["winch"], group=pg, speed=dps_to_cps(RET_REEL_DPS), acc=CRANK_ACC, torque=TQ["winch"], wait_ms=500, guard="ARRIVED", mon=MON_BIG, load_max=800, flags=FLAGS["FOLLOW_CRANK"],
       why="reel-in to the cord length of the swing at the MEASURED crank angle: FW.winch_deg_for_swing(swing_for_crank_deg(measured)) [sim s3_deploy.py ret()]")
for k in (0, 2): swing_step(R_, k, 0.0, G(), sw["crank_speed"], guard="ARRIVED", line=0, hold_ms=int(sw["hold"] * 1000), loads=LEG_LOADS)
for k in range(4): sel_step(R_, k, "locked", "LOCK_STOW_SET", 0)
for k in (0, 2): R_.add("TORQUE", arm=k, servo=SV["crank"], group=G(), pos=0, wait_ms=600, why="crank servos off at the end, R.advance(0.6) [sim s3_deploy.py ret()]")
R_.add("END", group=G())

# ---- stand-up / sit-down: s2_standup
def ks4(): return [0, 1, 2, 3]
U = Seq("stand_up", "physics/s2_standup.py prepare() stand_up(sync)"); seqs.append(U)
for k in range(4): sel_step(U, k, "retract" if GROUP[k] == "A" else "L0", "LOCK_STOW_CLEAR", 0)
U.add("WAIT", group=G(), wait_ms=200, why="R.advance(0.2) in prepare() [sim s2_standup.py]")
pg = G(); sm = SEQ["swing_multi"]
for k in ks4(): swing_step(U, k, LEG[GROUP[k]], pg, STAND_SPEED, guard="ARRIVED", line=0, extra_deg=OVER_DEG, hold_ms=int(sm["hold"] * 1000), tol_deg=sm["tol"], loads=LEG_LOADS)
U.add("WAIT", group=G(), wait_ms=1000, guard="LOCK_LEG_SET", mon=MONS["VOLT"], why="R.advance(1.0) before the unpowered hold; the leg-end lock bit must read set [sim s2_standup.py, lock sense assumed]")
for k in ks4():
    for r in ("crank", "winch"): U.add("TORQUE", arm=k, servo=SV[r], group=G() if (k, r) == (0, "crank") else gid[0], pos=0, wait_ms=0, why="all eight big servos off: the over-centre toggle holds the weight (P5 of s2_standup.py)")
U.add("END", group=G())
Dn = Seq("sit_down", "physics/s2_standup.py sit_down()"); seqs.append(Dn)
g0 = G()
for k in ks4():
    for r in ("crank", "winch"): Dn.add("HOLD_MOVE", arm=k, servo=SV[r], group=g0, speed=0, acc=CRANK_ACC, torque=TQ[r], wait_ms=0, flags=FLAGS["HOLD_CURRENT"], why="servos on, goal = present position (sit_down in run_variant) [sim s2_standup.py]")
Dn.add("WAIT", group=G(), wait_ms=300, why="R.advance(0.3) [sim s2_standup.py]")
pg = G()
for k in ks4(): swing_step(Dn, k, 0.0, pg, STAND_SPEED, guard="ARRIVED", line=0, hold_ms=int(sm["hold"] * 1000), loads=LEG_LOADS)
for k in ks4(): sel_step(Dn, k, "locked", "LOCK_STOW_SET", 0)
Dn.add("WAIT", group=G(), wait_ms=600, why="R.advance(0.6) [sim s2_standup.py]")
Dn.add("END", group=G())

# ----------------------------------------------------------------------------------------------------------------- guards and limits
LIM = dict(
    load_crank_permille=int(round(0.40 * 1000)),          # D2 of s3_deploy.py: crank servo torque below 40 % of stall during the swing [sim criterion]
    load_winch_permille=int(round(80.0 / (SERVO["winch"]["stall_Nm"] / 0.010) * 1000)),   # D2: winch cord force below 80 N of 294 N [sim criterion]
    servo_temp_c=70,                                      # [assumed] Feetech STS/SCS thermal protection is about 70 to 80 C [recall]; not in the repo
    vin_min_x10mV=2100,                                   # 21 V: one volt above the rotor board shed level of 20 V (resume 22 V) [assumed, cx_rotor.c]
    dead_err_counts=int(round(5.0 * COUNTS_PER_DEG)),     # s7_faults F1a: goal more than 5 deg away [sim criterion]
    dead_load_permille=20,                                # [assumed] stands in for 'supply current below 0.05 A': the rotor board has the load register, not the current
    dead_ms=100,                                          # s7_faults F1a: within 0.1 s [sim criterion]
    lock_timeout_ms=300,                                  # s7_faults F2a: within 0.3 s of the move [sim criterion]
    lock_clear_timeout_ms=500, rpm_tol=int(SEQ["spool"]["tol_rpm"]), rpm_hold_ms=300, rpm_timeout_ms=int(SPOOL_DEPLOY["timeout"] * 1000), stopped_rad_s_x10=40, stopped_timeout_ms=8000,
    park_timeout_ms=int(pk["timeout"] * 1000), arrive_tol_counts=int(round(0.4 * COUNTS_PER_DEG)) + 1, arrive_timeout_ms=int(SEQ["swing_multi"]["timeout"] * 1000), arrive_settle_speed=4,
    esc_speed_loss_pct=10, esc_speed_loss_ms=200,         # s7_faults F3a: more than 10 % below its command within 0.2 s [sim criterion]
    abort_stop_rad_s_x10=int(round(5 * math.pi / 30 * 10)), abort_stop_ms=20000,   # s7_faults F1c: under 5 rpm within 20 s [sim criterion]
)
STALL_MA = {r: int(round(SERVO[r]["stall_A"] * 1000)) for r in SERVO}
FAULTS = [
    # id, name, plant test, detection, action
    ("SERVO_DEAD", "F1 winch servo dead during the payout", "DEAD", "ACT_ABORT_BRAKE", "goal more than 5 deg away and load below 2 percent for 0.1 s: abort, brake both rotors to under 5 rpm within 20 s (s7_faults F1a, F1c)"),
    ("BOLT_STUCK", "F2 bolt L2 does not latch", "LOCK", "ACT_NO_SPOOL", "selector at 0 and the lock sense bit not set within 0.3 s: hold, do not spool beyond 200 rpm (s7_faults F2a, F2b)"),
    ("ESC_TORQUE_LOSS", "F3 one ESC loses torque", "ESC_SPEED", "ACT_LOG", "rotor speed more than 10 percent below the command for 0.2 s: logged, the controller recovers it (s7_faults F3a, F3b)"),
    ("BMS_CUT", "F4 BMS cut-off", "NONE", "ACT_NONE", "everything loses power at once: nothing to do (s7_faults F4)"),
]

# ----------------------------------------------------------------------------------------------------------------- emit
def esc(s): return s.replace("*/", "* /")
src_hash = {n: hashlib.sha256(SRC[n].encode()).hexdigest()[:16] for n in SRC}; src_hash["arms_actuators.json"] = hashlib.sha256(ACT_TEXT.encode()).hexdigest()[:16]
H = []; Cc = []
H.append("""/* GENERATED by tools/gen_sequences.py.  Do not edit.  Source hashes: %s.
   Sequence tables of the Cephalo-0 arms and the ESC system steps, read from the plant that was simulated (physics/seq.py, s3_deploy.py, s2_standup.py, s7_faults.py, plant.py, rev5/arms_actuators.json).
   [sim] marks numbers the plant scripts use, [repo] numbers of the actuator file, [recall] register scaling of the Feetech servos, [assumed] everything else. */
#pragma once
#include <stdint.h>""" % ", ".join("%s %s" % (k, v) for k, v in sorted(src_hash.items())))
H.append("enum { " + ", ".join("SQ_OP_%s = %d" % (o, i) for i, o in enumerate(OPS)) + " };")
H.append("enum { " + ", ".join("SQ_SYS_%s = %d" % (o, i) for i, o in enumerate(SYS)) + " };")
H.append("enum { SQ_SV_WINCH = 1, SQ_SV_CRANK = 2, SQ_SV_SEL = 3 };            /* servo id on the arm bus [assumed ids, repo: bus_id 1, 2, 3 per arm] */")
H.append("enum { " + ", ".join("SQ_G_%s = %d" % (o, i) for i, o in enumerate(GUARDS)) + ", SQ_G_COUNT = %d };" % len(GUARDS))
H.append("enum { " + ", ".join("SQ_M_%s = %d" % (k, v) for k, v in MONS.items()) + " };     /* monitors that stay active while a step runs */")
H.append("enum { " + ", ".join("SQ_F_%s = %d" % (k, v) for k, v in FLAGS.items()) + " };")
H.append("enum { SQ_SEQ_DEPLOY_PROP = 0, SQ_SEQ_RETURN = 1, SQ_SEQ_STAND_UP = 2, SQ_SEQ_SIT_DOWN = 3, SQ_SEQ_COUNT = 4 };")
H.append("""/* one step.  Steps of the same group run together when the rotor current budget allows, otherwise one after the other in table order.  A group ends when all its steps are done.
   pos: servo counts (home included), or the SYS op argument.  speed: counts per second (STS speed register, [recall]); acc: ACC register in 100 counts/s2 [recall]; torque: torque limit in permille.
   load_max: load limit of the moving servo in permille of stall (0 = none); load_max2: the same for the winch that follows a SWING.
   SWING: aux = winch follow speed (counts/s), aux2 = slack in 0.01 mm.  SYS SPOOL: speed = rpm of rotor A, aux = rpm of rotor B, acc = ramp rad/s2, aux2 = torque limit x 10 N m, torque = tolerance rpm.  SYS BRAKE: torque = limit x 10 N m, speed = stop level rad/s.
   SYS PARK: speed = creep, aux = fast (mrad/s), acc = release deg x 10, aux2 = cut deg x 100. */
typedef struct { uint8_t op, arm, servo, group; int16_t pos; uint16_t speed; uint8_t acc; uint16_t torque, wait_ms; uint8_t guard, mon, flags; uint16_t aux, aux2, load_max, load_max2; } seq_step;
typedef struct { const char *name; const seq_step *steps; uint16_t n; } seq_def;
extern const seq_def SQ_SEQ[SQ_SEQ_COUNT];""")
H.append("#define SQ_HOME_CRANK %d      /* [assumed] counts of the stowed pose, see gen_sequences.py */\n#define SQ_HOME_WINCH %d\n#define SQ_HOME_SEL %d       /* in the 4096 count scale; the 1024 count scale of the SCS0009 (CX_SCS0009_RES_WEB) uses a quarter */" % (HOME["crank"], HOME["winch"], SEL_HOME))
H.append("#define SQ_COUNTS_PER_DEG %.6ff   /* 4096 / 360: STS position resolution 0.087890625 deg [repo arms_actuators.json]; the SCS0009 uses it too in the repo file (D3: see cx_feetech.h CX_SCS0009_RES) */" % COUNTS_PER_DEG)
H.append("#define SQ_PAY_A_MM %.1ff      /* cord payout of the A and B arms after the spin-up [sim physics/s3_deploy.py PAY]; the winch goal is PAY x 180/pi/10 deg (10 mm spool) */\n#define SQ_PAY_B_MM %.1ff" % (PAY["A"], PAY["B"]))
MM_PER_COUNT = FWT.SPOOL_MM * 2.0 * math.pi / 4096.0                       # cord per count: spool radius x angle of one count.  (0.0153, the rounded value in arms_actuators.json, was 0.26 % off: 6 counts at the end of the A leg swing)
H.append("#define SQ_MM_PER_COUNT %.8ff    /* cord per count on the %.0f mm spool = radius x 2 pi / 4096 [sim physics/fwtables.py SPOOL_MM; the repo file rounds it to 0.0153] */" % (MM_PER_COUNT, FWT.SPOOL_MM))
for r in SERVO: H.append("#define SQ_STALL_MA_%s %d     /* stall current of the %s [repo arms_actuators.json] */" % (r.upper(), STALL_MA[r], SERVO[r]["model"]))
for r in SERVO: H.append("#define SQ_NOLOAD_MA_%s %d     /* no-load current of the %s [repo arms_actuators.json] */" % (r.upper(), int(round(SERVO[r]["noload_A"] * 1000)), SERVO[r]["model"]))
for r in SERVO: H.append("#define SQ_TQ_%s %d     /* torque limit written with every move, permille of the stall torque %.2f N m [board engineer D5: crank 3.9 N m, winch 0.60 N m; selector unlimited] */" % (r.upper(), TQ[r], SERVO[r]["stall_Nm"]))
# current budget: power note numbers
H.append("""/* rotor current budget: mA of servo current on the 12 V rail of one rotor board, summed over the servos that move at the same time, each counted at the TORQUE LIMIT it is sent (not its stall current):
   I = I_noload + (I_stall - I_noload) x torque limit / stall torque, crank 3.9 N m = 3.40 A, winch 0.60 N m = 0.74 A, one arm swing 4.15 A, two arms 8.29 A [board engineer D5,
   electronics/design2/hw_interface_power_v3.json, calc s_budget].  8.5 A = 1.03 x two arms at their limits, 0.71 x the 12 V buck (12 A), 0.94 x the I12_HI flag (9 A).  The stall sum of two arms (13.8 A) is NOT allowed.
   The selector servo is on the 6 V branch (its own 2 A eFuse) and is not counted here.  Stand-up only with a loaded pack of at least 26.4 V [board engineer sequencing constraint 1]. */
#define SQ_BUDGET_MA 8500""")
for k, v in LIM.items(): H.append("#define SQ_LIM_%s %d" % (k.upper(), v))
H.append("""/* linkage tables of the arm groups: crank angle (deg relative to stowed, plant joint sign) against the swing of the exit hinge (deg, <= 0) [sim physics/fwtables.py = rev5 linkage].
   Both are sampled at the same %d points.  Winch lever: cord path growth per rad of swing at the swing hinge (mm) [repo rev5 cord_points]. */""" % len(TAB["A"]["phis"]))
H.append("#define SQ_TAB_N %d" % len(TAB["A"]["phis"]))
for g in "AB":
    t = TAB[g]; o = t["order"]
    H.append("#define SQ_%s_PHI0_DEG %.6ff\n#define SQ_%s_LEVER_MM %.3ff\n#define SQ_%s_PROP_SWING_DEG %.1ff\n#define SQ_%s_LEG_SWING_DEG %.4ff" % (g, t["phi0"], g, t["lever"][t["jl"]], g, t["prop_swing"], g, t["leg_swing"]))
    H.append("extern const float SQ_%s_PHI[SQ_TAB_N], SQ_%s_THETA[SQ_TAB_N];     /* ascending crank angle phi (deg, absolute) and the swing theta (deg) */" % (g, g))
H.append("typedef struct { const char *name, *plant, *detect; uint8_t action; } seq_fault;\nenum { ACT_NONE_ = 0, ACT_LOG = 1, ACT_NO_SPOOL = 2, ACT_ABORT_BRAKE = 3 };\n#define SQ_FAULT_COUNT %d\nextern const seq_fault SQ_FAULTS[SQ_FAULT_COUNT];" % len(FAULTS))
H.append("/* guard kinds are in the enum SQ_G_*; their numbers are the SQ_LIM_* constants above.  Monitors SQ_M_* use SQ_LIM_LOAD_*, SQ_LIM_SERVO_TEMP_C, SQ_LIM_VIN_MIN_X10MV, the pack voltage of cx_cfg and the winding limit of cx_cfg. */")
H.append("#define SQ_SEQ_NAMES { " + ", ".join('"%s"' % s.name for s in seqs) + " }")
Cc.append('/* GENERATED by tools/gen_sequences.py.  Do not edit. */\n#include "cx/seq_tables_gen.h"')
for s in seqs:
    Cc.append("static const seq_step SQ_%s[] = {" % s.name.upper())
    for i, st in enumerate(s.steps):
        Cc.append("  { SQ_OP_%s, %d, %d, %d, %d, %d, %d, %d, %d, SQ_G_%s, %d, %d, %d, %d, %d, %d },  /* %d: %s */" % (st["op"], st["arm"], st["servo"], st["group"], st["pos"], st["speed"], st["acc"], st["torque"], st["wait_ms"], st["guard"], st["mon"], st["flags"], st["aux"], st["aux2"], st["load_max"], st["load_max2"], i, esc(st["why"])))
    Cc.append("};")
Cc.append("const seq_def SQ_SEQ[SQ_SEQ_COUNT] = {\n" + ",\n".join('  { "%s", SQ_%s, %d }' % (s.name, s.name.upper(), len(s.steps)) for s in seqs) + "\n};")
for g in "AB":
    t = TAB[g]; o = t["order"]
    Cc.append("const float SQ_%s_PHI[SQ_TAB_N] = {%s};" % (g, ", ".join("%.5ff" % v for v in t["phis"][o])))
    Cc.append("const float SQ_%s_THETA[SQ_TAB_N] = {%s};" % (g, ", ".join("%.5ff" % v for v in t["ths"][o])))
Cc.append("const seq_fault SQ_FAULTS[SQ_FAULT_COUNT] = {\n" + ",\n".join('  { "%s", "%s", "%s", %s }' % (f[0], esc(f[1]), esc(f[4]), "ACT_" + f[3][4:] if f[3] != "ACT_NONE" else "ACT_NONE_") for f in FAULTS) + "\n};")
hdr = "\n".join(H) + "\n"; csrc = "\n".join(Cc) + "\n"
out_h = os.path.join(args.out_dir, "include", "cx", "seq_tables_gen.h"); out_c = os.path.join(args.out_dir, "src", "seq_tables_gen.c")
if args.dump_json:
    dump = dict(sequences={s.name: s.steps for s in seqs}, lim=LIM, home=HOME, sel_home=SEL_HOME, counts_per_deg=COUNTS_PER_DEG, winch_follow_dps=WINCH_FOLLOW_DPS, slack_mm=SLACK_MM, pay=PAY, mm_deg=MM_DEG, leg=LEG,
                crank_acc=CRANK_ACC, sources=src_hash, group=GROUP, sel=SEL, stall_ma=STALL_MA)
    json.dump(dump, open(args.dump_json, "w"), indent=1)
if args.check:
    bad = 0
    for p, t in ((out_h, hdr), (out_c, csrc)):
        cur = open(p).read() if os.path.exists(p) else None
        if cur != t: print("DIFFERENT:", p); bad += 1
    print("gen_sequences --check: %s" % ("generated files are up to date" if not bad else "files differ, run tools/gen_sequences.py"))
    sys.exit(1 if bad else 0)
os.makedirs(os.path.dirname(out_h), exist_ok=True); os.makedirs(os.path.dirname(out_c), exist_ok=True)
open(out_h, "w").write(hdr); open(out_c, "w").write(csrc)
print("wrote", out_h, out_c, "steps:", {s.name: len(s.steps) for s in seqs}, "source hashes:", src_hash)
