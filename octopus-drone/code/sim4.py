"""Full-robot MuJoCo model of Cephalo-1 rev 4 and the mission.
Mission "flyrun" (default since 2026-11-13: fly first, then run):
  stand -> take-off (v7 spiral unfurl; v6 / v5 selectable) -> hover -> side hit + radial hit -> landing -> RUN -> stop -> stand.
  The run is an EDF-assisted tetrapod trot: the legs alternate in two sets of four (0,2,4,6 / 1,3,5,7), four feet are
  always down, the EDF stays on after the landing and carries part of the weight, the winch is tight.  It has no flight
  phase (the servos are too slow for a ballistic run); knobs: CEPH_RUNV (planned cruise speed, m/s), CEPH_RUNTC
  (cycle, s), CEPH_RUNDUTY (stance share), CEPH_RUNLIFT (m), CEPH_RUNACC (s), CEPH_RUNCRUISE (s), CEPH_RUNEDF (EDF
  share 0..1), CEPH_EDFCAP (EDF ceiling as a share of 42.2 N; 0.88 in the current build).
  Flowing hand-over (default, CEPH_FLOW=0 for the stop-and-go version of 2026-11-13 morning): a running landing.
  The robot glides forward at CEPH_FLOWV while it sinks; the four even legs reach down together (the four odd
  claw-props + EDF carry it) and touch the floor already sweeping backward at ground speed; the weight moves onto
  them while the four odd arms fold down, landing half a stride later; from that touch the two sets alternate in the
  trot and the speed rises to the run speed.  The body never stops between flight and run.  2026-11-14: the reach is
  a wave (CEPH_FLOWSTAG), the attitude gains stiffen before the feet arrive (CEPH_FLOWSTIFF), the run holds its
  heading through the root yaw joints (CEPH_RUNHEAD); options CEPH_HAND3=1 (hand3 on arms 2 + 6), CEPH_RUNGAIT=cruise
  (six feet down only), CEPH_YAW=1 (prop drag torque + yaw hold), CEPH_RUNTUCK (run stance radius).
  Run gaits (default CEPH_RUNGAIT=both): after the landing the robot first goes on six feet (four leg pairs step in
  turn, CEPH_RUNNC cycles at CEPH_RUNVC), then sprints in the trot; CEPH_RUNGAIT=trot is the trot-only run.
Mission "walkfly" (CEPH_MISSION=walkfly, the mission until 2026-11-12):
  stand -> ripple walk -> take-off -> hover -> side hit + radial hit -> landing (take-off reversed) -> stand.

Model (assumptions listed, all estimates unless noted):
  * free body (mantle + EDF + battery + 4 eyestalks + 8 winches; mass, COM height and inertia from cephalo4: 3.17 kg
    with the eyestalks, 2.81 kg with CEPH_SENSES=0), 8 arms x 8 servo joints.  Each joint is written as two
    coupled half-joints A and B (equality B = A) so the same code also models a double hinge (cephalo4.RG > 0); rev 4
    has RG = 0, i.e. both halves on one axis.  Servo: position actuator on A with transmission gear 2 (acts on the full
    joint angle), kp = stall / 2 deg, force-limited at stall.  Clutch dof on the servo side (detent: implicit spring
    capped at the slip torque C_k * stall * T_line / 60 N).
  * reflected rotor inertia (armature) per servo: 0.02 / 0.012 kg m^2 (est.); gear-load metric = |servo torque| +
    armature * |joint acc|, against an assumed 3 x stall gear limit.
  * fingertips: 3 x r 4 mm spheres per pod at 60 deg fold, friction 1.0; prop disc collides with the impactor only.
  * thrust = force along each pod axis (puller), fail-safe: a fan only runs when its axis is within 25 deg of up
    (v6 also fades each fan in over 0.6 s and mixes attitude-first; see thrust() and allocate()).
    EDF = force along the body +z.  Fan max per case in cephalo4.FAN_MAX ('mid' by default).
  * flight controller: PD attitude + altitude + weak xy hold on the 8 fans (+ EDF collective); no rotor dynamics
    except a 40 ms first-order lag on each fan.
Take-off: CEPH_TAKEOFF=v7 (default, organic + fast spiral unfurl), v6 (fluid wave) or v5 (stepwise) - see the TAKEOFF
block.  v7 / v6 / v5 runs save as sim4_<case>.npz / sim4_<case>_v6.npz / sim4_<case>_v5.npz.
Run: python3 sim4.py [mid|pess]  -> sim4_<case>.npz (30 fps states, 300 fps around the hits, + metrics) and a summary.
     CEPH_FMAX=<N> overrides the claw-prop max thrust (sensitivity runs).
     CEPH_TAG=<name> appends _<name> to the output file names (before/after comparisons).
     walkfly runs save as sim4_<case>_walkfly.npz.
     CEPH_BUILD=current runs the current build (XL claw-props, 2 packs, STS3250 at j1) and saves as sim4_<case>_xl2p.npz;
     without it the model is the 6 in / 1 pack robot with an ideal supply, as before (stress4.py / body4.py configure
     their own builds and must not set CEPH_BUILD).
"""
import os, sys, json, time, numpy as np, mujoco
BUILD = os.environ.get("CEPH_BUILD", "")             # "current" = XL claw-props + 2 packs + STS3250 at j1 (see below)
if BUILD == "current":                               # set before cephalo4 / monitor4 read the environment
    os.environ.setdefault("CEPH_J1", "STS3250"); os.environ.setdefault("CEPH_PACKS", "2"); os.environ.setdefault("CEPH_PROP", "xl")
import cephalo4 as C
if BUILD == "current":
    # the current build, configured the way stress4.py does it (values from power4.py when it is in the workspace):
    # XL 7.5 in claw-prop pods (+75 g each, blade radius 95.3 mm, 28 N ceiling), a second 6S pack (+0.81 kg)
    try:
        import power4 as PW
        _dm, _r, _mp, _fx = PW.PROPS["xl"]["dM_pod"], PW.PROPS["xl"]["R"], PW.M_PACK, PW.claw_max("xl", 25.2)
    except ImportError:
        _dm, _r, _mp, _fx = 0.075, 0.0953, 0.81, 28.0
    _fd0 = C.foot_drop()
    C.M_POD += _dm; C.CLAW_R = _r; C.M_BODY += _mp * (int(os.environ["CEPH_PACKS"]) - 1)
    C.M_ARM = sum(v for _, v in C.arm_mass_table()); C.M_ROBOT = C.M_BODY + 8 * (C.M_ARM + C.M_WINCH); C.W_ROBOT = C.M_ROBOT * C.G
    os.environ.setdefault("CEPH_FMAX", str(_fx))
if os.environ.get("CEPH_J1CLUTCH"):
    C.CLUTCH_FRAC[1] = float(os.environ["CEPH_J1CLUTCH"]); C.CLUTCH_TRAVEL[1] = 25 * C.DEG

D = C.DEG
PZ = json.load(open("poses4.json"))
Q_STAND = np.radians(PZ["stand"]); Q_FLY = np.radians(PZ["flight"]); H_STAND = PZ["stand_h"]
if BUILD == "current":
    H_STAND += C.foot_drop() - _fd0                  # the longer XL fingers stand the plate that much higher
CASE = sys.argv[1] if (__name__ == "__main__" and len(sys.argv) > 1) else os.environ.get("CEPH_CASE", "mid")
F_MAX = float(os.environ["CEPH_FMAX"]) if os.environ.get("CEPH_FMAX") else C.FAN_MAX[CASE]
M_TORSO = C.M_BODY + 8 * C.M_WINCH
# hand3, the standard hand (four-finger hand-prop), replaces the tip pod on arms 2 and 6 with CEPH_HAND3=1 (saves as
# _h3; off by default: the mission then overloads the hand arms, see mission-fly-then-run.md).  Model as in hand3-flight-check.md: mass (drum v2), COM 45 mm out, 10 in disc with its blade plane 92 mm out,
# thrust ceiling at the low estimate; it stands on its heel at the same foot drop as the XL fingertips (0.3 mm apart),
# so the toe spheres stay where they are.  Mirror-image rotors on the two hands (spin pattern below).
HAND3 = os.environ.get("CEPH_HAND3", "0") != "0"
HAND_ARMS = (2, 6) if HAND3 else ()
M_HAND = float(os.environ.get("CEPH_HANDM", 0.618)); HAND_FMAX = float(os.environ.get("CEPH_HANDF", 21.3))
M_POD_I = [M_HAND if i in HAND_ARMS else C.M_POD for i in range(8)]
BLADE_I = [0.092 if i in HAND_ARMS else C.BLADE_OFF for i in range(8)]
DISC_I = [0.127 if i in HAND_ARMS else C.CLAW_R for i in range(8)]
HAND_TIGHT = os.environ.get("CEPH_HANDWINCH", "1") != "0"     # hand arms keep their winch tight while they unfurl and fold (each arm has its own winch)
HAND_SLOW = float(os.environ.get("CEPH_HANDSLOW", 2.2))     # a hand arm takes this much longer to unfurl / fold than a claw-prop arm
F_MAX_I = np.array([HAND_FMAX if i in HAND_ARMS else F_MAX for i in range(8)])
C.M_ROBOT += sum(M_POD_I) - 8 * C.M_POD; C.W_ROBOT = C.M_ROBOT * C.G
DT = 0.0004
CAPSULE_R = lambda s: float(np.interp(s, [0, 0.2, C.SPIGOT], [0.024, 0.022, 0.017]))


# ================================================================== model
def v2s(v):
    return " ".join(f"{x:.6f}" for x in v)


def q2s(R):
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel()); return v2s(q)


def arm_xml(i):
    R0, p0 = C.arm_base(i)
    ax = lambda k: "0 1 0" if C.TYP[k] == "p" else "0 0 1"
    x = [f'<body name="arm{i}" pos="{v2s(p0)}" quat="{q2s(R0)}">']
    # root stub (fixed to the mantle): servo 0 + root clutch hardware
    sa0 = C.S_J[0] - C.RG
    x.append(f'<geom type="capsule" fromto="0 0 0 {sa0:.4f} 0 0" size="0.022" mass="{C.SV[C.SERVO[0]][2] + C.M_CLUTCH[C.SERVO[0]]:.4f}" '
             f'contype="0" conaffinity="0"/>')
    depth = 1; s_prev = 0.0
    for k in range(C.NJ):
        sa = C.S_J[k] - C.RG
        lim = np.degrees(C.LIM[k]) / 2
        x.append(f'<body name="a{i}_{k}" pos="{sa - s_prev:.5f} 0 0">'
                 f'<joint name="q{i}_{k}a" axis="{ax(k)}" range="{lim[0] - 1:.2f} {lim[1] + 1:.2f}" damping="0.03" armature="{4 * C.ARMATURE[k]:.4f}"/>'
                 f'<geom type="sphere" size="0.006" mass="0.002" contype="0" conaffinity="0"/>')
        depth += 1
        if C.CLUTCH_FRAC[k] > 0:
            tr = np.degrees(C.CLUTCH_TRAVEL[k])
            x.append(f'<body name="c{i}_{k}"><joint name="c{i}_{k}" axis="{ax(k)}" range="{-tr:.1f} {tr:.1f}" damping="0.02" '
                     f'armature="0.0005" stiffness="0"/>')
            depth += 1
        x.append(f'<geom type="capsule" fromto="0 0 0 {2 * C.RG:.4f} 0 0" size="0.012" mass="{C.M_HINGE_J[k] / 2:.4f}" contype="0" conaffinity="0"/>'
                 if C.RG > 1e-4 else f'<geom type="sphere" size="0.012" mass="{C.M_HINGE_J[k] / 2:.4f}" contype="0" conaffinity="0"/>')
        x.append(f'<body name="b{i}_{k}" pos="{2 * C.RG:.5f} 0 0"><joint name="q{i}_{k}b" axis="{ax(k)}" range="{lim[0] - 1:.2f} {lim[1] + 1:.2f}" damping="0.01"/>')
        depth += 1
        s0 = C.S_J[k] + C.RG
        s1 = C.S_J[k + 1] - C.RG if k + 1 < C.NJ else C.SPIGOT
        L = s1 - s0
        m_link = C.M_HINGE_J[k] / 2 + (C.LAM * C.SPIGOT + C.M_LINE) * L / C.SPIGOT
        if k + 1 < C.NJ:
            n = C.SERVO[k + 1]
            m_link += C.SV[n][2] + (C.M_CLUTCH[n] if C.CLUTCH_FRAC[k + 1] > 0 else 0)
        x.append(f'<geom type="capsule" fromto="0 0 0 {L:.4f} 0 0" size="{CAPSULE_R(s0):.4f}" mass="{m_link:.4f}" contype="0" conaffinity="0"/>')
        s_prev = s0
    # tip bay + pod (fixed fold); fingertips at 60 deg fold
    x.append(f'<body name="pod{i}" pos="{C.SPIGOT - s_prev:.5f} 0 0">'
             f'<geom type="box" pos="-0.012 0 0" size="0.012 0.012 0.008" mass="{C.M_TIPBAY:.4f}" contype="0" conaffinity="0"/>'
             f'<geom type="cylinder" fromto="0 0 0 {0.066 if i in HAND_ARMS else 0.030:.3f} 0 0" size="0.0145" mass="{M_POD_I[i] * 0.8:.4f}" contype="0" conaffinity="0"/>'
             f'<geom name="prop{i}" type="cylinder" fromto="{BLADE_I[i] - 0.002:.4f} 0 0 {BLADE_I[i] + 0.002:.4f} 0 0" size="{DISC_I[i]:.4f}" '
             f'mass="{M_POD_I[i] * 0.2:.4f}" contype="2" conaffinity="2"/>')
    for f in range(3):
        a = f * 2 * np.pi / 3
        rr = C.CLAW_R * np.cos(C.FOLD_STAND); xx = C.BLADE_OFF + C.CLAW_R * np.sin(C.FOLD_STAND)
        x.append(f'<geom name="toe{i}_{f}" type="sphere" pos="{xx:.4f} {rr * np.cos(a):.4f} {rr * np.sin(a):.4f}" size="0.004" '
                 f'mass="0.0001" contype="1" conaffinity="1" friction="1.0 0.01 0.001"/>')
    x.append('<site name="tip%d" pos="0 0 0"/></body>' % i)
    x += ["</body>"] * depth
    return "\n".join(x)


EXTRA_XML = ""        # extra free bodies (tools, payloads) appended after the impactor; set by task scripts before build()


def build(case_imp=True):
    arms = "\n".join(arm_xml(i) for i in range(8))
    eq = "".join(f'<joint joint1="q{i}_{k}b" joint2="q{i}_{k}a" polycoef="0 1 0 0 0" solref="0.002 1"/>' for i in range(8) for k in range(C.NJ))
    act = "".join(f'<position name="s{i}_{k}" joint="q{i}_{k}a" gear="2" kp="{C.STALL[k] / (2 * D):.2f}" kv="{C.STALL[k] / (2 * D) * 0.02:.3f}" '
                  f'forcerange="{-C.STALL[k]} {C.STALL[k]}" forcelimited="true" ctrlrange="-3.2 3.2"/>' for i in range(8) for k in range(C.NJ))
    xml = f"""<mujoco model="cephalo1_rev4">
<option timestep="{DT}" gravity="0 0 -9.81" integrator="implicitfast"/>
<default><geom solref="0.004 1" solimp="0.9 0.95 0.001" friction="0.8 0.01 0.001"/><joint limited="true"/></default>
<worldbody>
<geom name="floor" type="plane" size="20 20 0.1" contype="1" conaffinity="1" friction="1.0 0.01 0.001"/>
<body name="torso" pos="0 0 {H_STAND:.4f}"><freejoint name="root"/>
<inertial pos="0 0 {C.BODY_COM_Z:.4f}" mass="{M_TORSO:.4f}" diaginertia="{v2s(C.BODY_INERTIA)}"/>
<geom name="edf" type="cylinder" fromto="0 0 -0.004 0 0 -0.092" size="0.055" mass="0" contype="1" conaffinity="1"/>
<geom name="plate" type="cylinder" fromto="0 0 0 0 0 0.006" size="0.125" mass="0" contype="1" conaffinity="1"/>
{arms}
</body>
<body name="imp" pos="0 0 -5"><freejoint name="impj"/>
<geom name="imp" type="sphere" size="0.02" mass="0.2" contype="2" conaffinity="2" rgba="0.85 0.15 0.1 1"/></body>
{EXTRA_XML}
</worldbody>
<equality>{eq}</equality>
<actuator>{act}</actuator>
</mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


# ================================================================== mission plan (kinematic targets)
def smooth(u):
    u = np.clip(u, 0, 1); return u * u * (3 - 2 * u)


MISSION = os.environ.get("CEPH_MISSION", "flyrun")   # flyrun = fly, then run (default); walkfly = walk, then fly
RUN = MISSION == "flyrun"
ORDER = [0, 4, 2, 6, 1, 5, 3, 7]
STRIDE, LIFT, SWING, SLOT = 0.090, 0.045, 0.30, 0.36
T_WALK0, N_CYC = (1.0, 0) if RUN else (1.5, 2)
# run gait (flyrun): alternating tetrapod trot with EDF assist
# gaits: "both" (default since 2026-11-14) = a six-feet-down cruise first (four leg pairs swing in turn), then the trot
# as a sprint; "trot" = trot only (the mission of 2026-11-13); "cruise" = six feet down only
RUN_GAIT = os.environ.get("CEPH_RUNGAIT", "both")
_CR = RUN_GAIT == "cruise"
RUN_NC = int(os.environ.get("CEPH_RUNNC", 5)) if RUN_GAIT == "both" else 0     # cruise cycles before the sprint
RUN_VC = float(os.environ.get("CEPH_RUNVC", 0.06))        # planned cruise speed with six feet down, m/s
RUN_TCC, RUN_DUTYC = 1.32, 0.76                           # cruise cycle (s) and stance share
RUN_SC = [0.25, 0.5, 0.0, 0.75, 0.25, 0.5, 0.0, 0.75]     # cruise: when in the cycle each leg lifts (2+6 -> 0+4 -> 1+5 -> 3+7)
RUN_V = float(os.environ.get("CEPH_RUNV", RUN_VC if _CR else 0.15))          # planned cruise speed, m/s (the robot goes ~20 % faster: its tripod feet roll)
RUN_TC = float(os.environ.get("CEPH_RUNTC", RUN_TCC if _CR else 0.70))        # gait cycle, s
RUN_DUTY = float(os.environ.get("CEPH_RUNDUTY", RUN_DUTYC if _CR else 0.53))    # share of the cycle a foot is down (> 0.5: sets overlap)
RUN_LIFT = float(os.environ.get("CEPH_RUNLIFT", 0.035))   # swing foot lift, m
RUN_ACC = float(os.environ.get("CEPH_RUNACC", 0.8))       # speed-up and slow-down time, s (minimum jerk)
RUN_CRUISE = float(os.environ.get("CEPH_RUNCRUISE", 1.5 if RUN_GAIT == "both" else 3.0)) # time at cruise speed, s
RUN_TUCK = float(os.environ.get("CEPH_RUNTUCK", 0.0))    # the run's stance spots sit this far inside the stand spots (m): less moment on the root servos
RUN_HEAD = float(os.environ.get("CEPH_RUNHEAD", 0.6))     # heading hold in the run: share of the heading error each stance takes out (0 = off)
RUN_EDF = float(os.environ.get("CEPH_RUNEDF", 0.88))      # EDF thrust share during the run (1 = 42.2 N; 0.88 = what it gives at the loaded pack voltage)
# EDF ceiling: the current build limits the EDF to what it can give at the loaded pack voltage (monitor4: 42.2 N asked
# was 1.13-1.16 x its ceiling and 134 A on the 130 A controller); the claw-props make up the difference
# when in the main gait's cycle each leg lifts: trot evens 0 / odds 0.5
RUN_S = RUN_SC if _CR else [0.0, 0.5] * 4
EDF_CAP = float(os.environ.get("CEPH_EDFCAP", 0.88 if BUILD == "current" else 1.0)) * C.EDF_MAX
T_WALK1 = T_WALK0 + N_CYC * 8 * SLOT
PAIRS = [(2, 6), (1, 5), (3, 7)]
TAKEOFF = os.environ.get("CEPH_TAKEOFF", "v7")     # v7 = organic + fast (default); v6 = fluid wave; v5 = stepwise
V_LIM, A_LIM = 120.0, 800.0                        # servo firmware limits for loaded joints (deg/s, deg/s^2)
# v7: a leg in the air (foot off the floor) may move at 2/3 of the STS3215 no-load speed (0.222 s/60 deg = 270 deg/s
# at 12 V, datasheet) -> 180 deg/s, 1200 deg/s^2
V_SWING, A_SWING = (180.0, 1200.0) if TAKEOFF == "v7" else (V_LIM, A_LIM)
if TAKEOFF == "v5":
    T_TO = T_WALK1 + 0.8                              # take-off start (EDF spool-up)
    T_EDF = 0.6
    T_SW = 1.8                                        # leg swing time stand <-> flight
    PAIR_START = [T_TO + 0.6 + p * T_SW for p in range(3)]
    T_UNLOAD = T_TO + 0.6 + 3 * T_SW                  # collective ramps so feet 0 + 4 keep only ~10 N
    T_UNLOAD_DUR = 0.6
    T_HOP = T_UNLOAD + 0.6                            # airborne control on: lift 4 cm off feet 0 + 4
    T_L4 = T_HOP + 0.5                                # leg 4 swings up in the air (6 fans + EDF hold)
    T_LEG0 = (T_L4 + T_SW, T_L4 + 2 * T_SW)           # then leg 0 (7 fans + EDF hold)
    T_BLEND = 0.0
else:
    # v6: one continuous wave.  EDF spools while the last walk step settles, the three leg pairs unfold STAG apart
    # (overlapping), each claw-prop fades in over 0.6 s (and 25 -> 12 deg from the body axis) as its claw turns up,
    # the collective unloads feet 0 + 4 while the last pair is still unfolding, the controller blends from ground to
    # flight gains over 0.5 s, the body rises on overlapping minimum-jerk curves while legs 4 and 0 unfold in the
    # air 1.2 s apart.  Each leg's path has no stops and stays within the firmware speed / acceleration limits
    # (T_SW is set from them below).
    T_TO = T_WALK1 + (0.3 if TAKEOFF == "v6" else 0.1)
    T_EDF = 0.9 if TAKEOFF == "v6" else 0.6
    T_SW = None                                       # filled in after the path is built
STAG = 0.9 if TAKEOFF != "v7" else 0.4            # delay between successive leg pairs (s)
if TAKEOFF == "v7":
    PAIRS = [(1, 5), (2, 6), (3, 7)]              # v7: the wave rotates around the body (1 -> 2 -> 3, opposites together)
    if HAND3: PAIRS = [(2, 6), (1, 5), (3, 7)]    # ... with hands: the heavy hand arms start first and take longer, all three pairs finish together
Z_HOVER_UP = 0.45                                 # climb (m) above the stand plate height
Z_SINK7 = float(os.environ.get("CEPH_LSINK", 0.02))     # v7 landing: descent reference ends this far below stand height
LAND_FOOT = float(os.environ.get("CEPH_LFOOT", 10.0))   # v7 landing: target load per planted foot while fans still help (N)
FAN_BASE = 6.0                                    # N per fan while the robot still stands on legs


def smooth(u):
    u = np.clip(u, 0, 1); return u * u * (3 - 2 * u)


def mj(u):
    """Minimum-jerk (quintic) 0 -> 1: zero velocity and acceleration at both ends."""
    u = np.clip(u, 0, 1); return u ** 3 * (10 - 15 * u + 6 * u * u)


def trap(u, r=0.25):
    """Smooth trapezoid time profile 0 -> 1: raised-cosine speed ramps (fraction r each end) and a cruise.
    Speed and acceleration are continuous; peak speed = 1 / (1 - r) x the average."""
    u = np.clip(u, 0, 1); vmax = 1.0 / (1 - r)
    if u < r:
        return vmax * (u / 2 - r / (2 * np.pi) * np.sin(np.pi * u / r))
    if u > 1 - r:
        return 1 - trap(1 - u, r)
    return vmax * (r / 2 + (u - r))


_F0 = C.tip_point(0, Q_STAND, np.array([0, 0, H_STAND]))[0]
Q_LIFT = C.ik(0, _F0 + [0, 0, 0.07], np.array([0, 0, -1.0]), Q_STAND, Q_STAND, np.array([0, 0, H_STAND]))
Q_TUCK = np.radians([-40, 0, 40, 0, -60, 0, -20, 0])
LIFT_WIN, UNFOLD_AT = 0.25, 0.12
# v7 tentacle wave: the unfold travels from the root to the tip (each pitch joint starts DELAY later than the one
# before) and the yaw joints j3/j5 curl the arm sideways (bell-shaped, same rotational sense on every arm) so the
# legs spiral open like a flower; the curl is gone again at the flight pose.
DELAY, CURL = 0.06, np.radians([0, 0, 0, 9, 0, 6, 0, 0])
LIFT_WIN7, UNFOLD_AT7 = 0.30, 0.08                # v7: lift and unfold overlap more, so the leg never lulls
_RANK = np.array([0, 0, 1, 1, 2, 2, 3, 3])


def _path_v6(u):
    """Two overlapping smooth motions: the 70 mm foot lift (minimum-jerk over the first 25 % of the swing) and the
    unfold to the flight pose (smooth trapezoid, starting at 12 %).  No keyframe stops, no overshoot (a cubic spline
    through the same keyframes overshot j0 by 21 deg and needed a 3.1 s swing to stay within the servo limits)."""
    return Q_STAND + (Q_LIFT - Q_STAND) * mj(u / LIFT_WIN) + (Q_FLY - Q_LIFT) * trap((u - UNFOLD_AT) / (1 - UNFOLD_AT))


def _path_v7(u):
    span = 1 - UNFOLD_AT7 - 3 * DELAY
    unf = np.array([trap((u - UNFOLD_AT7 - DELAY * r) / span) for r in _RANK])
    curl = CURL * np.sin(np.pi * np.clip((u - 0.10) / 0.80, 0, 1)) ** 2
    return Q_STAND + (Q_LIFT - Q_STAND) * mj(u / LIFT_WIN7) + (Q_FLY - Q_LIFT) * unf + curl


def tuck_path(u):
    """Stand -> flight joint path (u 0..1 in time).
    v5: foot lift by 70 mm, tuck, unfold - three smoothstep segments that stop at each keyframe.
    v6: the foot lift and the unfold overlap as two smooth profiles (see _path_v6), so the leg never stops between
        stand and flight; T_SW is the shortest swing within the firmware speed/acceleration limits.
    v7: v6 plus a root-to-tip unfold wave and a sideways spiral curl (see _path_v7), at the faster swing limits."""
    if TAKEOFF == "v7":
        return _path_v7(u)
    if TAKEOFF != "v5":
        return _path_v6(u)
    if u < 0.2:
        return Q_STAND + (Q_LIFT - Q_STAND) * smooth(u / 0.2)
    if u < 0.55:
        return Q_LIFT + (Q_TUCK - Q_LIFT) * smooth((u - 0.2) / 0.35)
    return Q_TUCK + (Q_FLY - Q_TUCK) * smooth((u - 0.55) / 0.45)


if TAKEOFF != "v5":
    # shortest swing time that keeps every joint within the speed / acceleration limits
    _uu = np.linspace(0, 1, 2001); _qq = np.degrees(np.array([tuck_path(u) for u in _uu]))
    _dq = np.gradient(_qq, _uu, axis=0); _ddq = np.gradient(_dq, _uu, axis=0)
    _rq = 20 if TAKEOFF == "v7" else 10                 # rounding step 0.05 s (v7) / 0.1 s (v6, as published)
    T_SW = float(np.ceil(_rq * max(np.abs(_dq).max() / V_SWING, np.sqrt(np.abs(_ddq).max() / A_SWING))) / _rq)
T_SW_04 = None
SIX_FAN_LOAD = (C.W_ROBOT - C.EDF_MAX) / (F_MAX_I.sum() - F_MAX_I[0] - F_MAX_I[4])     # arms 0 + 4 are the last up
if TAKEOFF == "v6":
    PAIR_START = [T_TO + 0.4 + p * STAG for p in range(3)]
    T_UNLOAD = PAIR_START[2] + 0.55 * T_SW              # last pair's claws pass ~25 deg from vertical: fans join
    T_UNLOAD_DUR = 1.0
    T_HOP = T_UNLOAD + T_UNLOAD_DUR                     # lift-off: controller blends ground -> flight
    T_BLEND = 0.5
    T_L4 = T_HOP + 0.5                                  # leg 4 unfolds once the feet are clear of the floor
    T_LEG0 = (T_L4 + 1.2, T_L4 + 1.2 + T_SW)            # leg 0 follows once leg 4's claw-prop is coming back
    FADE = 0.6
elif TAKEOFF == "v7":
    PAIR_START = [T_TO + 0.45 + p * STAG for p in range(3)]   # first feet lift once the EDF carries ~70 %
    if HAND3:      # the slow hand pair goes first; the other two pairs wait so that all three finish together
        _d = max(0.0, (HAND_SLOW - 1) * T_SW - 2 * STAG)
        PAIR_START = [PAIR_START[0], PAIR_START[1] + _d, PAIR_START[2] + _d]
    T_UNLOAD = PAIR_START[2] + 0.45 * T_SW
    T_UNLOAD_DUR = 0.6
    T_HOP = T_UNLOAD + T_UNLOAD_DUR
    T_BLEND = 0.4
    # thrust-aware finish: if 6 claw-props + EDF can carry the robot at <= 85 % (from the measured thrust, at run
    # time), legs 4 and 0 unfurl together at the fast swing; otherwise they go one after the other at the loaded-joint
    # limits, with leg 0 waiting for leg 4's claw-prop (the v6 sequence, which survives the pessimistic thrust)
    SIX_FAN_LOAD = (C.W_ROBOT - C.EDF_MAX) / (F_MAX_I.sum() - F_MAX_I[0] - F_MAX_I[4])     # arms 0 + 4 are the last up
    if SIX_FAN_LOAD <= 0.85:
        T_SW_04 = T_SW
        T_L4 = T_HOP + 0.3
        T_LEG0 = (T_L4, T_L4 + T_SW_04)
    else:
        T_SW_04 = float(np.ceil(20 * max(np.abs(_dq).max() / V_LIM, np.sqrt(np.abs(_ddq).max() / A_LIM))) / 20)
        T_L4 = T_HOP + 0.5
        T_LEG0 = (T_L4 + 1.2, T_L4 + 1.2 + T_SW_04)
    FADE = 0.4
else:
    FADE = 0.0
# landing keeps the v6 leg path and swing time in v7 (only the take-off was changed; the faster v7 path made the
# pessimistic-thrust landing unstable)
if TAKEOFF == "v7":
    _qq6 = np.degrees(np.array([_path_v6(u) for u in _uu])); _d6 = np.gradient(_qq6, _uu, axis=0); _dd6 = np.gradient(_d6, _uu, axis=0)
    T_SW_LAND = float(np.ceil(10 * max(np.abs(_d6).max() / V_LIM, np.sqrt(np.abs(_dd6).max() / A_LIM))) / 10)
else:
    T_SW_LAND = T_SW
T_HIT1, T_HIT2 = T_LEG0[1] + 2.4, T_LEG0[1] + 4.2
T_DESC = T_HIT2 + 1.6
# Landing v7 ("organic", CEPH_LANDING=v7, default with take-off v7 when 6 claw-props + EDF carry the robot at <= 85 %):
# one continuous movement.  While the body is still descending on a single minimum-jerk curve, legs 0 + 4 reach down
# together (the take-off unfurl reversed: tip joints first, spiral curl, foot placed with zero speed); the moment they
# touch, the three leg pairs follow in an overlapping wave 0.4 s apart (3+7 -> 2+6 -> 1+5) while the claw-props that
# are still up fade out and hand the weight to the feet; flight -> ground gains blend over 0.4 s.
# Otherwise (v6 landing, also the fallback at low thrust): descend, leg 0, leg 4, touch, pairs one after another.
LANDING = os.environ.get("CEPH_LANDING", "v7")
LAND7 = TAKEOFF == "v7" and LANDING == "v7" and SIX_FAN_LOAD <= 0.85
if LAND7:
    T_SW_LAND = float(os.environ.get("CEPH_LSW", T_SW))
    STAG_L = 0.4
    T_SW_L04 = float(os.environ.get("CEPH_LSW04", 1.9 if (RUN and os.environ.get("CEPH_FLOW", "1") != "0") else 2.2))    # legs 0 + 4 reach down slowly, spanning the descent
    T_LAND0 = T_LAND4 = T_DESC + float(os.environ.get("CEPH_LLEAD", 0.3))   # ... starting as the body starts to sink
    T_TOUCH = T_LAND0 + T_SW_L04 + 0.25           # feet 0 + 4 on the floor
    T_LAND_PAIRS = T_TOUCH + float(os.environ.get("CEPH_LGAP", 0.0))
    T_PAIRS_END = T_LAND_PAIRS + 2 * STAG_L + T_SW_LAND
    T_BLEND_L = 0.4
    T_END = T_PAIRS_END + 2.2
else:
    T_LAND0 = T_DESC + 2.4                            # leg 0 down (in the air)
    T_LAND4 = T_LAND0 + T_SW_LAND                     # leg 4 down (in the air)
    T_TOUCH = T_LAND4 + T_SW_LAND + (0.9 if TAKEOFF == "v5" else 0.4)   # feet 0 + 4 on the floor, airborne control off
    T_LAND_PAIRS = T_TOUCH + 0.8
    STAG_L = T_SW_LAND; T_SW_L04 = T_SW_LAND
    T_PAIRS_END = T_LAND_PAIRS + 3 * T_SW_LAND
    T_BLEND_L = 0.0
    T_END = T_PAIRS_END + 2.2


# claw-prop reaction torque and yaw hold: an experiment, off by default (CEPH_YAW=1 switches both on).  Spin pattern and torque per
# thrust as in tripod4.py / dock4.py: the four even props and the four odd props are each two + and two -, so either
# set flies without a net yaw torque.  Yaw is held by shifting thrust between the + and the - props inside the null
# space of the lift / roll / pitch mixing (it never changes them), limited to YAW_DF per prop.
YAW = os.environ.get("CEPH_YAW", "0") != "0"
SPIN = np.array([1, -1, -1, 1, -1, 1, 1, -1.0] if HAND3 else [1, -1, -1, 1, 1, -1, -1, 1.0])
KQ = np.array([0.0297 if i in HAND_ARMS else 0.0173 for i in range(8)])          # N m of drag torque per N of thrust (est.)
YAW_KP, YAW_KD, YAW_DF = [float(x) for x in os.environ.get("CEPH_YAWK", "1.2,1.2,2.0").split(",")]                                 # N m/rad, N m s/rad, N
KXY = [float(x) for x in os.environ.get("CEPH_KXY", "0.15,0.22").split(",")]   # flight position hold: tilt (rad) per m and per m/s
FLOW = RUN and LAND7 and os.environ.get("CEPH_FLOW", "1") != "0"      # running landing: flight flows into the run
V_H = float(os.environ.get("CEPH_FLOWV", 0.07))    # planned body speed through the hand-over (glide + first stride), m/s
if FLOW:
    T_FWD0, T_FWD_ACC = T_DESC - 0.5, 1.2          # the glide forward starts just before the descent
    FLOW_STAG = float(os.environ.get("CEPH_FLOWSTAG", 0.35))   # the reach is a wave: legs 0 + 4 lead by 0.3 s, legs 2 + 6 follow this much later
    FLOW_LEAD = 0.3 if FLOW_STAG > 0 else 0.0                  # (six claw-props fly a little longer); all four arrive together
    FLOW_STIFF = float(os.environ.get("CEPH_FLOWSTIFF", 0.3))      # attitude gains go from flight to ground values over this long, ending as the feet arrive
    FLOW_FIRST = (2, 6) if HAND3 else (0, 4)                        # the pair that leads the reach (the hand arms, when there are hands: they get the long swing)
    FLOW_SETTLE = float(os.environ.get("CEPH_FLOWSETTLE", 0.12))   # all eight feet down this long before the even set lifts
    T_E = T_LAND0 + T_SW_L04                       # even legs (0, 2, 4, 6) arrive on the floor together
    T_TOUCH = T_E + float(os.environ.get("CEPH_FLOWTD", 0.05))   # the descent ends as the feet arrive: no floating on light feet
    T_XFER = float(os.environ.get("CEPH_FLOWXFER", 0.45))                                  # the odd claw-props hand the weight to the even feet
    T_O0 = T_TOUCH + float(os.environ.get("CEPH_FLOWGAP", 0.1))   # odd arms (1, 3, 5, 7) start folding down
    T_O = T_O0 + T_SW                              # ... and land: the trot starts here
    T_LAND_PAIRS = T_O0; T_PAIRS_END = T_O
if RUN:
    T_RUN0 = T_PAIRS_END + (FLOW_SETTLE if FLOW else 0.6)     # stop-and-go: all feet down + a short settle, EDF still on
    _go = 2 * RUN_ACC + RUN_CRUISE                    # time with the body moving
    T_CR = RUN_NC * RUN_TCC                           # the cruise leg before the sprint
    RUN_LEN = T_CR + float(np.ceil((_go + RUN_TC) / RUN_TC - 1e-9) * RUN_TC)    # whole cycles; the last one steps the feet home
    # swing schedule: SW[i] = (lift time, touch time) of every swing of leg i, in seconds into the run
    SW = [[] for _ in range(8)]
    for i in range(8):
        for c in range(RUN_NC):
            SW[i].append(((c + RUN_SC[i]) * RUN_TCC, (c + RUN_SC[i] + 1 - RUN_DUTYC) * RUN_TCC))
        for c in range(int(round((RUN_LEN - T_CR) / RUN_TC))):
            SW[i].append((T_CR + (c + RUN_S[i]) * RUN_TC, T_CR + (c + RUN_S[i] + 1 - RUN_DUTY) * RUN_TC))
    SW = [np.array(x) for x in SW]
    T_RUN1 = T_RUN0 + RUN_LEN
    T_END = T_RUN1 + 2.4
else:
    T_RUN0 = T_RUN1 = RUN_LEN = None


def run_v(tr):
    """Planned body speed tr seconds into the run: minimum-jerk up (from the hand-over speed when the landing flows
    into the run), cruise, minimum-jerk down."""
    v0 = V_H if FLOW else 0.0
    if tr < T_CR: return v0 + (RUN_VC - v0) * mj(tr / 0.5)          # six feet down
    ts = tr - T_CR; vb = RUN_VC if RUN_NC else v0
    if ts < RUN_ACC: return vb + (RUN_V - vb) * mj(ts / RUN_ACC)
    if ts < RUN_ACC + RUN_CRUISE: return RUN_V
    return RUN_V * (1 - mj((ts - RUN_ACC - RUN_CRUISE) / RUN_ACC))


def leg_phase(i, tr):
    """(swing index or -1, f): f runs 0 -> 1 over a stance and 1 -> 0 over the swing that follows it."""
    sw = SW[i]; k = int(np.searchsorted(sw[:, 0], tr + 1e-9)) - 1
    if k >= 0 and tr < sw[k, 1] - 1e-9:
        return k, 1 - (tr - sw[k, 0]) / (sw[k, 1] - sw[k, 0])
    pe = sw[k, 1] if k >= 0 else 0.0; ns = sw[k + 1, 0] if k + 1 < len(sw) else RUN_LEN
    return -1, float(np.clip((tr - pe) / max(ns - pe, 1e-6), 0, 1))


if RUN:
    _tg = np.linspace(0, RUN_LEN, int(RUN_LEN / 0.002) + 1); _vg = np.array([run_v(x) for x in _tg])
    _X0 = V_H * (T_RUN0 - T_LAND0) if FLOW else 0.0      # planned travel between the start of the reach and the trot
    _xg = _X0 + np.concatenate([[0], np.cumsum(0.5 * (_vg[1:] + _vg[:-1]) * np.diff(_tg))])
    run_x = lambda tr: float(np.interp(tr, _tg, _xg))
    RUN_DIST = float(_xg[-1] - _X0)


def land_dur(i):
    """Duration of leg i's landing swing."""
    if FLOW: return (T_SW_L04 + FLOW_LEAD if i in FLOW_FIRST else T_SW_L04 - FLOW_STAG) if i % 2 == 0 else T_SW
    return T_SW_L04 if i in (0, 4) else T_SW_LAND


def land_t(i):
    """Start time of leg i's landing swing."""
    if FLOW: return (T_LAND0 - FLOW_LEAD if i in FLOW_FIRST else T_LAND0 + FLOW_STAG) if i % 2 == 0 else T_O0
    if i == 0: return T_LAND0
    if i == 4: return T_LAND4
    return T_LAND_PAIRS + (2 - [k for k, pr in enumerate(PAIRS) if i in pr][0]) * STAG_L


class Plan:
    """Precomputes joint targets for all arms on a 100 Hz grid with IK for stance legs during the walk."""

    def __init__(self):
        self.t = np.arange(0, T_END + 0.01, 0.01)
        n = len(self.t)
        self.Q = np.zeros((n, 8, C.NJ)); self.body = np.zeros((n, 3))
        feet0 = []
        for i in range(8):
            f, _ = C.tip_point(i, Q_STAND, np.array([0, 0, H_STAND])); feet0.append(f)
        feet0 = np.array(feet0)
        qprev = np.tile(Q_STAND, (8, 1))
        v = STRIDE / (8 * SLOT)
        self.home_run = feet0 - RUN_TUCK * np.c_[feet0[:, :2] / np.linalg.norm(feet0[:, :2], axis=1)[:, None], np.zeros(8)]
        self.rp = feet0.copy(); self.rs = [None] * 8; qrun = np.tile(Q_STAND, (8, 1))     # run: stance spots, swings, IK seeds
        if FLOW:      # first stance spots (plan frame: x = 0 where the body is when the even legs start to reach)
            for i in range(8):
                x_up = run_x(SW[i][0, 0])      # body x when this foot first lifts in the gait
                if i % 2 == 0:    # even feet stand from T_E until their first swing: the body passes over them at half way
                    self.rp[i] = self.home_run[i] + [(V_H * (T_E - T_LAND0) + x_up) / 2, 0, 0]
                else:             # odd feet land at T_O and stand until their first swing
                    self.rp[i] = self.home_run[i] + [(V_H * (T_O - T_LAND0) + x_up) / 2, 0, 0]
        for j, t in enumerate(self.t):
            # ---- body plan (only meaningful on the ground)
            if T_WALK0 <= t < T_WALK1:
                bx = v * (t - T_WALK0)
            else:
                bx = v * (T_WALK1 - T_WALK0) if t >= T_WALK1 else 0.0
            bz = H_STAND
            self.body[j] = [bx, 0, bz]
            for i in range(8):
                if t < T_WALK1 + 0.4:
                    # walking: feet in world; swing in slots
                    tc = t - T_WALK0
                    foot = feet0[i].copy()
                    if tc > 0:
                        cyc = min(int(tc // (8 * SLOT)), N_CYC)
                        slot = ORDER.index(i)
                        ts = tc - cyc * 8 * SLOT - slot * SLOT
                        done = cyc + (1 if (cyc < N_CYC and ts >= SWING) else 0)
                        foot[0] += STRIDE * done
                        if cyc < N_CYC and 0 <= ts < SWING:
                            u = ts / SWING
                            foot[0] += STRIDE * smooth(u); foot[2] += LIFT * np.sin(np.pi * u)
                    q = C.ik(i, foot, np.array([0, 0, -1.0]), qprev[i], Q_STAND, np.array([bx, 0, bz]))
                    self.Q[j, i] = q; qprev[i] = q
                elif FLOW and T_LAND0 <= t < T_RUN0:
                    self.Q[j, i] = self.flow_target(i, t, qrun, qprev[i]); self.body[j] = [V_H * (t - T_LAND0), 0, bz]
                elif RUN and t >= T_RUN0:
                    xb = run_x(min(t - T_RUN0, RUN_LEN))
                    foot = self.run_foot(i, min(t - T_RUN0, RUN_LEN), feet0[i])
                    qrun[i] = C.ik(i, foot, np.array([0, 0, -1.0]), qrun[i], Q_STAND, np.array([xb, 0, bz]))
                    self.Q[j, i] = qrun[i]; self.body[j] = [xb, 0, bz]
                else:
                    self.Q[j, i] = self.arm_target(i, t, qprev[i])

    def flow_target(self, i, t, qrun, q_fly):
        """Running landing: leg i comes down on the reversed take-off unfurl and, over the last 55 % of that reach,
        blends onto its first stance spot, which is fixed on the floor while the body moves on.  So the foot arrives
        already sweeping backward at ground speed, and the leg is in its stride the moment it touches."""
        u = (t - land_t(i)) / land_dur(i)
        if u <= 0:
            return self.arm_target(i, t, q_fly)
        qp = tuck_path(1 - min(u, 1.0))
        w = mj((u - 0.45) / 0.55)
        if w <= 0:
            return qp
        qrun[i] = C.ik(i, self.rp[i], np.array([0, 0, -1.0]), qrun[i], Q_STAND, np.array([V_H * (t - T_LAND0), 0, H_STAND]))
        return qp + w * (qrun[i] - Q_STAND) if u < 1 else qrun[i].copy()

    def run_foot(self, i, tr, home):
        """World foot target of leg i, tr seconds into the run (the run starts at x = 0 with the feet on their stand
        spots).  Even legs swing in the first (1 - duty) of each cycle, odd legs half a cycle later.  A swing goes
        from where the foot stood to the spot that will be under its stand position in mid-stance."""
        sw = SW[i]; k = int(np.searchsorted(sw[:, 0], tr + 1e-9)) - 1
        if k >= 0 and tr < sw[k, 1] - 1e-9 and tr < RUN_LEN - 1e-9:
            if self.rs[i] is None or self.rs[i][0] != k:
                last = k + 1 >= len(sw)
                t_next = RUN_LEN if last else sw[k + 1, 0]              # when this foot lifts again
                hm = home if last else self.home_run[i]                 # the leg's last swing lands on its stand spot
                p1 = hm + np.array([(run_x(min(sw[k, 1], RUN_LEN)) + run_x(min(t_next, RUN_LEN))) / 2, 0, 0])   # under its home at mid-stance
                self.rs[i] = (k, self.rp[i].copy(), p1)
            _, p0, p1 = self.rs[i]
            u = (tr - sw[k, 0]) / (sw[k, 1] - sw[k, 0])
            p = p0 + (p1 - p0) * smooth(u); p[2] = p1[2] + RUN_LIFT * np.sin(np.pi * u)
            return p
        if self.rs[i] is not None:
            self.rp[i] = self.rs[i][2]; self.rs[i] = None
        return self.rp[i].copy()

    def arm_target(self, i, t, q_walk_end):
        if i == 0:
            t_up, t_dn = T_LEG0[0], T_LAND0
        elif i == 4:
            t_up, t_dn = T_L4, T_LAND4
        else:
            p = [k for k, pr in enumerate(PAIRS) if i in pr][0]
            t_up, t_dn = PAIR_START[p], land_t(i)
        sw_up = T_SW_04 if (TAKEOFF == "v7" and i in (0, 4)) else T_SW * (HAND_SLOW if i in HAND_ARMS else 1.0)
        if FLOW: t_dn = land_t(i)
        u_up = (t - t_up) / sw_up; u_dn = (t - t_dn) / land_dur(i)
        if u_dn > 0:
            return (_path_v6 if (TAKEOFF == "v7" and not LAND7) else tuck_path)(1 - min(u_dn, 1.0))
        if u_up <= 0:
            return q_walk_end
        return tuck_path(min(u_up, 1.0))

    def at(self, t):
        j = min(int(t / 0.01), len(self.t) - 2); a = (t - self.t[j]) / 0.01
        return self.Q[j] * (1 - a) + self.Q[j + 1] * a


def winch(t):
    """Line tension: tight on the ground, firm for take-off/flight, soft for the airborne approach (legs 0 + 4 meet the
    floor compliant), back to firm at touch-down and tight once all feet are down.  The N20 worm winch ramps in ~0.5 s."""
    Tt, Tf, Ts = C.T_LINE["tight"], C.T_LINE["firm"], C.T_LINE["soft"]
    if t < T_TO: return Tt
    if t < T_TO + 0.5: return Tt + (Tf - Tt) * (smooth if TAKEOFF == "v5" else mj)((t - T_TO) / 0.5)
    if t < T_LAND0: return Tf
    if RUN and t >= T_PAIRS_END:                        # all feet down: tight for the run, as for every ground gait
        return Tf + (Tt - Tf) * smooth((t - T_PAIRS_END) / 0.5)
    if LAND7 and not os.environ.get("CEPH_LSOFT"):      # organic landing: firm all the way down, tight at the end
        return Tf if t < T_END - 1.6 else Tf + (Tt - Tf) * smooth((t - T_END + 1.6) / 0.5)
    if t < T_LAND0 + 0.5: return Tf + (Ts - Tf) * smooth((t - T_LAND0) / 0.5)
    if t < T_TOUCH - 0.1: return Ts
    if t < T_TOUCH + 0.4: return Ts + (Tf - Ts) * smooth((t - T_TOUCH + 0.1) / 0.5)
    if t < T_END - 1.6: return Tf
    return Tf + (Tt - Tf) * smooth((t - T_END + 1.6) / 0.5)


def mode(t):
    if t < T_WALK0: return "STAND"
    if t < T_WALK1: return "WALK (ripple gait, 7 feet down)"
    if t < T_TO + T_EDF and TAKEOFF != "v5": return "TAKE-OFF: EDF spool-up"
    if t < T_TO: return "STAND"
    if TAKEOFF == "v5":
        if t < T_UNLOAD: return "TAKE-OFF: legs up in pairs"
        if t < T_HOP: return "TAKE-OFF: unload feet 0 + 4"
        if t < T_LEG0[1]: return "TAKE-OFF: airborne, legs 4 + 0 up"
    elif TAKEOFF == "v7":
        if t < T_UNLOAD: return "TAKE-OFF: arms unfurl in a spiral wave"
        if t < T_HOP: return "TAKE-OFF: fans take the weight"
        if t < T_LEG0[1]: return "TAKE-OFF: lift-off, last arms unfurl"
    else:
        if t < T_UNLOAD: return "TAKE-OFF: legs unfold in a wave"
        if t < T_HOP: return "TAKE-OFF: fans take the weight"
        if t < T_LEG0[1]: return "TAKE-OFF: lift-off, legs 4 + 0 unfold"
    if t < T_HIT1 - 0.3: return "HOVER / CLIMB"
    if t < T_HIT2 + 0.8: return "HOVER: HIT TESTS"
    if t < T_LAND0: return "GLIDE: flying forward, sinking" if (FLOW and t >= T_FWD0) else "DESCEND"
    if FLOW and t < T_RUN0:
        if t < T_TOUCH: return "LANDING: four legs reach for the floor"
        return "TOUCH-DOWN: four feet stride, four arms fold"
    if RUN and t >= T_PAIRS_END:
        if t < T_RUN0: return "LANDED: EDF stays on"
        if t < T_RUN0 + T_CR or _CR: return "RUN: six feet down, legs step in pairs"
        if t < T_RUN1: return "SPRINT: EDF-assisted trot" if RUN_NC else "RUN: EDF-assisted trot"
        if t < T_END - 1.6: return "STOP: EDF spools down"
        return "STAND"
    if LAND7:
        if t < T_TOUCH: return "LANDING: legs 0 + 4 reach down"
        if t < T_PAIRS_END: return "LANDING: touch, legs settle in a wave"
        if t < T_END - 1.6: return "LANDING: EDF spools down"
        return "STAND"
    if t < T_TOUCH: return "LANDING: legs 0 + 4 down, touch"
    if t < T_END - 1.6: return "LANDING: legs down in pairs"
    return "STAND"


# ================================================================== simulation
class Sim:
    def __init__(self):
        self.m = build(); self.d = mujoco.MjData(self.m)
        m, d = self.m, self.d
        self.plan = Plan()
        self.ja = np.array([[m.joint(f"q{i}_{k}a").qposadr[0] for k in range(C.NJ)] for i in range(8)])
        self.jb = np.array([[m.joint(f"q{i}_{k}b").qposadr[0] for k in range(C.NJ)] for i in range(8)])
        self.da = np.array([[m.joint(f"q{i}_{k}a").dofadr[0] for k in range(C.NJ)] for i in range(8)])
        self.cq = {}; self.cd = {}
        for i in range(8):
            for k in range(C.NJ):
                if C.CLUTCH_FRAC[k] > 0:
                    self.cq[i, k] = m.joint(f"c{i}_{k}").qposadr[0]; self.cd[i, k] = m.joint(f"c{i}_{k}").dofadr[0]
        self.cj_ids = {(i, k): m.joint(f"c{i}_{k}").id for (i, k) in self.cq}
        self.pod = [m.body(f"pod{i}").id for i in range(8)]
        self.torso = m.body("torso").id
        self.imp_q = m.joint("impj").qposadr[0]; self.imp_d = m.joint("impj").dofadr[0]
        for i in range(8):
            for k in range(C.NJ):
                d.qpos[self.ja[i, k]] = Q_STAND[k] / 2; d.qpos[self.jb[i, k]] = Q_STAND[k] / 2
        d.qpos[2] = H_STAND + 0.004
        d.ctrl[:] = np.tile(Q_STAND, 8)
        mujoco.mj_forward(m, d)
        self.fan = np.zeros(8); self.edf = 0.0
        self.z_ref = None; self.xy_ref = None; self.z_hop = None; self.wgt = np.zeros(8); self.F_prev = None; self.F_prev_t = -1.0; self.t_in = [None] * 8; self.psi_ref = None
        self.hits = []
        self.prev_dq = np.zeros(m.nv)

    # ---- clutch: implicit spring (joint stiffness) capped at the slip torque
    def clutch(self, T):
        m, d = self.m, self.d
        for (i, k), qa in self.cq.items():
            Ti = C.T_LINE["tight"] if (HAND_TIGHT and i in HAND_ARMS and not (T_LEG0[1] + 0.6 <= d.time < T_DESC)) else T
            tb = C.CLUTCH_FRAC[k] * C.STALL[k] * Ti / C.T_FIRM      # joint-level slip moment (servo-side slip x N_DRIVE)
            kc = tb / (0.3 * D)
            m.jnt_stiffness[self.cj_ids[i, k]] = kc
            phi = d.qpos[qa]
            if kc * abs(phi) > tb:
                d.qfrc_applied[self.cd[i, k]] += np.sign(phi) * (kc * abs(phi) - tb)

    def thrust(self, t):
        m, d = self.m, self.d
        Rb = d.xmat[self.torso].reshape(3, 3); pb = d.xpos[self.torso]; w = d.qvel[3:6]   # body-frame ang vel
        com = d.subtree_com[self.torso].copy()
        # EDF schedule
        if t < T_TO: edf = 0.0
        elif t < T_TO + T_EDF: edf = C.EDF_MAX * (smooth if TAKEOFF == "v5" else mj)((t - T_TO) / T_EDF)
        elif t < T_END - 2.6:
            if TAKEOFF == "v5":
                edf = C.EDF_MAX * (0.8 if T_LEG0[1] + 1.0 < t < T_LAND0 else 1.0)
            else:     # smooth 100 -> 80 % for hover and back for the landing (no thrust steps)
                # (flowing landing: back up only after touch-down, when the claw-props spin down, so the bus never carries both peaks)
                t_back = T_TOUCH if FLOW else T_LAND0 - 1.0
                edf = C.EDF_MAX * (1 - 0.2 * mj((t - T_LEG0[1] - 0.5) / 1.0) + 0.2 * mj((t - t_back) / (0.6 if FLOW else 1.0)))
        elif t < T_END - 1.6: edf = C.EDF_MAX * (1 - smooth((t - (T_END - 2.6)) / 1.0))
        else: edf = 0.0
        if RUN and t >= T_PAIRS_END:                    # EDF share for the run
            edf *= 1 + (RUN_EDF - 1) * mj((t - T_PAIRS_END) / 0.5)
        edf = min(edf, EDF_CAP)
        self.edf = edf
        airborne = T_HOP <= t < T_TOUCH + T_BLEND_L
        ez = Rb[:, 2]
        roll_err = -ez[1]; pitch_err = ez[0]
        if airborne:
            z0 = H_STAND + 0.05
            if self.z_hop is None:
                self.z_hop = pb[2]
            if TAKEOFF != "v5" and t < T_DESC:
                # overlapping minimum-jerk rises: 4 cm to clear the feet, a slow 3 cm while only 6-7 claw-props are
                # up (legs 4 + 0 unfolding), then the main climb once leg 0's fan is coming back
                t_c = T_LEG0[0] + (0.9 if TAKEOFF == "v6" else 0.6)
                zr = (self.z_hop + 0.04 * mj((t - T_HOP) / 0.6)                       # feet clear the floor
                      + 0.03 * mj((t - T_HOP - 0.3) / (t_c - T_HOP))                  # slow rise while legs unfold
                      + (z0 + Z_HOVER_UP - self.z_hop - 0.07) * mj((t - t_c) / (T_LEG0[1] + 1.6 - t_c)))
            elif t < T_LEG0[1]: zr = H_STAND + 0.04 * smooth((t - T_HOP) / 0.4)
            elif t < T_DESC: zr = H_STAND + 0.04 + (z0 + Z_HOVER_UP - H_STAND - 0.04) * smooth((t - T_LEG0[1]) / 1.5)
            elif LAND7:   # one minimum-jerk descent from hover to touch-down
                zf = lambda tt: z0 + Z_HOVER_UP - (Z_HOVER_UP + Z_SINK7) * mj((tt - T_DESC) / (T_TOUCH - T_DESC))
                zr = zf(t); vzr = (zf(t + 0.01) - zf(t - 0.01)) / 0.02      # velocity + accel feed-forward: no tracking lag
                azr = (zf(t + 0.01) - 2 * zr + zf(t - 0.01)) / 1e-4
            elif TAKEOFF == "v5": zr = z0 + Z_HOVER_UP - Z_HOVER_UP * smooth((t - T_DESC) / 2.2) - 0.06 * smooth((t - T_LAND4 - T_SW) / 0.9)
            else:     # v6: final 6 cm drop overlaps leg 4's lowering, so the 6-fan phase is 0.5 s shorter
                zr = z0 + Z_HOVER_UP - Z_HOVER_UP * mj((t - T_DESC) / 2.2) - 0.06 * mj((t - T_LAND4 - 0.5 * T_SW_LAND) / (T_TOUCH - T_LAND4 - 0.5 * T_SW_LAND))
            if self.xy_ref is None:
                self.xy_ref = com[:2].copy()
            vz = d.qvel[2] - (vzr if (LAND7 and t >= T_DESC) else 0.0)
            vr = np.zeros(2); ar = np.zeros(2)
            if FLOW and t >= T_FWD0:      # glide: the position reference moves along the body's heading (velocity + accel feed-forward)
                hd = Rb[:2, 0] / np.linalg.norm(Rb[:2, 0]); sg = (t - T_FWD0) / T_FWD_ACC
                vr = V_H * mj(sg) * hd; ar = V_H * (mj(sg + 1e-3) - mj(sg - 1e-3)) / (2e-3 * T_FWD_ACC) * hd
                self.xy_ref = self.xy_ref + vr * DT
            exy = self.xy_ref - com[:2]; vxy = d.qvel[0:2] - vr
            tx = np.clip(KXY[0] * exy[0] - KXY[1] * vxy[0] + ar[0] / C.G, -0.10, 0.10); ty = np.clip(KXY[0] * exy[1] - KXY[1] * vxy[1] + ar[1] / C.G, -0.10, 0.10)
            if LAND7 and t >= T_DESC: vz -= azr / 3.5
            F_need = C.M_ROBOT * (C.G + 4.0 * (zr - com[2] + (com[2] - pb[2])) - 3.5 * vz) / max(ez[2], 0.7) - edf * ez[2]
        else:
            tx = ty = 0.0; F_need = None
        wW = Rb @ w
        # on two feet the robot is an inverted pendulum about the foot line (m g h ~ 40 N m/rad): stiffer gains there.
        # v6 blends ground -> flight gains and collective over T_BLEND after lift-off instead of switching.
        bl = 1.0 if (not airborne or TAKEOFF == "v5" or t >= T_HOP + T_BLEND) else mj((t - T_HOP) / T_BLEND)
        if not airborne:
            bl = 0.0
        elif LAND7 and t >= T_TOUCH:      # flight -> ground blend after touch-down
            bl = 1.0 - mj((t - T_TOUCH) / T_BLEND_L); tx *= bl; ty *= bl
        gb = bl
        if FLOW and FLOW_STIFF > 0 and airborne and t >= T_E - FLOW_STIFF:
            gb = min(bl, 1.0 - mj((t - (T_E - FLOW_STIFF)) / FLOW_STIFF))
        kp, kd = 60.0 + (14.0 - 60.0) * gb, 8.0 + (4.5 - 8.0) * gb
        Mx = -kp * (roll_err + ty) - kd * wW[0]
        My = -kp * (pitch_err - tx) - kd * wW[1]
        # EDF moment about the COM (it acts along the body axis through the torso origin)
        M_edf = np.cross(pb - com, edf * ez)
        # fan permission: v5 on/off at 25 deg from vertical; v6 also ramps the allowed thrust in (see below)
        cz = np.array([d.xmat[self.pod[i]].reshape(3, 3)[2, 0] for i in range(8)])
        v6 = TAKEOFF != "v5" and (t < T_TOUCH or LAND7)   # v6 mixing (attitude first) for take-off, flight and the airborne approach
        if not v6:
            wgt = (cz > np.cos(25 * D)).astype(float)
        else:
            # fade-in by the claw angle relative to the BODY axis (where the arm is in its unfold), so a body tilt
            # does not throttle the fans; the world-frame 25 deg cut stays as the safety fail-safe
            cb = np.array([d.xmat[self.pod[i]].reshape(3, 3)[:, 0] @ Rb[:, 2] for i in range(8)])
            wgt = np.clip((cb - np.cos(25 * D)) / (np.cos(12 * D) - np.cos(25 * D)), 0, 1)
            wgt = wgt * wgt * (3 - 2 * wgt) * (cz > np.cos(25 * D))
            # ... and over at least 0.6 s from the moment the claw axis first comes within 25 deg (spin-up ramp)
            for i in range(8):
                if cz[i] > np.cos(25 * D):
                    if self.t_in[i] is None: self.t_in[i] = t
                    wgt[i] *= mj((t - self.t_in[i]) / FADE)
                else:
                    self.t_in[i] = None
        on = [i for i in range(8) if wgt[i] > 1e-3]
        self.wgt = wgt
        cmd = np.zeros(8)
        if on:
            n = len(on); n_eff = float(wgt[on].sum())
            light = (C.W_ROBOT - edf - 10.0)                           # feet keep ~10 N
            if F_need is not None and bl < 1.0:
                F_need = (1 - bl) * light + bl * F_need
            if F_need is None:
                if T_UNLOAD <= t < T_HOP:
                    F_need = n_eff * FAN_BASE + (light - n_eff * FAN_BASE) * (smooth if TAKEOFF == "v5" else mj)((t - T_UNLOAD) / T_UNLOAD_DUR)
                elif FLOW and t >= T_TOUCH:
                    F_need = C.W_ROBOT - edf        # capped below: the odd claw-props hand the weight to the even feet
                elif LAND7 and t >= T_TOUCH:
                    # the claw-props still up carry what the feet already down should not (~10 N per foot)
                    n_down = sum(1 for k in range(8) if (t - land_t(k)) / (T_SW_L04 if k in (0, 4) else T_SW_LAND) > 0.85)
                    F_need = max(n_eff * FAN_BASE, C.W_ROBOT - edf - LAND_FOOT * n_down)
                elif T_TOUCH <= t < T_PAIRS_END:
                    F_need = light + (n * FAN_BASE - light) * smooth((t - T_TOUCH) / (T_LAND_PAIRS - T_TOUCH))
                else:
                    F_need = n_eff * FAN_BASE
                if TAKEOFF != "v5" and T_TO <= t < T_HOP:
                    # v6 wave: the fans that are up take whatever the feet still on the floor should not carry
                    # (target ~10 N per foot), so the two last stance legs are not loaded while pairs overlap
                    n_down = sum(1 for k in range(8) if self.leg_u(k, t) < 0.15)
                    F_need = max(F_need, C.W_ROBOT - edf - 10.0 * n_down)
            if FLOW and t >= T_TOUCH:
                F_need = min(F_need, (C.W_ROBOT - edf) * (1 - mj((t - T_TOUCH) / T_XFER)))
            if (TAKEOFF != "v5" and T_TO <= t < T_LEG0[1] + 0.6) or (LAND7 and t >= T_DESC and not (FLOW and t >= T_TOUCH)):
                # v6 take-off / v7 landing: rate-limit the collective (40 N/s); attitude corrections stay fast
                if self.F_prev is not None and t - self.F_prev_t > 3 * DT: self.F_prev = None
                self.F_prev_t = t
                if self.F_prev is not None:
                    F_need = self.F_prev + np.clip(F_need - self.F_prev, -40.0 * DT, 40.0 * DT)
                self.F_prev = F_need
            A = np.zeros((3, n))
            fmax = F_MAX_I[on] * wgt[on]
            for j, i in enumerate(on):
                ax = d.xmat[self.pod[i]].reshape(3, 3)[:, 0]; r = d.xpos[self.pod[i]] + ax * BLADE_I[i] - com
                mo = np.cross(r, ax)
                A[:, j] = [ax[2], mo[0], mo[1]]
            b = np.array([F_need, Mx - M_edf[0], My - M_edf[1]])
            if not v6:
                free = np.ones(n, bool); F = np.full(n, F_need / n)
                for _ in range(5):
                    Af = A[:, free]; fixed = A[:, ~free] @ F[~free]
                    wf = wgt[on][free]
                    F0 = wf * (F_need - fixed[0]) / max(wf.sum(), 1e-6)
                    F[free] = F0 + (np.diag(wf) @ np.linalg.pinv(Af @ np.diag(wf))) @ (b - fixed - Af @ F0)
                    over = (F > fmax + 1e-9) | (F < 0)
                    if not over.any(): break
                    F = np.clip(F, 0, fmax); free &= ~over
                    if not free.any(): break
                F = np.clip(F, 0, fmax)
            else:
                F = self.allocate(A, b, wgt[on], fmax)
                if YAW and airborne and t < T_TOUCH and n >= 4:
                    psi = np.arctan2(Rb[1, 0], Rb[0, 0])
                    if self.psi_ref is None: self.psi_ref = psi
                    e = (psi - self.psi_ref + np.pi) % (2 * np.pi) - np.pi
                    Mz = -YAW_KP * np.clip(e, -0.6, 0.6) - YAW_KD * wW[2]
                    c = np.array([np.cross(d.xpos[self.pod[i]] + d.xmat[self.pod[i]].reshape(3, 3)[:, 0] * BLADE_I[i] - com,
                                           d.xmat[self.pod[i]].reshape(3, 3)[:, 0])[2] - SPIN[i] * KQ[i] * d.xmat[self.pod[i]].reshape(3, 3)[2, 0] for i in on])
                    nv = c - np.linalg.pinv(A) @ (A @ c)                 # yaw direction that leaves lift, roll and pitch alone
                    g = float(c @ nv)
                    if g > 1e-6:
                        dF = nv * (Mz - float(c @ F)) / g
                        sc = min(1.0, YAW_DF / max(np.abs(dF).max(), 1e-9))
                        for Fi, di, mx in zip(F, dF, fmax):                # stay inside 0 .. ceiling
                            if di > 1e-9: sc = min(sc, max(mx - Fi, 0.0) / di)
                            elif di < -1e-9: sc = min(sc, max(Fi, 0.0) / -di)
                        F = F + sc * dF
            for j, i in enumerate(on):
                cmd[i] = F[j]
        self.fan += (cmd - self.fan) * min(1.0, DT / 0.04)
        self.sat = int(np.sum((cmd >= F_MAX_I - 1e-6) & (wgt > 0.99)))
        d.xfrc_applied[:] = 0
        for i in range(8):
            if self.fan[i] > 1e-3:
                R = d.xmat[self.pod[i]].reshape(3, 3)
                f = self.fan[i] * R[:, 0]
                d.xfrc_applied[self.pod[i], :3] = f
                d.xfrc_applied[self.pod[i], 3:] = np.cross(R[:, 0] * BLADE_I[i] + d.xpos[self.pod[i]] - d.xipos[self.pod[i]], f)
                if YAW: d.xfrc_applied[self.pod[i], 3:] -= SPIN[i] * KQ[i] * f                # the prop's drag torque, about its axis
        d.xfrc_applied[self.torso, :3] += edf * ez
        d.xfrc_applied[self.torso, 3:] += np.cross(pb - d.xipos[self.torso], edf * ez)

    @staticmethod
    def allocate(A, b, w, fmax):
        """Attitude-first mixing (v6): F = c u + alpha Fm, where u (weighted min-norm) gives pure collective and Fm gives
        the demanded roll/pitch moments with zero net thrust.  Keep alpha = 1 and the largest collective c <= demand
        that fits 0 <= F <= fmax; only if no c fits, scale the moment demand down (bisection)."""
        Wd = np.diag(np.maximum(w, 1e-3))
        P = Wd @ np.linalg.pinv(A @ Wd)
        u = P @ np.array([1.0, 0, 0]); Fm = P @ np.array([0.0, b[1], b[2]])
        def c_range(al):
            lo, hi = -np.inf, np.inf
            for ui, fi, mx in zip(u, al * Fm, fmax):
                if abs(ui) < 1e-9:
                    if fi < -1e-9 or fi > mx + 1e-9: return None
                    continue
                a1, a2 = (0 - fi) / ui, (mx - fi) / ui
                lo, hi = max(lo, min(a1, a2)), min(hi, max(a1, a2))
            return (lo, hi) if lo <= hi else None
        al, r = 1.0, c_range(1.0)
        if r is None:
            a_lo, a_hi = 0.0, 1.0
            for _ in range(20):
                m = 0.5 * (a_lo + a_hi)
                if c_range(m) is None: a_hi = m
                else: a_lo = m
            al, r = a_lo, c_range(a_lo)
        if r is None:
            return np.clip(b[0] * u, 0, fmax)
        c = float(np.clip(b[0], r[0], r[1]))
        return np.clip(c * u + al * Fm, 0, fmax)

    def leg_u(self, i, t):
        """Take-off swing progress of leg i at time t (0 = on the floor, 1 = in the flight pose)."""
        t_up = T_LEG0[0] if i == 0 else (T_L4 if i == 4 else PAIR_START[[k for k, pr in enumerate(PAIRS) if i in pr][0]])
        sw = T_SW_04 if (TAKEOFF == "v7" and i in (0, 4)) else T_SW * (HAND_SLOW if i in HAND_ARMS else 1.0)
        return float(np.clip((t - t_up) / sw, 0, 1))

    def impactor(self, t):
        d = self.d
        for (th, arm, kind) in ((T_HIT1, 2, "side"), (T_HIT2, 6, "radial")):
            if t >= th - 0.03 and not any(h[0] == th for h in self.hits):
                pc = d.geom(f"prop{arm}").xpos.copy()
                az = np.radians(22.5 + 45 * arm)
                rad = np.array([np.cos(az), np.sin(az), 0]); tan = np.array([-np.sin(az), np.cos(az), 0])
                u = tan if kind == "side" else -rad
                start = pc - u * 0.18 + (rad * 0.6 * DISC_I[arm] if kind == "side" else 0)
                d.qpos[self.imp_q:self.imp_q + 3] = start
                d.qpos[self.imp_q + 3:self.imp_q + 7] = [1, 0, 0, 0]
                d.qvel[self.imp_d:self.imp_d + 3] = u * 6.0; d.qvel[self.imp_d + 3:self.imp_d + 6] = 0
                self.hits.append((th, arm, kind))
        if self.hits and t > self.hits[-1][0] + 0.25:
            d.qpos[self.imp_q:self.imp_q + 3] = [0, 0, -5]; d.qvel[self.imp_d:self.imp_d + 6] = 0
        d.qfrc_applied[self.imp_d + 2] += 0.2 * C.G          # impactor flies straight (gravity compensated)

    def run(self, fps=30):
        m, d = self.m, self.d
        frames = []
        nxt = 0.0
        segs = [("stand", 0, T_WALK0), ("walk", T_WALK0, T_WALK1), ("take-off", T_TO, T_LEG0[1] + 0.6),
                ("hover", T_LEG0[1] + 0.6, T_HIT1 - 0.05), ("hit side", T_HIT1 - 0.05, T_HIT1 + 1.0),
                ("hit radial", T_HIT2 - 0.05, T_HIT2 + 1.0), ("landing", T_DESC, T_RUN0 if RUN else T_END)]
        if RUN:
            segs += ([("cruise", T_RUN0, T_RUN0 + T_CR), ("sprint", T_RUN0 + T_CR, T_RUN1)] if RUN_NC else [("run", T_RUN0, T_RUN1)]) + [("stop", T_RUN1, T_END)]
        segs = [s for s in segs if s[2] > s[1]]
        segp = {s[0]: dict(servo=np.zeros((8, C.NJ)), gear=np.zeros((8, C.NJ)), slip=np.zeros((8, C.NJ)), tilt=0.0, sat=0, fan=0.0,
                         rms=np.zeros((8, C.NJ)), n=0, env=0.0, n_env=0, wmax=0.0, tip=0.0)
                for s in segs}
        # datasheet torque-speed line at 12 V: speed available = no-load speed x (1 - load / stall)
        W0 = np.radians([451.0 if C.SERVO[k] == "STS3250" else 270.0 for k in range(C.NJ)])
        self.x_run = [None, None]; self.h_run = [None, None]
        t0 = time.time()
        dq_prev = d.qvel.copy()
        while d.time < T_END:
            t = d.time
            d.ctrl[:] = self.plan.at(t).ravel()
            if RUN and RUN_HEAD > 0 and self.h_run[0] is not None and t < T_RUN1 - RUN_TC:
                # heading hold: every stance leg turns its root yaw (j1) a little as it sweeps, so each stride turns the
                # body back toward the heading the run started with; the leg lets go of the offset in its swing
                Rh = d.xmat[self.torso].reshape(3, 3); h0 = self.h_run[0]
                err = np.arctan2(h0[0] * Rh[1, 0] - h0[1] * Rh[0, 0], h0[0] * Rh[0, 0] + h0[1] * Rh[1, 0])
                dj = 2.4 * float(np.clip(RUN_HEAD * err, -1.5 * D, 1.5 * D))       # j1 turn for that body turn (foot r 0.36 m, j1 axis r 0.21 m)
                for i in range(8):
                    d.ctrl[i * C.NJ + 1] += dj * leg_phase(i, t - T_RUN0)[1]
            d.qfrc_applied[:] = 0
            self.clutch(winch(t))
            self.thrust(t)
            self.impactor(t)
            mujoco.mj_step(m, d)
            qacc = (d.qvel - dq_prev) / DT; dq_prev = d.qvel.copy()
            frc = np.abs(d.actuator_force.reshape(8, C.NJ))
            servo = frc / C.STALL
            gear = (frc + C.ARMATURE * np.abs(qacc[self.da]) * 2) / C.GEAR_LIMIT      # joint level; joint acc = 2 x pivot-A acc
            slip = np.zeros((8, C.NJ))
            for (i, k), qa in self.cq.items():
                slip[i, k] = abs(d.qpos[qa])
            Rb = d.xmat[self.torso].reshape(3, 3)
            tilt = np.degrees(np.arccos(np.clip(Rb[2, 2], -1, 1)))
            for nm, a, b in segs:
                if a <= t < b:
                    sp = segp[nm]
                    np.maximum(sp["servo"], servo, out=sp["servo"]); np.maximum(sp["gear"], gear, out=sp["gear"])
                    np.maximum(sp["slip"], slip, out=sp["slip"]); sp["tilt"] = max(sp["tilt"], tilt)
                    sp["sat"] = max(sp["sat"], int(self.sat)); sp["fan"] = max(sp["fan"], float(self.fan.max()))
                    sp["rms"] += (frc / C.RATED) ** 2; sp["n"] += 1
                    wj = np.abs(d.qvel[self.da]) * 2                       # joint speed (the joint is two half-pivots)
                    over = wj - W0 * (1 - np.minimum(servo, 1.0))          # rad/s beyond the torque-speed line
                    sp["env"] = max(sp["env"], float(over.max())); sp["n_env"] += int(over.max() > np.radians(5.0))
                    sp["wmax"] = max(sp["wmax"], float(wj.max()))
            if RUN:
                for e, te in enumerate((T_RUN0, T_RUN1)):
                    if self.x_run[e] is None and t >= te:
                        self.x_run[e] = d.qpos[0:2].copy(); self.h_run[e] = Rb[:2, 0] / np.linalg.norm(Rb[:2, 0])
            if t >= nxt - 1e-9:
                frames.append(dict(t=t, qpos=d.qpos.copy(), fan=self.fan.copy(), edf=self.edf, T=winch(t), vxy=float(np.hypot(d.qvel[0], d.qvel[1])),
                                   servo=servo.max(), gear=gear.max(), slip=np.degrees(slip.max()), tilt=tilt,
                                   servo_arm=servo.max(1), slip_arm=np.degrees(slip.max(1))))
                hit_near = any(abs(t - h) < 0.35 for h in (T_HIT1, T_HIT2))
                nxt += (1 / (fps * 10)) if hit_near else 1 / fps
        print(f"sim {T_END:.1f} s in {time.time() - t0:.0f} s wall")
        return frames, segp


def summarize(segp):
    rows = []
    for nm, sp in segp.items():
        i, k = np.unravel_index(sp["servo"].argmax(), sp["servo"].shape)
        ig, kg = np.unravel_index(sp["gear"].argmax(), sp["gear"].shape)
        rows.append(dict(seg=nm, servo=float(sp["servo"].max()), servo_at=f"arm{i} j{k}", gear=float(sp["gear"].max()),
                         gear_at=f"arm{ig} j{kg}", slip=float(np.degrees(sp["slip"].max())), tilt=float(sp["tilt"]),
                         fan_max=float(sp["fan"]), sat=int(sp["sat"]),
                         rms_rated=float(np.sqrt(sp["rms"] / max(sp["n"], 1)).max()),
                         speed_over=float(np.degrees(max(sp["env"], 0.0))), over_share=sp["n_env"] / max(sp["n"], 1),
                         joint_speed=float(np.degrees(sp["wmax"]))))
    return rows


if __name__ == "__main__":
    S = Sim()
    print(f"model: nq {S.m.nq} nv {S.m.nv} nbody {S.m.nbody} | robot {C.M_ROBOT:.2f} kg | fan max {F_MAX:.1f} N ({CASE}) | "
          f"T_END {T_END:.1f} s | six-claw-prop load {SIX_FAN_LOAD*100:.0f} %")
    frames, segp = S.run()
    rows = summarize(segp)
    for r in rows:
        print(f"{r['seg']:11s} servo {r['servo']:.2f}x stall ({r['servo_at']}) | gear {r['gear']:.2f} ({r['gear_at']}) | "
              f"rms/rated {r['rms_rated']:.2f} | slip {r['slip']:.1f} deg | tilt {r['tilt']:.1f} | fan max {r['fan_max']:.1f} N | saturated fans {r['sat']}"
              f" | joint speed {r['joint_speed']:.0f} deg/s, {r['speed_over']:.0f} deg/s over the torque-speed line ({r['over_share']*100:.1f} % of the time)")
    run_info = {}
    if RUN:
        dx = S.x_run[1] - S.x_run[0]; h0, h1 = S.h_run          # displacement along / across the heading the run started with
        fwd = float(dx @ h0); side = float(dx @ np.array([-h0[1], h0[0]]))
        turn = float(np.degrees(np.arctan2(h0[0] * h1[1] - h0[1] * h1[0], h0 @ h1)))
        tt = np.array([f["t"] for f in frames]); vv = np.array([f["vxy"] for f in frames])
        cr = (tt > T_RUN0 + T_CR + RUN_ACC) & (tt < T_RUN0 + T_CR + RUN_ACC + RUN_CRUISE)
        if RUN_NC:
            cc = (tt > T_RUN0 + 0.6) & (tt < T_RUN0 + T_CR)
            print(f"cruise (six feet down): planned {RUN_VC:.2f} m/s, mean {vv[cc].mean():.2f} m/s for {T_CR:.1f} s")
        ho = (tt > T_DESC + 1.2) & (tt < T_RUN0 + RUN_ACC)        # from the glide to the trot: does the body ever stop?
        print(f"hand-over ({'flowing' if FLOW else 'stop-and-go'}): ground speed min {vv[ho].min():.3f}, mean {vv[ho].mean():.3f} m/s between "
              f"t = {T_DESC + 1.2:.1f} and {T_RUN0 + RUN_ACC:.1f} s; hover -> first trot step {T_RUN0 - T_DESC:.2f} s")
        run_info = dict(flow=FLOW, handover_min_v=float(vv[ho].min()), handover_mean_v=float(vv[ho].mean()), hover_to_trot_s=T_RUN0 - T_DESC,
                        asked_m=RUN_DIST, went_m=fwd, sideways_m=side, turned_deg=turn, cruise_asked=RUN_V, cruise_mean=float(vv[cr].mean()),
                        cruise_max=float(vv[cr].max()), cycle_s=RUN_TC, duty=RUN_DUTY, edf_share=RUN_EDF, t_run=[T_RUN0, T_RUN1])
        print(f"run: asked {RUN_DIST:.2f} m at {RUN_V:.2f} m/s, went {fwd:.2f} m forward, {side*100:+.1f} cm sideways, turned {turn:+.1f} deg, "
              f"cruise mean {run_info['cruise_mean']:.2f} m/s; cycle {RUN_TC:.2f} s, duty {RUN_DUTY:.2f}, EDF share {RUN_EDF:.2f}")
    tag = ("" if TAKEOFF == "v7" else "_" + TAKEOFF) + ("_land6" if (TAKEOFF == "v7" and LANDING != "v7") else "")
    tag += ("" if RUN else "_walkfly") + ("_xl2p" if BUILD == "current" else "") + ("_stopgo" if (RUN and not FLOW) else "") + ("_cruise" if (RUN and _CR) else "") + ("_trot" if (RUN and RUN_GAIT == "trot") else "") + ("_h3" if HAND3 else "")
    tag += ("_" + os.environ["CEPH_TAG"]) if os.environ.get("CEPH_TAG") else ""
    np.savez_compressed(f"sim4_{CASE}{tag}.npz", t=np.array([f["t"] for f in frames]), qpos=np.array([f["qpos"] for f in frames]),
                        fan=np.array([f["fan"] for f in frames]), edf=np.array([f["edf"] for f in frames]),
                        T=np.array([f["T"] for f in frames]), servo=np.array([f["servo"] for f in frames]),
                        gear=np.array([f["gear"] for f in frames]), slip=np.array([f["slip"] for f in frames]),
                        tilt=np.array([f["tilt"] for f in frames]), servo_arm=np.array([f["servo_arm"] for f in frames]),
                        slip_arm=np.array([f["slip_arm"] for f in frames]), vxy=np.array([f["vxy"] for f in frames]))
    json.dump(dict(case=CASE, mission=MISSION, build=BUILD or "6 in, 1 pack, ideal supply", takeoff=TAKEOFF, rows=rows, robot_kg=C.M_ROBOT, fan_max=F_MAX, six_fan_load=SIX_FAN_LOAD, run=run_info),
              open(f"sim4_{CASE}{tag}.json", "w"), indent=1)
