"""C1-current rough estimate. Arms-as-blades coax, 4 knuckle arm-legs, hub-motor roll.
Tags: [repo] from cephalo0 notes, [calc] formula shown, [guessed] assumption.
Run: python3 rough.py
"""
import math
RHO, G = 1.2, 9.81
PACK_WH, BUS_FIXED_W, ETA = 60.0, 30.0, 0.83

# ---------------- 1. MASS BUDGET ----------------
# raw 5.140 kg and closed-loop 5.421 kg are [repo body3]; 5.3 kg is the study start point.
M_BASE = 5.30                       # [repo] start point
items = {                           # kg ; every split is [guessed] except pack and the total
 "shell + 4 knuckle arms (blades/legs) + hinges": 1.55,
 "leg servos: 4 crank + 4 winch":                  0.55,
 "flight motors (2 outrunners)":                   0.80,
 "ESCs + housings + plates":                       0.30,
 "mast + bearings":                                0.30,
 "slip ring (8 rings) + rotor boards":             0.30,
 "control mech: battery XY stage + park pins":     0.45,
 "pack 8S 2.7Ah (criteria value)":                 0.44,
 "avionics + wiring":                              0.20,
 "ballast + straps + other":                       0.00,
}
raw_listed = sum(items.values())
items["unallocated to close to repo raw 5.140"] = 5.140 - raw_listed
items["repo mass margin to 5.30"] = M_BASE - 5.140
SLUG = 0.80                         # [guessed] concept text
M_A = M_BASE + SLUG                 # Option A (headline)
M_B = M_BASE + 0.0                  # slug-free widened stage variant
print("== MASS (kg) ==")
for k, v in items.items(): print(f"  {k:48s} {v:6.3f}")
print(f"  base total {sum(items.values()):.3f}  | + slug {SLUG:.2f} -> Option A M={M_A:.2f} | slug-free M={M_B:.2f}")
print(f"  delta vs 5.3: A {M_A-5.3:+.2f} kg -> {-1.19*(M_A-5.3):+.2f} min [repo envelope slope], slug-free 0")

# ---------------- 2. HOVER ----------------
R_TIP = 0.33                         # [repo]
A_EFF = math.pi * R_TIP**2           # [calc] one coax disk
def hover(M, k, FM, wh=PACK_WH):
    T = M*G
    Pid = T**1.5/math.sqrt(2*RHO*A_EFF)
    Psh = Pid*k/FM
    bus = Psh/ETA + BUS_FIXED_W
    return T, Pid, Psh, bus, wh*60/bus
print("\n== HOVER == A_eff=%.3f m2" % A_EFF)
for tag, M in (("OptionA", M_A), ("slugfree", M_B)):
    T, Pid, Psh, bus, mn = hover(M, 1.28, 0.45)
    print(f" {tag}: M={M:.2f} T={T:.1f} N Pideal={Pid:.0f} W")
    for FM in (0.45, 0.60):
        for k in (1.0, 1.12, 1.28):
            T, Pid, Psh, bus, mn = hover(M, k, FM)
            print(f"   FM {FM:.2f} k {k:.2f}: shaft {Psh:6.0f} W bus {bus:6.0f} W  {mn:4.2f} min (60Wh)  {hover(M,k,FM,100)[4]:4.2f} min (100Wh)")
    # rpm / torque scaling from repo 5.26 kg: 1744/2045 rpm, 2.74 N m  (T ~ w^2, Q ~ T)
    s = M/5.26
    rA, rB, Q = 1744*math.sqrt(s), 2045*math.sqrt(s), 2.74*s
    print(f"   rpm A {rA:.0f} B {rB:.0f}, Q/rotor {Q:.2f} N m [calc scale from repo 5.26 kg]")
    print(f"   thrust at ESC limit 3.6 N m/rotor: Tmax = {M*G*3.6/Q:.1f} N; Tmax/W = {3.6/Q:.2f}; Tmax/52N = {M*G*3.6/Q/52:.2f}")
vi = math.sqrt(M_A*G/(2*RHO*A_EFF)); drag = 0.5*RHO*vi**2*0.47*math.pi*0.15**2
print(f" body download in wake: vi={vi:.2f} m/s, Cd 0.47 [guessed], D={drag:.2f} N to {drag*1.4**2:.2f} N (wake contraction 1.4)")

# ---------------- 3. CONTROL AUTHORITY ----------------
req = 0.3
m_pack = 0.44
for dx in (0.030,):
    tau_stage = m_pack*G*dx
print("\n== CONTROL ==")
print(f" stage roll/pitch: m g dx = {m_pack}*{G}*0.030 = {tau_stage:.3f} N m (repo 0.13); ratio to 0.3 = {tau_stage/req:.2f}")
yaw = 0.13*3                       # 0.13 N m per 1 % [repo] x +-3 % [guessed]
print(f" yaw: 0.13 N m/% x 3 % = {yaw:.2f} N m; ratio {yaw/req:.2f}")
for M in (M_B, M_A):
    print(f" CG tolerance (M={M:.2f}): {tau_stage/(M*G)*1000:.2f} mm (stage only)")
print(" rotating-joint paths: 2 rotors x (power feed + data pair) = 4 of 8 rings [repo/guessed]; unvalidated attitude loops: 3 (roll, pitch, yaw)")

# ---------------- 4. HINGE LOADS ----------------
# arm mass from rotor inertia: I_A 0.02961, I_B 0.02525 kg m2 [repo body3]; ballast 24 g at 0.32 m on A
I_A, I_B = 0.02961-0.024*0.32**2, 0.02525
rin, rout = 0.04, R_TIP
shape = (rout**3-rin**3)/(3*(rout-rin))       # I = m*shape (uniform rod) [guessed shape]
r_cg = (rin+rout)/2
print("\n== HINGE (uniform-rod arm, [guessed] shape) ==")
for tag, M in (("OptionA", M_A), ("slugfree", M_B)):
    s = math.sqrt(M/5.26)
    for nm, I, rpm0 in (("A", I_A, 1744), ("B", I_B, 2045)):
        m = I/2/shape; w = rpm0*s*2*math.pi/60
        F = m*w*w*r_cg
        print(f" {tag} {nm}: arm m={m:.3f} kg r_cg={r_cg:.3f} rpm={rpm0*s:.0f} F={F:.0f} N ratio {F/1000:.2f}  pin shear {F/2/12.6:.0f} MPa; PETG insert SF {1.7*(5.26/M):.2f}")
print(" repo: B body-hinge pin 4833 N at max run, L0 bolts 1158 N (B crank off), B crank 2.3 N m if held [repo]")
print(f" B crank shaft in flight scaled: {2.3*M_A/5.26:.2f} N m (A) vs 1.9-3.1 N m unrated")

# ---------------- 5. LEG TORQUE / STABILITY ----------------
print("\n== WALKING (3-leg stance, CG 40 mm toward support centre) ==")
Rf = 0.22; shift = 0.04            # foot radius [guessed]
for tag, M in (("OptionA", M_A), ("slugfree", M_B)):
    W = M*G
    F2 = W*shift/Rf; F1 = (W-F2)/2
    margin = shift*1000            # CG on diagonal edge nominally; shift gives the margin [calc]
    tau_f = F1*(Rf-0.12) + 0.3*F1*0.21         # hip r 0.12, h 0.21 [guessed]
    crank = F1*3.82/14.4                       # N m per N scaled from S2 crank peak 3.82 N m at 14.4 N [repo]
    tog = tau_f/9.6                            # toggle ratio 9.6 at dead centre [repo]
    for nm, t in (("stroke (S2-scaled)", crank), ("toggle static", tog)):
        print(f" {tag} W={W:.1f}N F_worst={F1:.1f}N {nm}: tau={t:.2f} N m  /0.98={t/0.98:.2f}  /2.94={t/2.94:.2f}  /4.9(STS3250 stall)={t/4.9:.2f}  Cu loss {(t/1.09)**2*4.44:.0f} W")
    print(f"   hip-moment formula (no reduction) {tau_f:.2f} N m; stability margin {margin:.0f} mm (stage gives only 30 mm [repo])")
print(" DOF/leg 1 (crank); stride 0 (no step); only stand/sit, 57 mm lift [repo], cycle ~4 s [guessed]; speed 0")

# ---------------- 6. ROLLING ----------------
R = 0.15; CRR = 0.01
print("\n== ROLLING ==")
def roll(m, e, M):
    T = m*e*G; s = math.asin(m*e/(M*R)); smax = s - CRR
    return T, math.degrees(s), math.degrees(smax)
Tb, sb, smb = roll(m_pack, 0.100, M_B)
print(f" slug-free: m=0.44 e=0.100: T={Tb:.2f} N m, slope {sb:.2f} deg, with Crr {smb:.2f} deg")
m_eq = m_pack + SLUG; e_eq = (m_pack*0.100 + SLUG*0.082)/m_eq
Ta, sa, sma = roll(m_eq, e_eq, M_A)
print(f" Option A: m={m_eq:.2f} e={e_eq*1000:.0f} mm: T={Ta:.2f} N m (repo ~0.8), slope {sa:.2f} deg, with Crr {sma:.2f} deg")
v = 150/60*2*math.pi*R
print(f" top speed from slip-ring 150 rpm [repo]: v = w R = {v:.2f} m/s; practical limit ~2 m/s [guessed]")
a_lat = G*math.tan(math.radians(smb)); print(f" lean steering: a_lat={a_lat:.2f} m/s2, turn radius at 1 m/s = {1/a_lat:.1f} m; not omnidirectional")
print(f" aero drag at 2.4 m/s {0.5*RHO*0.47*math.pi*R*R*2.4**2:.2f} N; Crr force {CRR*M_A*G:.2f} N")
print(f" seam step cost: 4.3 N per 0.5 mm [criteria]; at 0.15 mm limit ~{4.3*0.15/0.5:.1f} N [linear, guessed]")

# ---------------- 7. RISK / BUILD ----------------
act = 20 + 1  # 20 in robot MJCF [repo body3] + slug rail
unproven, rot_elec, single = 8, 14, 10
print("\n== RISK ==")
print(f" actuators {act}; risk index = {act} + 3*{unproven} + 3*{rot_elec} + 2*{single} = {act+3*unproven+3*rot_elec+2*single}")
parts, em, bench, tight = 60, 4, 7, 5
print(f" build index = {parts}/10 + 3*{em} + 2*{bench} + {tight} = {parts/10+3*em+2*bench+tight:.0f}")
