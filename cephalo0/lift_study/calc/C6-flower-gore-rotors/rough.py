"""C6-flower-gore-rotors rough estimate.
Eight orange-peel gores (4 upper, 4 lower) open flat as two coaxial counter-rotating petal rotors.
Lower four gores are also the walking eighths on serial 3-DOF legs. Rolling = hub drive of the closed ball.
Tags: [repo] project notes, [concept] concept text, [calc] formula shown, [guessed] my assumption.
No web look-up used. Run: python3 rough.py
"""
import math
RHO, G = 1.2, 9.81
PACK_WH, FIXED_W, ETA = 60.0, 30.0, 0.83
R_B = 0.15                      # ball radius [repo]

# ---------------- 1. MASS ----------------
items = [
 ("8 gores, 2 mm cambered 90 deg lunes, 90 g each",        8*0.090, "[concept calc]"),
 ("8 gore hinges + stops + latch with driver, 35 g each",  8*0.035, "[guessed]"),
 ("2 ring structures + motor-rotor mounts (CFRP/PETG)",    2*0.28,  "[guessed]"),
 ("12 leg servos STS3215, 55 g each (mass unverified)",    12*0.055,"[guessed]"),
 ("leg links, bearings, hip balance springs, feet",        4*0.08,  "[guessed]"),
 ("2 flight outrunners RO80 KV105 Hall, 352 g",            2*0.352, "[repo review]"),
 ("2 ESCs + housings",                                     0.30,    "[repo C1 value]"),
 ("mast + bearings",                                       0.30,    "[repo C1 value]"),
 ("slip ring, parked use only + latch/leg bus board",      0.18,    "[guessed]"),
 ("control: battery XY stage +-30 mm (2 servos)",          0.45,    "[repo C1 value]"),
 ("rolling: 0.50 kg slug + swing arm + 1 servo",           0.60,    "[concept 0.5] + [guessed 0.10]"),
 ("pack 8S 2.7 Ah",                                        0.44,    "[criteria]"),
 ("avionics + wiring",                                     0.20,    "[repo C1 value]"),
 ("balance ballast on upper ring (rotor inertia match)",   0.15,    "[guessed]"),
 ("seam seals + flush hinge covers",                       0.08,    "[guessed]"),
]
M = sum(i[1] for i in items)
print("== MASS (kg) ==")
for n, v, t in items: print(f"  {n:58s}{v:6.3f} {t}")
print(f"  TOTAL M = {M:.3f} kg ; delta vs 5.3 = {M-5.3:+.2f} kg ; hover change at -1.19 min/kg = {-1.19*(M-5.3):+.2f} min [repo slope]")
sep_blades_saved = 0.45
print(f"  Doubling check: concept says 0.4-0.5 kg of separate blades saved; but 4 extra leg servos+links vs repo 8 servos add "
      f"{12*0.055+4*0.08-0.55:+.2f} kg, and extra slug/arm {0.60:+.2f} kg [calc from list above]")

# ---------------- 2. HOVER ----------------
R_TIP = 0.29                                 # [concept]
A_EFF = math.pi*R_TIP**2                     # one coax disk, same convention as C1 [calc]
T = M*G
P_ID = T**1.5/math.sqrt(2*RHO*A_EFF)
print(f"\n== HOVER == T={T:.1f} N, A_eff=pi*0.29^2={A_EFF:.4f} m2, P_ideal=T^1.5/sqrt(2*1.2*A)={P_ID:.0f} W")
def hover(k, FM, wh=PACK_WH):
    Psh = P_ID*k/FM; bus = Psh/ETA + FIXED_W
    return Psh, bus, wh*60/bus
FM_STATED = 0.45     # [guessed] concept gives no FM number; repo-calibrated value used
for FM in (0.35, FM_STATED, 0.60):
    for k in (1.0, 1.12, 1.28):
        if k == 1.0: continue
        Psh, bus, mn = hover(k, FM)
        print(f"  FM {FM:.2f} k {k:.2f}: shaft {Psh:6.0f} W bus {bus:6.0f} W  {mn:4.2f} min/60Wh  {hover(k,FM,100)[2]:4.2f} min/100Wh")
# what FM does the concept's own 616-968 W shaft need at this mass?
for P in (616, 968):
    print(f"  concept shaft {P} W would need FM = k*P_ideal/P = {1.12*P_ID/P:.2f} (k1.12) / {1.28*P_ID/P:.2f} (k1.28) at M={M:.2f}")
# rotor speed from a blade loading choice
SIGMA = 0.42                                 # [concept]
CLM = 0.8                                    # mean lift coefficient [guessed]
CT = CLM*SIGMA/6                             # CT = sigma*CL/6 [calc]
VT = math.sqrt((T/2)/(RHO*A_EFF*CT))         # each rotor carries T/2 [calc]
OM = VT/R_TIP; RPM = OM*60/(2*math.pi)
print(f"  rotor speed: CT=sigma*CLm/6={CT:.4f}, Vtip=sqrt((T/2)/(rho A CT))={VT:.1f} m/s, {RPM:.0f} rpm [calc, CLm guessed 0.8; concept range 1186-1500]")
# torque per rotor, torque margin
print("  torque per rotor Q = P_shaft/(2 omega); T_max/W = 3.6/Q (T ~ omega^2, Q ~ omega^2 at fixed CT) [calc]")
rows = {}
for FM in (FM_STATED, 0.60):
    for k in (1.12, 1.28):
        Psh = P_ID*k/FM; Q = Psh/(2*OM)
        rows[(FM,k)] = Q
        print(f"   FM {FM:.2f} k {k:.2f}: Q = {Q:.2f} N m ({Q/3.6*100:.0f} % of 3.6 ESC limit), Tmax/W = {3.6/Q:.2f}, Tmax/52N = {M*G*3.6/Q/52:.2f}")
FM_req = 1.28*P_ID/(2*OM*3.6)
print(f"   FM needed just to hover at the 3.6 N m limit (k1.28, {RPM:.0f} rpm) = {FM_req:.2f}; with 80 % of limit = {1.28*P_ID/(2*OM*2.88):.2f}")
# download / drag from bodies in the wake
vi = math.sqrt(T/(2*RHO*A_EFF))
core = 0.5*RHO*vi**2*0.47*math.pi*0.10**2         # central core r 0.10 m, Cd 0.47 [guessed]
legs = 0.5*RHO*vi**2*1.0*0.010                    # 4 folded leg stacks, 0.010 m2, Cd 1.0 [guessed]
print(f"  wake: vi={vi:.1f} m/s; core download {core:.2f} N, folded legs {legs:.2f} N; x1.4^2 contraction up to {(core+legs)*1.96:.2f} N [guessed areas]")
Psh, bus, mn = hover(1.28, FM_STATED)
print(f"  HEADLINE (k1.28, FM {FM_STATED}): shaft {Psh:.0f} W, bus {bus:.0f} W, {mn:.2f} min on 60 Wh, {hover(1.28,FM_STATED,100)[2]:.2f} min on 100 Wh")
# implied profile Cd check at FM 0.45 : P_prof = sigma*Cd*rho*A*Vt^3/8 per rotor
for Cd in (0.05, 0.10, 0.20):
    Pp = 2*SIGMA*Cd*RHO*A_EFF*VT**3/8; Pi = 1.12*P_ID
    print(f"   blade-element sanity Cd {Cd:.2f}: profile {Pp:.0f} W + induced(k1.12) {Pi:.0f} W = {Pp+Pi:.0f} W -> FM_eff {P_ID/(Pp+Pi):.2f} [calc, ignores tip loss/root cutout]")

# ---------------- 3. CONTROL ----------------
REQ = 0.3
m_pack = 0.44
tau_stage = m_pack*G*0.030
Qh = rows[(FM_STATED,1.28)]
head = max(0.0, 3.6-Qh)
yaw = 2*head
print(f"\n== CONTROL ==\n roll/pitch moving mass: m g dx = {m_pack}*{G}*0.030 = {tau_stage:.3f} N m -> ratio to 0.3 = {tau_stage/REQ:.2f}")
print(f" yaw differential torque = 2*(3.6 - Q_hover) = {yaw:.2f} N m at FM 0.45 (Q {Qh:.2f}); at FM 0.60 k1.12: {2*max(0,3.6-rows[(0.60,1.12)]):.2f} N m; ratio {yaw/REQ:.2f}")
print(f" CG tolerance = authority/(M g) = {tau_stage:.3f}/{T:.1f} = {tau_stage/T*1000:.2f} mm (roll/pitch)")
print(" rotating-joint crossings in flight: 0 (hub outrunner stator on mast, ESCs on fixed body, latches mechanical and unpowered, slip ring parked only) [concept]")
print(" attitude loops needing unvalidated model: 3 (roll, pitch: gyro coupling from unequal ring inertia; yaw: torque headroom depends on guessed FM)")
# angular momentum of rotors
m_g = 0.09
Ig = 4*m_g*0.20**2           # four gores at r_rms ~0.20 m [guessed]
I_up = Ig + 0.28*0.10**2 + 0.15*0.15**2
I_lo = Ig + 0.28*0.10**2 + 4*(0.055*2+0.08)*0.10**2 + 4*0.055*0.17**2
print(f" rotor inertia upper {I_up:.4f}, lower {I_lo:.4f} kg m2 [guessed shapes]; net H = {(I_lo-I_up)*OM:.2f} N m s at hover (gyro coupling)")

# ---------------- 4. HINGE LOADS ----------------
print("\n== FLIGHT LOADS ==")
RPM_TOP = 1500; OM_TOP = RPM_TOP*2*math.pi/60
RCG = 0.173      # back-solved from concept 240-384 N with 90 g
m_up = 0.090
m_lo = 0.090 + 0.055 + 0.04   # lower gore + knee servo + shank link ride on the gore [guessed]
def F(m, r, om): return m*om**2*r
for tag, om in (("hover rpm %.0f" % RPM, OM), ("1500 rpm top", OM_TOP)):
    Fu = F(m_up, RCG, om); Fl = F(m_lo, 0.16, om)
    print(f" {tag}: upper gore hinge F=m w^2 r = {m_up}*{om:.0f}^2*{RCG} = {Fu:.0f} N ; lower gore+knee hinge m={m_lo:.3f}, r_cg 0.16: {Fl:.0f} N ({Fl/1000:.2f} x 1000 N)")
Fmax_h = F(m_lo, 0.16, OM); Fmax_t = F(m_lo, 0.16, OM_TOP)
print(f" largest hinge: {Fmax_h:.0f} N at hover rpm, {Fmax_t:.0f} N at 1500 rpm. Pin 4 mm steel double shear F/2/12.6 = {Fmax_h/2/12.6:.0f} MPa / {Fmax_t/2/12.6:.0f} MPa")
print(f" PETG insert SF: repo 1.7 at ~1000 N baseline -> 1.7*1000/F = {1.7*1000/Fmax_h:.1f} (hover) / {1.7*1000/Fmax_t:.1f} (1500 rpm) [calc, assumes same insert]")
leg_lat = 0.055*2*OM**2*0.10
print(f" hip latch carries 2 hip servos at r 0.10: {0.11:.2f}*w^2*0.10 = {leg_lat:.0f} N [calc]")
Mg = (T/8)*0.19
print(f" servo shaft flight moment: 0 if latch holds; if latch slips, gore thrust T/8*0.19 m = {T/8:.1f}*0.19 = {Mg:.2f} N m vs 1.9-3.1 unrated [calc]")

# ---------------- 5. WALKING ----------------
print("\n== WALKING (3-leg stance) ==")
W = M*G
RF, RH, HH = 0.27, 0.15, 0.25   # foot radius, hip radius, hip height [guessed]
feet = [(RF,0),(0,RF),(-RF,0)]   # leg at (0,-RF) lifted
cg = (0.0, 0.040)               # 40 mm toward support centre (0, RF/3=0.09)
# statics: sum F=W, sum F x = W cg_x, sum F y = W cg_y
import itertools
A = [[1,1,1],[feet[0][0],feet[1][0],feet[2][0]],[feet[0][1],feet[1][1],feet[2][1]]]
b = [W, W*cg[0], W*cg[1]]
def solve(A,b):
    n=3; M_=[r[:]+[bb] for r,bb in zip(A,b)]
    for i in range(n):
        p=max(range(i,n),key=lambda r:abs(M_[r][i])); M_[i],M_[p]=M_[p],M_[i]
        for r in range(n):
            if r!=i:
                f=M_[r][i]/M_[i][i]; M_[r]=[x-f*y for x,y in zip(M_[r],M_[i])]
    return [M_[i][n]/M_[i][i] for i in range(n)]
Fl3 = solve(A,b); Fw = max(Fl3)
def dist(p,a,b_):
    (x,y),(x1,y1),(x2,y2)=p,a,b_
    return abs((y2-y1)*x-(x2-x1)*y+x2*y1-y2*x1)/math.hypot(x2-x1,y2-y1)
marg = min(dist(cg,feet[i],feet[(i+1)%3]) for i in range(3))
print(f" W={W:.1f} N; foot loads {[round(f,1) for f in Fl3]} N; worst {Fw:.1f} N; margin = {marg*1000:.1f} mm")
off = RF-RH
tau_raw = Fw*off + 0.3*Fw*HH
SPR = 0.60   # spring balance relieves 60 % of the load torque [guessed]
tau = tau_raw*(1-SPR)
print(f" tau_raw = F*{off:.2f} + 0.3*F*{HH} = {tau_raw:.2f} N m ; with hip spring (60 % [guessed]) tau = {tau:.2f} N m")
print(f" tau/0.98 = {tau/0.98:.2f} ; tau/2.94 = {tau/2.94:.2f} ; copper loss = (tau/1.09)^2*4.44 = {(tau/1.09)**2*4.44:.1f} W per servo; no-spring: {tau_raw/0.98:.2f}x rated")
step, swing, shift = 0.15, 0.8, 0.4
cyc = 4*(swing+shift)
print(f" crawl: stride {step} m [guessed: hip yaw +-20 deg at 0.27 m], leg swing {swing} s + body shift {shift} s, cycle {cyc:.1f} s -> {step/cyc*100:.1f} cm/s")

# ---------------- 6. ROLLING ----------------
print("\n== ROLLING ==")
m_off, e = 0.44+0.50, 0.09      # pack + slug on swing arm, e [guessed]
T_c = m_off*e*G
s = m_off*e/(M*R_B)
slope = math.degrees(math.asin(s))
# with Crr 0.01 : sin(th)+0.01 cos(th) = s
th = 0.0
for _ in range(60): th = math.asin(max(-1,min(1,s-0.01*math.cos(th))))
th45 = 0.0
for _ in range(60): th45 = math.asin(s*math.sin(math.radians(45))-0.01*math.cos(th45))
print(f" T = m e g = {m_off}*{e}*{G} = {T_c:.2f} N m ; asin(m e/(M R)) = {slope:.1f} deg ; with Crr 0.01 = {math.degrees(th):.1f} deg ; at 45 deg swing limit = {math.degrees(th45):.1f} deg")
Kv = 105; Vbus = 29.6; Kt = 60/(2*math.pi*Kv)
n_noload = Kv*Vbus
print(f" Kt = 60/(2 pi Kv)={Kt:.3f} N m/A [calc, repo says 0.087]; motor limit {n_noload:.0f} rpm direct drive = {n_noload*2*math.pi/60*R_B:.0f} m/s (not the limit)")
Rr = M*G*0.01*R_B
print(f" rolling resistance torque = M g Crr R = {Rr:.3f} N m -> steady swing angle {math.degrees(math.asin(Rr/T_c)):.1f} deg")
Ic = M*R_B**2*(1+0.67)
a = (T_c*math.sin(math.radians(45))-Rr)/Ic*R_B
print(f" accel at 45 deg swing = {a:.2f} m/s2 (I_contact = 1.67 M R^2 [guessed shell shape]); practical top speed ~2 m/s [guessed, pendulum oscillation limit]")
print(f" motor peak torque 2 x 3.6 N m >> {T_c:.2f}: pendulum, not motor, limits slope")
for h in (0.15e-3, 0.30e-3, 0.5e-3):
    Fs = W*math.sqrt(2*R_B*h-h*h)/(R_B-h)
    print(f" seam step {h*1000:.2f} mm -> step pull F = W sqrt(2Rh-h^2)/(R-h) = {Fs:.2f} N (push available {T_c/R_B:.1f} N)")
share_reused = (2*0.352+0.30+0.44)/(2*0.352+0.30+0.44+0.60)
print(f" reuse: motors+ESCs+pack {2*0.352+0.30+0.44:.2f} kg of {2*0.352+0.30+0.44+0.60:.2f} kg rolling hardware = {share_reused*100:.0f} % by mass; added mass 0.60 kg")
print(" seams: 8 meridian seams per turn + the equatorial ring parting line under the patch continuously (contact path IS the equator seam); protrusions 0 target, latch heads 0.3 mm [guessed]")
print(" steering: differential of the two halves (scrub, unvalidated) + lateral pack shift; min turn radius ~0.8 m [guessed]; not omnidirectional")

# ---------------- 7. ACTUATORS / RISK / BUILD ----------------
print("\n== ACTUATORS / RISK ==")
act = 12 + 8 + 2 + 2 + 1
unproven = 4; rot = 12 + 8; single = 8 + 2 + 2
print(f" actuators = 12 leg servos + 8 gore latches + 2 flight motors + 2 XY stage servos + 1 swing-arm servo = {act}")
print(f" risk index = {act} + 3*{unproven} + 3*{rot} + 2*{single} = {act+3*unproven+3*rot+2*single} ; if de-energised latched servos not counted as rotating electronics: {act+3*unproven+2*single}")
parts = ["gore up","gore low","ring up","ring low","hinge bracket","latch body","latch cam","mast","bearing seat","motor adaptor",
 "hip yaw bracket","hip lift bracket","thigh","shank","foot","hip spring bracket","XY base","XY X","XY Y","slug carrier","swing arm",
 "pack tray","ESC housing","avionics plate","seam strip","balance weight","slip ring mount","latch driver board"]
cust_em, bench, tight = 1, 5, 4
print(f" build: parts {len(parts)}, custom electromech {cust_em}, servo types 1, bench tests {bench}, tight steps {tight}")
print(f" build effort index = {len(parts)}/10 + 3*{cust_em} + 2*{bench} + {tight} = {len(parts)/10+3*cust_em+2*bench+tight:.1f}")
