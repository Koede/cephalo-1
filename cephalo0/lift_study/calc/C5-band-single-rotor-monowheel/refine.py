"""C5 single 3-blade rotor on a spinning dome+band (band = rolling tyre); legs + vane panels = stator.  ROUND 2 (refine).
Study only. No CAD. Run:  python3 refine.py        (needs numpy only)
Tags:  [calc] formula + inputs shown;  [looked-up] with URL;  [repo] project note;  [guessed] my number, no source.
Air density 1.2 kg/m3, g 9.81 (brief). Reads other files only through quoted numbers; edits nothing else.

LOOKED-UP NOTE: manufacturer pages could not be opened (the fetch tool had no network route). Every [looked-up] number below comes
from web-search result text only, or from the round-2 C2 file that quoted the same search text. None is a datasheet read by me.
"""
import math
import numpy as np

g, rho = 9.81, 1.2
MU_AIR = 1.81e-5            # Pa s [guessed, textbook value at 15 C]
RB = 0.15                   # ball radius [brief]
OUT = {}

# =====================================================================================
# 0. PART DATA (search-result text only; see note above)
# =====================================================================================
MN5008 = dict(m=0.135, KV=340.0, Rpp=0.055, Ipk=35.0, Ppk=760.0)
#  T-Motor MN5008 KV340: 135 g with cable, 760 W for 180 s, 35 A peak, 55 mOhm. Listing texts disagree a little (one reseller says 128 g / 720 W,
#  but its resistance matches the KV170 variant). No continuous rating found.
#  https://www.getfpv.com/tiger-motor-mn5008-340kv-motors.html   https://store.tmotor.com/goods.php?id=999   (snippets, pages not opened)
RO80 = dict(m=0.352, KV=105.0, Kt=0.087, T_rated=1.3, T_peak=4.0)
#  CubeMars RO80 KV105 [repo: review-mech-elec, which quotes vendor text, page not opened by it either]. The repo robot's own motor.
STS3215 = dict(m=0.055, stall=2.94, rated=0.98, I_stall=2.7)
#  Feetech STS3215: 30 kg.cm stall at 12 V (= 2.94 N m), 10 kg.cm rated, 55 +-1 g (one shop says 69 g), stall current 2.7 A, 345:1
#  https://docs.waveshare.com/ST3215_Servo   https://www.dfrobot.com/product-2962.html   (snippets). Repo range 55-69 g.
STS3250 = dict(m=0.0745, stall=4.9, rated=1.57, I_stall=4.2)
#  Feetech STS3250: 74.5 g, 50 kg.cm stall (4.9 N m, also [repo]), 16 kg.cm rated, 4.2 A stall at 12 V, DOUBLE-SHAFT
#  https://openelab.io/products/feetech-sts3250-c001-ttl-servo   (quoted from the C2 refine.py; I did not open it)
P42A = dict(Ah=4.2, V=3.6, Imax=45.0, m=0.070)
#  Molicel INR21700-P42A 4.2 Ah, 45 A, about 70 g   https://www.18650batterystore.com/products/molicel-p42a  (quoted from C2; not opened; the maker's condition for 45 A is not stated)
FM_ANCHORS = ("best MEASURED micro-rotor figure of merit 0.42 (Bohorquez et al. 2003, single rotor; abstract text via search), "
              "maximum 0.65 in the 2007 Maryland thesis (abstract; I could not tell if measured or computed)")
#  https://sites.utexas.edu/sirohi/files/2017/07/004_bohorquez_03_jimss.pdf   https://drum.lib.umd.edu/items/54a6568f-e284-4425-b099-ebc02a2d0ae2/full
#  Those rotors are about 0.1-0.15 m radius (Re <= 3e4). Ours is 0.45 m at Re ~2e5, so no anchor matches it.

# =====================================================================================
# 1. LAYOUT CHANGE: WHERE THE BLADES STOW (rough: 'Z-fold in meridional grooves on the outside' did not fit)
# =====================================================================================
print("=== 1. BLADE STOW GEOMETRY ===")
R_ROT = 0.45                                    # [concept]
arc_band_pole = RB * math.radians(70)
print(f"Rough scheme A (outside meridian groove, Z-fold): arc band top (lat 20) to pole = 0.15*70 deg = {arc_band_pole:.3f} m [calc]")
L_b_A = R_ROT - RB * math.cos(math.radians(20))
seg_A = (L_b_A + 0.010) / 2
sag_A = RB - math.sqrt(RB**2 - (seg_A / 2)**2)
print(f"  blade {L_b_A:.3f} m -> 2 segments of {seg_A:.3f} m; a straight rigid segment on a 0.15 m sphere stands {sag_A*1000:.1f} mm proud at mid-length "
      f"[calc: s = R - sqrt(R^2-(l/2)^2)], and two segments stacked stand about {sag_A*1000+6:.0f} mm. A 'shallow groove' is not shallow. FAILS.")
for nseg in (3, 4):
    sg = (L_b_A + 0.01 * (nseg - 1)) / nseg
    s_ = RB - math.sqrt(RB**2 - (sg / 2)**2)
    print(f"  {nseg}-segment accordion: {sg*1000:.0f} mm segments, {s_*1000:.1f} mm proud, {nseg-1} hinges at 300-600 N each: more mechanism, still proud.")
print("NEW scheme B: the three blades stow INSIDE the rotating dome, in three horizontal planes, and swing out through three tangential slits above the tread.")
z_levels = [0.060, 0.072, 0.084]                # hinge-pin heights above the ball centre [guessed layout, 12 mm pitch]
T_SHELL = 0.004
r_h_list = [math.sqrt(RB**2 - z**2) - T_SHELL for z in z_levels]
r_h = float(np.mean(r_h_list))
lat_slit = [math.degrees(math.asin(z / RB)) for z in z_levels]
print(f"  hinge heights {z_levels} m = latitude {[f'{a:.0f}' for a in lat_slit]} deg (tread is lat +-20 deg, so the slits are outside the tread) [calc]")
print(f"  hinge radii {[f'{r:.3f}' for r in r_h_list]} m, mean {r_h:.3f} m [calc: sqrt(R^2-z^2) - 4 mm shell]")
L_b = R_ROT - r_h
alpha0 = math.radians(30)                       # rest angle off the inward radial: gives a non-zero centrifugal opening moment [calc, section 5]
l_max_chord = 2 * min(r_h_list) * math.cos(alpha0) - 0.025
seg_B = (L_b + 0.015) / 2
print(f"  blade length {L_b:.3f} m, two segments of {seg_B:.3f} m V-folded at a 30 deg rest angle; longest straight chord that fits at 30 deg = "
      f"2*{min(r_h_list):.3f}*cos30 - 25 mm = {l_max_chord:.3f} m -> fits with {100*(l_max_chord-seg_B)/l_max_chord:.0f} % spare [calc]")
R_max_B = r_h + 2 * l_max_chord - 0.015
print(f"  largest rotor this stow allows: R_max = {r_h:.3f} + 2*{l_max_chord:.3f} - 0.015 = {R_max_B:.3f} m [calc]. R 0.45 is inside it.")
fallback_R = r_h + l_max_chord
print(f"  fallback with NO fold (single straight blade): R = {fallback_R:.3f} m [calc]")
OUT["stow"] = dict(r_h=r_h, L_b=L_b, seg=seg_B, R_max=R_max_B, fallback_R=fallback_R, sag_A_mm=sag_A * 1000)

# =====================================================================================
# 2. MASS (re-itemised; motor, servos and extras now real classes)
# =====================================================================================
base = 5.30
items = [  # name, central, low, high, tag
    ("remove 4 arm-blades with pocket servos", -1.500, -1.500, -1.500, "[repo body2 s.6]"),
    ("remove rotor cap/band/hubs (2741-1500-730 g)", -0.511, -0.45, -0.55, "[calc from repo; unverified split]"),
    ("remove both direct-drive motors 2 x 365 g", -0.730, -0.730, -0.730, "[repo flight]"),
    ("keep both ESCs (two small motors share the belt; rough removed one)", 0.000, 0.000, 0.000, "[repo 35 g each]"),
    ("smaller stator skin", -0.050, -0.02, -0.08, "[guessed]"),
    ("2 x MN5008 KV340 class motors 135 g (one motor failed: TW 1.06 and 147 C; rough guessed 0.22 for one 'geared body motor')", 0.270, 0.256, 0.290, "[looked-up snippet]"),
    ("motor heat spreader plates to the stator shell (new)", 0.080, 0.05, 0.11, "[guessed; section 4 thermal]"),
    ("belt stage, two pinions on one ring pulley, tensioner", 0.100, 0.07, 0.14, "[guessed]"),
    ("rotor shaft + pole bearing pair + housing", 0.100, 0.08, 0.14, "[guessed]"),
    ("rotating dome + band shell 0.19 m2 + hoop + tread", 0.450, 0.35, 0.55, "[guessed]"),
    ("guide-roller ring at the rotor/stator seam", 0.100, 0.07, 0.14, "[guessed]"),
    ("3 two-segment blades, 0.07 kg each (CFRP skin, foam core)", 0.210, 0.15, 0.27, "[guessed]"),
    ("root pins, lugs, springs, detents, stops, 3 slit flaps (new: slits)", 0.110, 0.08, 0.15, "[guessed]"),
    ("8 STS3250 five-bar servos at 74.5 g", 8 * 0.0745, 8 * 0.0735, 8 * 0.0755, "[looked-up snippet via C2]"),
    ("4 STS3215 ab/ad servos at 55 g (rough: 62 g)", 4 * 0.055, 4 * 0.055, 4 * 0.069, "[looked-up snippet; repo 55-69 g]"),
    ("leg links 75/140 mm Al, pins, bushes, toes", 0.380, 0.30, 0.46, "[guessed, same as C2 tube links]"),
    ("4 ab/ad cradles with a bearing pair each (new: bearings take the vane and leg side loads)", 0.160, 0.12, 0.20, "[guessed]"),
    ("leg hip mounts in stator frame", 0.080, 0.06, 0.12, "[guessed]"),
    ("8 fan-fold vane panels (2 per leg, biplane) 0.05 m2 each at 0.6 kg/m2 + hinges, springs, latches", 0.300, 0.22, 0.42, "[guessed; rough had 4 panels 0.17]"),
    ("pack stage upgraded: 3 axes, +-80 mm radial, axial tip-up (rough: only +-30 mm, +0.09)", 0.140, 0.10, 0.18, "[guessed]"),
    ("12 V servo buck converter 29 V -> 12 V (rough forgot it)", 0.100, 0.07, 0.14, "[guessed, C2 used 0.13]"),
    ("leg-servo harness", 0.050, 0.04, 0.07, "[guessed, as C2]"),
    ("hall sensors, motor encoder", 0.020, 0.01, 0.03, "[guessed]"),
    ("4 door flaps, hinges, springs, gaskets", 0.090, 0.06, 0.12, "[guessed]"),
]
M = base + sum(i[1] for i in items)
M_lo = base + sum(i[2] for i in items)
M_hi = base + sum(i[3] for i in items)
print("\n=== 2. MASS ===")
for n, c, lo, hi, t in items:
    print(f"  {c:+.3f} kg  {n}  {t}")
print(f"M central {M:.2f} kg, range {M_lo:.2f}-{M_hi:.2f} kg [calc]   (rough 5.35 / 4.87-6.00)")
OUT["mass"] = (M, M_lo, M_hi)
W = M * g

# =====================================================================================
# 3. ROTOR SIZING (blade-element model, vectorised, Prandtl tip loss)
# =====================================================================================
TW_PLACE = 1.3
print("\n=== 3. ROTOR ===")
Nb = 3
r_root = r_h                                    # aerodynamic root at the pin [calc]
A_disc = math.pi * (R_ROT**2 - r_root**2)

def bem(theta75_deg, om, c0, c1, tw_deg, R=R_ROT, n=40):
    rs = np.linspace(r_root, R, n + 1)
    rm = 0.5 * (rs[1:] + rs[:-1]); dr = np.diff(rs)
    x = (rm - r_root) / (R - r_root)
    c = c0 + (c1 - c0) * x
    th = math.radians(theta75_deg) + math.radians(tw_deg) * (0.75 * R - rm) / (R - r_root)
    AR = (R - r_root) / c
    a = 2 * np.pi / (1 + 2 / AR)
    a0 = math.radians(-3.0)                      # zero-lift angle of a thin cambered plate [guessed]
    Om_r = om * rm
    def resid(vi):
        phi = np.arctan2(vi, Om_r)
        f = Nb * (R - rm) / (2 * rm * np.maximum(np.sin(phi), 1e-6))
        F = (2 / np.pi) * np.arccos(np.minimum(1.0, np.exp(-f)))
        W2 = Om_r**2 + vi**2
        cl = np.clip(a * (th - phi - a0), -1.1, 1.1)
        return Nb * 0.5 * rho * W2 * c * cl * np.cos(phi) - 4 * np.pi * rho * F * vi**2 * rm
    lo = np.full_like(rm, 1e-6); hi = 0.6 * Om_r
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        left = resid(lo) * resid(mid) <= 0
        hi = np.where(left, mid, hi); lo = np.where(left, lo, mid)
    vi = 0.5 * (lo + hi)
    phi = np.arctan2(vi, Om_r)
    W2 = Om_r**2 + vi**2
    cl = np.clip(a * (th - phi - a0), -1.1, 1.1)
    cd = CD0 + 0.030 * (cl - 0.4)**2
    dT = Nb * 0.5 * rho * W2 * c * cl * np.cos(phi) * dr
    dP = Om_r * Nb * 0.5 * rho * W2 * c * (cl * np.sin(phi) + cd * np.cos(phi)) * dr
    return dT.sum(), dP.sum(), dP.sum() / om, cl

CD0 = 0.016        # [guessed] thin plate with a rough leading edge at Re 2e5 (C2 used 0.012; this is deliberately less kind)

def solve_pitch(T_t, om, c0, c1, tw):
    lo, hi = 0.0, 30.0
    for _ in range(36):
        mid = 0.5 * (lo + hi)
        if bem(mid, om, c0, c1, tw)[0] < T_t: lo = mid
        else: hi = mid
    th = 0.5 * (lo + hi)
    T, P, Q, cl = bem(th, om, c0, c1, tw)
    return th, T, P, Q, cl

# ---- download: everything in the wake that pushes the vehicle down (rough had none)
def wake_losses(T, Q):
    vi = math.sqrt(T / (2 * rho * A_disc))
    q_v = 0.5 * rho * (1.4 * vi)**2             # wake over a panel 0.2 m tall just under the disc: 1.0 vi at the top to 1.7 vi at the foot, mean [guessed 1.4 vi]
    q_l = 0.5 * rho * (1.3 * vi)**2             # legs / servos, nearer the disc [guessed 1.3 vi]
    q_b = 0.5 * rho * (0.8 * vi)**2             # ball lower half sits in the hole of the annulus [guessed 0.8 vi]
    r_v, b_v, S_v, n_v = 0.265, 0.24, 0.05, 8
    L_v = Q / r_v / n_v                         # tangential force each vane must give [calc: Q / r / 4]
    D_ind = L_v**2 / (q_v * math.pi * b_v**2 * E_VANE)
    D_pro = q_v * S_v * 0.020                   # skin friction + thickness, Cd0 0.02 [guessed]
    D_vane = n_v * (D_ind + D_pro)
    D_legs = q_l * 1.2 * (4 * 0.20 * 0.012 + 4 * 3 * 0.045 * 0.025)   # 4 legs: 0.20 m tube links x 12 mm, 3 servo blocks 45x25 mm [guessed], Cd 1.2
    D_ball = q_b * 0.4 * math.pi * RB**2        # Cd 0.4 on the lower disc area [guessed]
    return D_vane, D_legs, D_ball, L_v, q_v, vi

E_VANE = 0.8       # span efficiency of a sparse low-AR vane [guessed]

# ---- sweep planform, twist, rpm at the corrected thrust
T_req = W
FM_c, FM_lo, FM_hi = 0.55, 0.45, 0.65           # [guessed] central sits between the 0.42 measured micro value and the 0.65 optimised value; rough used 0.60
def Q_of(T, FM, om=1800 * 2 * math.pi / 60):
    return T**1.5 / math.sqrt(2 * rho * A_disc) / FM / om
for _ in range(10):
    dv, dl, db, *_ = wake_losses(T_req, Q_of(T_req, FM_c))
    T_req = W + dv + dl + db
print(f"W = {W:.1f} N; wake download: vanes {dv:.2f} N, legs/servos {dl:.2f} N, ball {db:.2f} N -> T_req = {T_req:.1f} N ({100*(T_req/W-1):.1f} % above W) [calc; rough had 0]")
OUT["T_req"] = T_req
print(f"disc A = pi*({R_ROT}^2 - {r_root:.3f}^2) = {A_disc:.4f} m2 (rough 0.5655, root cut was 0.15)")
rows = []
for c0, c1 in ((0.050, 0.050), (0.060, 0.040), (0.055, 0.045)):
    for tw in (0.0, 8.0, 12.0):
        for rpm in range(1400, 2100, 100):
            om = rpm * 2 * math.pi / 60
            th, T, P, Q, cl = solve_pitch(T_req, om, c0, c1, tw)
            sg = Nb * 0.5 * (c0 + c1) / (math.pi * R_ROT)
            CT = T / (rho * math.pi * R_ROT**2 * (om * R_ROT)**2)
            Pid = T_req**1.5 / math.sqrt(2 * rho * A_disc)
            rows.append(dict(c0=c0, c1=c1, tw=tw, rpm=rpm, th=th, ctos=CT / sg, FM=Pid / P, P=P, Q=Q, Re=rho * 0.75 * om * R_ROT * 0.5 * (c0 + c1) / MU_AIR, sg=sg))
print("  BEM sweep, best rpm per planform (CT/sigma <= 0.11, pitch <= 22 deg):")
for c0, c1, tw in ((0.050, 0.050, 0.0), (0.050, 0.050, 8.0), (0.050, 0.050, 12.0), (0.060, 0.040, 8.0), (0.055, 0.045, 8.0)):
    sub = [r for r in rows if (r["c0"], r["c1"], r["tw"]) == (c0, c1, tw) and r["ctos"] <= 0.11 and r["th"] < 22]
    if sub:
        b = min(sub, key=lambda r: r["P"])
        print(f"   chord {c0*1e3:.0f}->{c1*1e3:.0f} mm, twist {tw:.0f}: rpm {b['rpm']}, pitch75 {b['th']:.1f}, CT/s {b['ctos']:.3f}, FM_bem {b['FM']:.3f}, P {b['P']:.0f} W, Q {b['Q']:.2f} N m")
# chosen: concept chord 50 mm uniform with 8 deg twist (uniform chord keeps the V-fold stack the same width as the slit)
cand = [r for r in rows if (r["c0"], r["c1"], r["tw"]) == (0.050, 0.050, 8.0) and r["ctos"] <= 0.11 and r["th"] < 22]
best = min(cand, key=lambda r: r["P"])
rpm_d = best["rpm"]; Om = rpm_d * 2 * math.pi / 60; tip = Om * R_ROT
print(f"CHOSEN: 3 blades, chord 50 mm uniform [concept], twist 8 deg, R {R_ROT} m, pitch at 75 % {best['th']:.1f} deg, {rpm_d} rpm "
      f"(Omega {Om:.0f} rad/s), tip speed {tip:.0f} m/s (Mach {tip/340:.2f}), solidity {best['sg']:.3f}, CT/sigma {best['ctos']:.3f}, Re(0.75R) {best['Re']:.0f}")
print(f"  FM_bem = {best['FM']:.3f} [calc; guessed polar, CD0 {CD0}] = an UPPER bound. Anchors: {FM_ANCHORS}")
print(f"  FM used {FM_c} (range {FM_lo}-{FM_hi}) [guessed; rough 0.60]. Reason for lower: slit and V-fold seams, 3-blade root junctions, Re 2e5 with a flat-ish 50 mm chord.")
# R and chord sensitivity, hover shaft power at FM_c
print("  rotor radius sweep (same W, same FM): shaft power and hover time on 60 Wh with the section-4 chain")
ETA = 0.83 * 0.96           # 0.83 motor+ESC+bus [repo sweep] x 0.96 belt [guessed]
P_FIXED = 30.0 + 21.0 + 8.0 # avionics 30 W [repo]; 4 ab/ad servos holding the vanes 21 W and 12 servos idle 8 W [calc, section 6]
for Rr in (0.33, 0.38, 0.42, 0.45, 0.48):
    Ar = math.pi * (Rr**2 - r_root**2)
    Tt = T_req
    Pid = Tt**1.5 / math.sqrt(2 * rho * Ar); Ps = Pid / FM_c
    Pb = Ps / ETA + P_FIXED
    print(f"    R {Rr:.2f} m: A {Ar:.3f} m2, P_ideal {Pid:.0f} W, shaft {Ps:.0f} W, bus {Pb:.0f} W, t {3600/Pb:.2f} min   {'(stow fits)' if Rr <= R_max_B else '(does not fit)'}")
Pid_tot = T_req**1.5 / math.sqrt(2 * rho * A_disc)
# swirl energy in the wake vs what the vanes recover
mdot = rho * A_disc * math.sqrt(T_req / (2 * rho * A_disc))
Q_rot_est = best["Q"]
vth = Q_rot_est / (mdot * 0.30)
P_swirl = 0.5 * mdot * vth**2
print(f"  swirl: mdot {mdot:.2f} kg/s, mean swirl speed {vth:.2f} m/s at r 0.30 -> swirl power {P_swirl:.0f} W = {100*P_swirl/Pid_tot:.1f} % of ideal [calc]; k = 1.0 kept (vane drag is in T_req instead)")
P_sh = Pid_tot / FM_c
Q_rot = P_sh / Om
P_bus = P_sh / ETA + P_FIXED
t_c = 3600 / P_bus
print(f"HOVER: P_ideal = T_req^1.5/sqrt(2 rho A) = {T_req:.1f}^1.5/sqrt(2*1.2*{A_disc:.3f}) = {Pid_tot:.0f} W; P_shaft = /{FM_c} = {P_sh:.0f} W; Q = P/Omega = {Q_rot:.2f} N m (BEM {Q_rot_est:.2f})")
print(f"  P_bus = {P_sh:.0f}/{ETA:.3f} + {P_FIXED:.0f} = {P_bus:.0f} W [eta = 0.83 repo x 0.96 belt guessed]; t = 60 Wh / P = {t_c:.2f} min   (rough 5.25 min)")
def hover_t(Mk, FM, Wh, eta=ETA, k=1.0):
    Tt = Mk * g
    for _ in range(8):
        dv_, dl_, db_, *_ = wake_losses(Tt, Q_of(Tt, FM))
        Tt = Mk * g + dv_ + dl_ + db_
    Pid = Tt**1.5 / math.sqrt(2 * rho * A_disc)
    return Wh * 60 / (k * Pid / FM / eta + P_FIXED), Tt
t_worst, _ = hover_t(M_hi, FM_lo, 60.0, eta=0.83 * 0.95, k=1.15)
t_best, _ = hover_t(M_lo, FM_hi, 60.0, eta=0.866, k=1.0)
print(f"  range: {t_worst:.2f} min (M_hi, FM 0.45, belt 0.95, k 1.15) to {t_best:.2f} min (M_lo, FM 0.65, eta 0.866, k 1.0) [calc]")
Wh_p42 = 8 * P42A["Ah"] * P42A["V"]; Wh_use = 0.8 * Wh_p42; m_p42 = 8 * P42A["m"] + 0.07
dm = m_p42 - 0.531
t_p42, T_p42 = hover_t(M + dm, FM_c, Wh_use)
print(f"  OPTION 8S1P Molicel P42A: {Wh_p42:.0f} Wh nominal [calc 8*4.2*3.6], 80 % usable {Wh_use:.0f} Wh, pack {m_p42:.3f} kg ({dm:+.3f} vs repo 0.531 kg) -> hover {t_p42:.2f} min at {M+dm:.2f} kg [calc]")
I_bus = P_bus / 28.8
print(f"  bus current {I_bus:.1f} A at 28.8 V nominal = {I_bus/2.7:.1f} C on the repo 8S 2.7 Ah pack [calc]; at the 180 s peak about {I_bus*TW_PLACE:.0f} A; P42A pack limit 45 A [looked-up, via C2]")
OUT["hover"] = dict(t=t_c, t_lo=t_worst, t_hi=t_best, P_sh=P_sh, P_bus=P_bus, Q=Q_rot, rpm=rpm_d, tip=tip, A=A_disc, p42=t_p42)

# ---- rotor inertia and spin momentum
sigma_dome = 1.8
phi1, phi2 = math.radians(-20), math.radians(90)
I_dome = 2 * math.pi * sigma_dome * RB**4 * ((math.sin(phi2) - math.sin(phi2)**3 / 3) - (math.sin(phi1) - math.sin(phi1)**3 / 3))
I_dome *= 0.45 / (sigma_dome * 2 * math.pi * RB**2 * (1 + math.sin(math.radians(20))))   # scale to the 0.45 kg shell mass
m_bl = 0.070
I_bl = Nb * m_bl * (R_ROT**3 - r_h**3) / (3 * (R_ROT - r_h))
I_rot = I_dome + I_bl
H = I_rot * Om
KE = 0.5 * I_rot * Om**2
print(f"  rotor inertia: dome {I_dome:.4f} + blades {I_bl:.4f} = {I_rot:.4f} kg m2 [calc]; H = I Omega = {H:.2f} N m s (repo controller loses damping at 0.5); KE {KE:.0f} J = {KE/3600:.3f} Wh")
OUT["rotor"] = dict(I=I_rot, H=H, KE=KE, Om=Om)

# =====================================================================================
# 4. MOTOR, GEAR, THRUST MARGIN, HEAT   (TWO MN5008-class motors on one belt; one motor failed)
# =====================================================================================
print("\n=== 4. MOTORS + GEAR (2 x MN5008 KV340 class on one ring pulley) ===")
N_MOT = 2
kt = 60 / (2 * math.pi * MN5008["KV"])
V_SAG = 26.0
print(f"kt = 60/(2 pi KV) = {kt:.4f} N m/A; Rphase = Rpp/2 = {MN5008['Rpp']/2*1000:.1f} mOhm [calc; Rpp 55 mOhm looked-up]")
Q_one = Q_rot
print(f"  ONE motor first: peak torque {kt*MN5008['Ipk']:.2f} N m x G x 0.96; at G 4.5 that is {kt*MN5008['Ipk']*4.5*0.96:.2f} N m on the rotor against a hover need {Q_one:.2f} -> TW {kt*MN5008['Ipk']*4.5*0.96/Q_one:.2f}, motor at {100*Q_one/4.5/0.96/(kt*MN5008['Ipk']):.0f} % of peak. One motor does not work.")
print("  gear ratio sweep, TW = min(torque margin, rpm margin); T ~ Omega^2 and Q ~ Omega^2 at fixed pitch")
best_G = None
for Gt in (3.0, 3.5, 3.8, 4.0, 4.5):
    Q_pk = N_MOT * kt * MN5008["Ipk"] * Gt * 0.96
    tw_q = Q_pk / Q_rot
    rpm_av = (V_SAG - MN5008["Ipk"] * MN5008["Rpp"] / 2 * 1.5) * MN5008["KV"] / Gt
    tw_n = (rpm_av / rpm_d)**2
    TWg = min(tw_q, tw_n)
    print(f"    G {Gt}: torque margin {tw_q:.2f}, rpm margin {tw_n:.2f} (rotor rpm available {rpm_av:.0f}) -> TW {TWg:.2f}")
    if best_G is None or TWg > best_G[1] + 1e-9: best_G = (Gt, TWg)
G = best_G[0]; TW = best_G[1]
print(f"  CHOSEN G = {G}: TW = {TW:.2f} for 180 s [calc] (rough 1.43 used a guessed 1.2 N m motor). The 180 s peak rating is a vendor claim from a snippet.")
Q_mot = Q_rot / G / 0.96
I_mot = Q_mot / N_MOT / kt
rpm_mot = rpm_d * G
P_cu = N_MOT * 1.5 * I_mot**2 * (MN5008["Rpp"] / 2)
P_fe = N_MOT * 8.0         # iron + windage per motor at 6000-8000 rpm [guessed]
eta_mot = P_sh / 0.96 / (P_sh / 0.96 + P_cu + P_fe)
print(f"  at hover: {Q_mot/N_MOT:.2f} N m per motor ({100*Q_mot/N_MOT/(kt*MN5008['Ipk']):.0f} % of peak), {I_mot:.1f} A each, {rpm_mot:.0f} rpm, copper {P_cu:.0f} W total, iron {P_fe:.0f} W, motor efficiency {eta_mot:.3f} [calc]")
print(f"  (repo RO80 KV105 direct drive instead: {Q_rot:.2f} N m / Kt 0.087 = {Q_rot/RO80['Kt']:.1f} A, copper {1.5*(Q_rot/RO80['Kt'])**2*0.060:.0f} W; "
      f"hover torque is {100*Q_rot/RO80['T_peak']:.0f} % of its 4 N m peak and {Q_rot/RO80['T_rated']:.1f}x its 1.3 N m rating; the repo's own model aborts at 130 C after 144 s at 2.74 N m -> REJECTED)")
C_w, C_c = 32.0, 50.0       # J/K winding+stator, case+rotor of ONE 135 g motor [guessed]
R_wc, R_ca = 1.0, 1.5       # K/W winding to case, case to the shell through a heat spreader [guessed]
Tw = Tc = 30.0; dt = 0.5; t_ = 0.0; T120 = None
while t_ < 360:
    qwc = (Tw - Tc) / R_wc; qca = (Tc - 30.0) / R_ca
    Tw += dt * (P_cu / N_MOT - qwc) / C_w; Tc += dt * (P_fe / N_MOT + qwc - qca) / C_c
    t_ += dt
    if T120 is None and Tw >= 120: T120 = t_
print(f"  winding temperature of each motor after 300 s of hover: ~{Tw:.0f} C (loss {(P_cu+P_fe)/N_MOT:.0f} W each; 120 C reached at {T120 if T120 else '> 360'} s) [calc, two-node, R and C guessed]")
OUT["motor"] = dict(G=G, TW=TW, Q_mot=Q_mot, I=I_mot, Tw=Tw, T120=T120)

# =====================================================================================
# 5. BLADE LOADS AND THE PASSIVE DEPLOY
# =====================================================================================
print("\n=== 5. BLADE LOADS, DEPLOY ===")
F_root = m_bl * Om**2 * (r_h + L_b / 2)
m_out = 0.030
F_mid = m_out * Om**2 * (r_h + 0.75 * L_b)
print(f"  Omega {Om:.0f} rad/s. Root pull = 0.070*Om^2*(r_h+L/2) = {F_root:.0f} N; mid hinge = 0.030*Om^2*(r_h+0.75L) = {F_mid:.0f} N [calc, masses guessed] (rough 662 / 418)")
T_bl = T_req / Nb
M_flap = T_bl * 0.65 * (R_ROT - r_h) * 0.8
print(f"  blade thrust {T_bl:.1f} N at 0.65 R -> flap bending at the root about {M_flap:.1f} N m (the root pin is a vertical-axis pin: it carries pull and drag, the root cantilever carries the flap moment) [calc]")
pin_d, lug_t = 4.0e-3, 2.0e-3
tau_pin = F_root / (2 * math.pi * (pin_d / 2)**2)
brg = F_root / (2 * pin_d * lug_t)
print(f"  4 mm steel pin in double shear: {tau_pin/1e6:.0f} MPa; bearing on 2 x 2 mm aluminium lugs: {brg/1e6:.0f} MPa [calc] -> lugs must be steel or the pin must run in a bush; PETG inserts are out (rough said machined lugs; this checks it)")
# centrifugal opening moment about the vertical root pin at stow angle alpha from the inward radial
def M_open(alpha, Om_, m=m_bl, ell=0.10):
    return m * Om_**2 * ell * r_h * math.sin(alpha)
spring = 0.06     # N m return spring + detent torque [guessed]
Om_dep = math.sqrt(spring / (m_bl * 0.10 * r_h * math.sin(math.radians(10))))
Om_dep0 = math.sqrt(spring / (m_bl * 0.10 * r_h * math.sin(alpha0)))
print(f"  opening moment about the pin = m*Om^2*l*r_h*sin(alpha) [calc: blade CG l = 0.10 m, r_h {r_h:.3f}]. Zero at alpha = 0, so the rest angle is 30 deg; "
      f"a {spring} N m spring holds it shut below {Om_dep0*60/2/math.pi:.0f} rpm and the blade is fully out only above {Om_dep*60/2/math.pi:.0f} rpm (10 deg from the stop) [calc]")
print(f"  at full speed the moment 10 deg from the stop is {M_open(math.radians(10), Om):.1f} N m: a hard stop with a spring pawl is needed and takes the drag torque {Q_rot/Nb/0.3:.1f} N at r 0.3 m [calc]")
lag_nat = math.sqrt(1.5 * r_h / (R_ROT))
print(f"  if the pin were left free it is a lag hinge with natural frequency about {lag_nat:.2f} per rev (uniform blade) = soft in-plane, ground resonance risk -> the pin is LOCKED in flight, so the rotor is rigid [calc]")
print("  Spin-down: below the spring rpm the blades return into the slits by themselves; the ESC must brake to that rpm before the rotor stops, or they hang out.")
OUT["blade"] = dict(F_root=F_root, F_mid=F_mid, brg=brg / 1e6)

# =====================================================================================
# 6. FLIGHT CONTROL
# =====================================================================================
print("\n=== 6. FLIGHT CONTROL ===")
dv, dl, db, L_v, q_v, vi = wake_losses(T_req, Q_rot)
S_v, n_v, r_v, n_leg = 0.05, 8, 0.265, 2
S_tot = S_v * n_v
CL_MAX = 1.1        # low-AR flat panel with a slotted edge [guessed; rough 1.2]
CL_hold = L_v / (q_v * S_v)
AR_v = 0.24**2 / S_v
print(f"vane geometry: 8 panels (2 per leg, parallel planes 0.10 m apart, both on the leg's ab/ad shaft), span 0.24 m (r 0.15-0.39), chord 0.21 m, S = {S_v} m2 each, {S_tot:.2f} m2 total, AR {AR_v:.1f} [concept 0.16-0.36 m2]")
print(f"  v_i {vi:.2f} m/s; q at panels (1.4 v_i) {q_v:.0f} Pa; each panel holds F = Q/(8 r) = {Q_rot:.2f}/(8*{r_v}) = {L_v:.2f} N -> CL_hold = {CL_hold:.2f} [calc]  (rough 0.76)")
S4 = 4 * 0.06
CL4 = (Q_rot / r_v) / (q_v * S4)
S_need = (Q_rot / r_v) / (q_v * 0.7)
print(f"  with only 4 panels (0.24 m2, the rough layout) CL_hold would be {CL4:.2f} against CL_max {CL_MAX}: no control left. Area for CL_hold 0.7: S_total = (Q/r)/(q*0.7) = {S_need:.2f} m2 [calc]")
dCL = CL_MAX - CL_hold
dF = q_v * S_v * dCL
h_v = 0.20          # panel centre below the CG [guessed: CG -0.01 m, panels centred at -0.21 m]
M_vane = 2 * h_v * n_leg * dF
print(f"  spare CL {dCL:.2f} (CL_max {CL_MAX} guessed) -> spare force {dF:.2f} N per panel; roll or pitch moment = 2 legs x 2 panels x dF x h = 2*{h_v}*2*{dF:.2f} = {M_vane:.2f} N m per axis [calc] (rough 0.56)")
print(f"  vane induced drag in the wake: {dv:.2f} N for all 8 (4 panels would give about {dv*2:.1f} N: induced drag goes with F^2 per panel) with e = {E_VANE} [guessed]")
m_leg_move = 2 * STS3250["m"] + 0.095 + 0.040
d_leg = 0.040
M_leg_trim = 2 * m_leg_move * g * d_leg
M_slide = 0.44 * g * 0.030
print(f"  trim, slow (<0.5 Hz): pack slide 0.44 kg x 30 mm = {M_slide:.2f} N m [repo]; legs as masses: 2 legs per axis x {m_leg_move:.2f} kg x {d_leg*1000:.0f} mm = {M_leg_trim:.2f} N m [calc, guessed travel]")
M_cg = 0.10
print(f"  CG error 0.10 N m = {M_cg/T_req*1000:.2f} mm of offset at T = {T_req:.1f} N [calc]; trim available {M_slide+M_leg_trim:.2f} N m -> {(M_slide+M_leg_trim)/M_cg:.1f}x; the vanes are NOT used for it")
cl_mean = 6 * best["ctos"]
def M_gust(V):
    return Nb * 0.5 * rho * 0.050 * cl_mean * Om * V * (R_ROT**3 - r_h**3) / 3
dMdV = M_gust(1.0); M_g3 = M_gust(3.0)
M_ball_g = 0.5 * rho * 0.47 * math.pi * RB**2 * 3.0**2 * 0.04
print(f"  gust on a RIGID 3-blade rotor (no flapping): M = Nb*0.5*rho*c*cl*Om*V*(R^3-r_h^3)/3 = {dMdV:.3f} N m per m/s (cl {cl_mean:.2f}); 3 m/s -> {M_g3:.2f} N m; ball drag moment {M_ball_g:.3f} N m [calc, uniform inflow, first harmonic only]")
V_fast = M_vane / (dMdV + M_ball_g / 3)
V_slow = (M_vane + M_leg_trim + M_slide - M_cg) / (dMdV + M_ball_g / 3)
print(f"  gust the control can hold (0.10 CG error already trimmed out by the slides): vanes alone {M_vane:.2f} N m -> {V_fast:.1f} m/s; with legs and pack added (slow gusts) {M_vane+M_leg_trim+M_slide-M_cg:.2f} N m -> {V_slow:.1f} m/s [calc]. Repo closed loop fails above 1.5 m/s.")
print(f"  authority / demand for a 3 m/s gust + 0.1 N m CG error: vanes only {M_vane/(M_g3+M_ball_g+M_cg):.2f}; all trim sources {(M_vane+M_leg_trim+M_slide)/(M_g3+M_ball_g+M_cg):.2f} [calc]; demand with the CG error trimmed out = {M_g3+M_ball_g:.2f} N m")
Itr = 0.060
print(f"  gyro: H = {H:.2f} N m s; body transverse inertia ~{Itr} kg m2 [guessed]; nutation H/I = {H/Itr:.0f} rad/s = {H/Itr/2/math.pi:.0f} Hz; full vane moment precesses the axis at {M_vane/H:.2f} rad/s = {math.degrees(M_vane/H):.1f} deg/s [calc]")
print(f"  tilting 5 deg for translation at full authority takes {math.radians(5)/(M_vane/H):.2f} s. The loop must be gyro-aware (cross-coupled) and run at >= 200 Hz for the nutation.")
Q_yaw = n_v * q_v * S_v * dCL * r_v
Iz = 0.055
print(f"  yaw: all ab/ad angles together change the anti-torque; spare {Q_yaw:.2f} N m up, down to 0 -> yaw accel {Q_yaw/Iz:.0f} rad/s2 (Iz {Iz} guessed) [calc]")
Mh = n_leg * L_v * 0.11
P_hold = 4 * 12 * STS3215["I_stall"] * (Mh / STS3215["stall"]) / 0.9
print(f"  servo holding power: each ab/ad servo holds {Mh:.2f} N m = {100*Mh/STS3215['stall']:.0f} % of stall -> I = 2.7 A x that = {STS3215['I_stall']*Mh/STS3215['stall']:.2f} A at 12 V; four servos {P_hold:.0f} W through a 0.9 buck [calc]; the rough had no such term. "
      f"With 8 five-bar servos idle (~1 W each) the fixed load is {P_FIXED:.0f} W (30 W avionics [repo] + 21 + 8)")
OUT["ctrl"] = dict(CL_hold=CL_hold, CL4=CL4, M_vane=M_vane, M_trim=M_slide + M_leg_trim, V_fast=V_fast, V_slow=V_slow, M_g3=M_g3, H=H, S_need=S_need)
F_land = 0.5 * M * 0.5**2 / 0.02
print(f"  landing on 4 legs at 0.5 m/s, 20 mm of leg compliance: mean force {F_land:.0f} N ({F_land/4:.0f} N per leg) [calc]. Foot friction holds the spin-down torque (mu 0.5 x W x 0.19 = {0.5*W*0.19:.1f} N m vs Q {Q_rot:.1f}).")
print(f"  sensitivity: if FM were 0.65 instead of 0.55: Q = {Q_of(T_req, 0.65):.2f} N m, CL_hold {(Q_of(T_req,0.65)/r_v/n_v)/(q_v*S_v):.2f}; if 0.45: Q = {Q_of(T_req, 0.45):.2f}, CL_hold {(Q_of(T_req,0.45)/r_v/n_v)/(q_v*S_v):.2f}")

# =====================================================================================
# 7. WALKING LEG: ab/ad + coaxial five-bar (3 driven DOF per leg)
# =====================================================================================
print("\n=== 7. WALKING LEG ===")
L1, L2 = 0.075, 0.140
R_HIP, Z_HIP = 0.100, -0.090
Z_FOOT = -0.220
print(f"Joint layout per leg (azimuth phi): (1) ab/ad axis = the horizontal radial line through the hip, STS3215, in two bearings; it swings the whole leg plane sideways (foot goes tangential). "
      f"(2,3) two STS3250 with coaxial tangential axes on the cradle drive proximal links L1 {L1*1e3:.0f} mm; distal links L2 {L2*1e3:.0f} mm meet at the foot (five-bar).")
print(f"  hip at r {R_HIP} m, z {Z_HIP} m: |hip| = {math.hypot(R_HIP, Z_HIP):.3f} m inside the 0.15 m shell [calc]. Foot reach |P-hip| in [{(L2-L1)*1e3:.0f}, {(L1+L2)*1e3:.0f}] mm [calc]. Ground at z {Z_FOOT} m, ball bottom clearance {(-RB-Z_FOOT)*1000:.0f} mm.")
def ik5(x, z):
    d = math.hypot(x, z); ph = math.atan2(z, x)
    c = (L1**2 + d**2 - L2**2) / (2 * L1 * d)
    if abs(c) > 1 or d > L1 + L2 or d < L2 - L1: return None
    a = math.acos(c)
    return ph + a, ph - a
def fk5(t1, t2):
    dl = 0.5 * (t1 - t2); ph = 0.5 * (t1 + t2)
    d = L1 * math.cos(dl) + math.sqrt(L2**2 - (L1 * math.sin(dl))**2)
    return np.array([d * math.cos(ph), d * math.sin(ph)])
def foot_local(q):
    """q = (gamma, t1, t2) -> foot relative to hip in (radial, tangential, up)."""
    gm, t1, t2 = q
    p = fk5(t1, t2); D = -p[1]
    return np.array([p[0], D * math.sin(gm), -D * math.cos(gm)])
def ik3(u, v, h):
    gm = math.atan2(v, h); D = math.hypot(v, h)
    s = ik5(u, -D)
    if s is None: return None
    return np.array([gm, s[0], s[1]])
def joint_torques(q, F):
    J = np.zeros((3, 3)); e = 1e-6
    for j in range(3):
        dq = np.zeros(3); dq[j] = e
        J[:, j] = (foot_local(q + dq) - foot_local(q - dq)) / (2 * e)
    return J.T @ F      # F = force on the foot from the ground, in (radial, tangential, up); equilibrium torque each joint must give

Fz = W / 3
print(f"  3 legs carry W = {W:.1f} N: {Fz:.1f} N per foot (crawl gait). Lever arms: foot to hip horizontally u = r_foot - r_hip.")
def worst_torques(r_foot, stride):
    worst = np.zeros(3); wp = None
    for ang in np.linspace(0, 2 * math.pi, 16, endpoint=False):
        for s in np.linspace(-stride / 2, stride / 2, 5):
            X = r_foot + s * math.cos(ang) * 1.0; Yv = s * math.sin(ang)
            u = X - R_HIP; v = Yv; h = Z_HIP - Z_FOOT
            q = ik3(u, v, h)
            if q is None: return None, None
            for fr in (-0.3, 0.0, 0.3):
                for ft in (-0.3, 0.0, 0.3):
                    t = np.abs(joint_torques(q, np.array([fr * Fz, ft * Fz, Fz])))
                    if (t > worst).any(): wp = (u, v, h)
                    worst = np.maximum(worst, t)
    return worst, wp
print("  sweep of stance foot radius (stride 0.11 m, friction forces up to 0.3 Fz both ways) - worst joint torque N m (ab/ad, five-bar A, five-bar B):")
choice = None
for rf in (0.16, 0.17, 0.18, 0.19, 0.20):
    wt, wp = worst_torques(rf, 0.11)
    if wt is None:
        print(f"    r_foot {rf}: out of reach"); continue
    print(f"    r_foot {rf}: {wt[0]:.2f} / {wt[1]:.2f} / {wt[2]:.2f}   (STS3215 stall 2.94, rated 0.98; STS3250 stall 4.9, rated 1.57)")
R_FOOT = 0.18
wt, wp = worst_torques(R_FOOT, 0.11)
TM_stall_ab = STS3215["stall"] / wt[0]; TM_stall_5 = STS3250["stall"] / max(wt[1], wt[2])
TM_rate_ab = STS3215["rated"] / wt[0]; TM_rate_5 = STS3250["rated"] / max(wt[1], wt[2])
print(f"  CHOSEN r_foot {R_FOOT} m: worst torques {wt[0]:.2f} / {wt[1]:.2f} / {wt[2]:.2f} N m [calc]; margin on STALL: ab/ad {TM_stall_ab:.2f}, five-bar {TM_stall_5:.2f}; margin on RATED: ab/ad {TM_rate_ab:.2f}, five-bar {TM_rate_5:.2f}")
q0 = ik3(R_FOOT - R_HIP, 0.0, Z_HIP - Z_FOOT)
tn = np.abs(joint_torques(q0, np.array([0, 0, Fz])))
print(f"  nominal stance (foot straight below the stride centre, no friction): ab/ad {tn[0]:.2f}, five-bar {tn[1]:.2f} / {tn[2]:.2f} N m; the vertical-load lever arm is u = {R_FOOT-R_HIP:.2f} m, foot depth {Z_HIP-Z_FOOT:.2f} m")
# gait: crawl, 4 legs, same logic as rough but with the 3-DOF reach check
az = {"RF": -45.0, "LF": 45.0, "LH": 135.0, "RH": -135.0}
base_xy = {n: R_FOOT * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]) * (0.186 / 0.18 if False else 1.0) for n, a in az.items()}
STEP, DUTY, LIFT = 0.11, 0.75, 0.03
phase0 = {"LH": 0.0, "LF": 0.25, "RH": 0.5, "RF": 0.75}
def foot_xy(n, t):
    p = (t - phase0[n]) % 1.0
    x = base_xy[n].copy()
    if p < 1 - DUTY:
        x[0] += -STEP / 2 + STEP * p / (1 - DUTY); return x, False
    x[0] += STEP / 2 - STEP * (p - (1 - DUTY)) / DUTY; return x, True
def sdist(c, tri):
    ds = []
    for i in range(3):
        a, b, o = tri[i], tri[(i + 1) % 3], tri[(i + 2) % 3]
        e = b - a; nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        if np.dot(o - a, nrm) < 0: nrm = -nrm
        ds.append(np.dot(c - a, nrm))
    return min(ds)
S_MAX = 0.025
grid = [np.array([x, y]) for x in np.linspace(-S_MAX, S_MAX, 21) for y in np.linspace(-S_MAX, S_MAX, 21) if math.hypot(x, y) <= S_MAX + 1e-9]
ssm = ssm0 = 1e9; reach_fail = 0; tmax = np.zeros(3)
for t in np.linspace(0.02, 0.98, 97):
    st = []
    for n, a in az.items():
        xy, stance = foot_xy(n, t)
        ph = math.radians(a)
        u = xy[0] * math.cos(ph) + xy[1] * math.sin(ph) - R_HIP
        v = -xy[0] * math.sin(ph) + xy[1] * math.cos(ph)
        h = Z_HIP - Z_FOOT + (0.0 if stance else LIFT)
        q = ik3(u, v, h)
        if q is None: reach_fail += 1
        if stance:
            st.append(xy)
            if q is not None:
                tmax = np.maximum(tmax, np.abs(joint_torques(q, np.array([0.0, 0.0, Fz]))))
    if len(st) != 3: continue
    ssm = min(ssm, max(sdist(c, st) for c in grid)); ssm0 = min(ssm0, sdist(np.zeros(2), st))
v_walk = STEP / 2.2
print(f"  gait: crawl, 4 legs, duty {DUTY}, stride {STEP} m, lift {LIFT*1000:.0f} mm, cycle 2.2 s [guessed, as C2] -> speed {v_walk:.3f} m/s [calc]; reach failures along the gait: {reach_fail} [calc]")
print(f"  static stability margin mid-stride: {ssm*1000:.1f} mm with body sway <= {S_MAX*1000:.0f} mm, {ssm0*1000:.1f} mm with none [calc]; sway comes from the stance legs themselves, not the pack")
print(f"  vertical-load-only torques along the gait: {tmax[0]:.2f} / {tmax[1]:.2f} / {tmax[2]:.2f} N m")
print("  Ring of three loaded legs, lever arms: the ab/ad servo only sees foot sideways offset v x Fz plus friction x depth; five-bar servos see (u x Fz) split between them.")
# turning / step height
print("  turning: rotate the foot circle about the body axis; max stride along the tangent comes from the ab/ad swing +-25 deg [calc: 0.13*tan 25 = 0.06 m].")
# flight posture and vane loads
print(f"  flight: two panels per leg lift {n_leg*L_v:.1f}-{n_leg*q_v*S_v*CL_MAX:.1f} N at about 0.11 m below the ab/ad axis -> {n_leg*L_v*0.11:.2f}-{n_leg*q_v*S_v*CL_MAX*0.11:.2f} N m on the ab/ad servo, taken as torque only; the radial-axis shaft runs in two bearings 50 mm apart so the panel side load (up to {n_leg*q_v*S_v*CL_MAX:.1f} N) and drag go to the bearings, not the servo spline [calc]. Cephalo-3 lesson kept.")
OUT["legs"] = dict(worst=wt, TM_stall_ab=TM_stall_ab, TM_stall_5=TM_stall_5, TM_rate_ab=TM_rate_ab, TM_rate_5=TM_rate_5, ssm=ssm, v=v_walk, reach_fail=reach_fail)
# side load on the five-bar servo shafts (Cephalo-3: STS3215 side load unrated)
F_link = Fz * 1.5
print(f"  link force at the five-bar pins up to ~{F_link:.0f} N (1.5 x Fz) [guessed factor]; the STS3250 is double-shaft, so the free end sits in a bearing and the servo gets torque only [looked-up: double shaft].")

# =====================================================================================
# 8. ROLLING (kept short, Forest: minor line)
# =====================================================================================
print("\n=== 8. ROLLING (3 lines) ===")
m_pack, e_roll = 0.44, 0.080
T_pend = m_pack * g * e_roll * 0.7
T_motor = 0.85 * N_MOT * kt * MN5008["Ipk"] * G * 0.96
crr_t = 0.01 * M * g * RB
slope = math.degrees(math.asin(max(0, (T_pend - crr_t) / (M * g * RB))))
print(f"1. Drive: motor through the same {G}:1 belt turns the band below 130 rpm (v = {130*2*math.pi/60*RB:.2f} m/s); the stator hangs as the pendulum with the 3-axis pack stage at +-80 mm radial: T = 0.44*9.81*0.080*0.7 = {T_pend:.2f} N m (motor cap {T_motor:.1f}), rolling resistance {crr_t:.3f} N m (Crr 0.01 guessed) -> slope {slope:.1f} deg [calc] (rough 0.3 deg: the stroke was +-40 mm).")
print("2. Steering: axial pack shift leans the ball so the band's contact moves up the spherical tread (+-20 deg lean, turn radius 0.41 m, rough).")
print("3. Tip-up to axis vertical for the transform uses the same axial pack shift: heavy end down, as a weighted ball.")
OUT["roll"] = dict(T=T_pend, slope=slope)

# =====================================================================================
# 9. SEALING THE BALL FOR ROLLING
# =====================================================================================
print("\n=== 9. SEALING ===")
seam_lat = -28.0
seam_len = 2 * math.pi * RB * math.cos(math.radians(seam_lat))
print(f"  rotor/stator seam moved from lat -20 to {seam_lat:.0f} deg so a 20 deg lean never puts the tread edge on the seam; length {seam_len:.2f} m [calc]")
line_load = 10.0; mu_s = 0.3
T_lip = line_load * seam_len * mu_s * RB * math.cos(math.radians(seam_lat))
print(f"  contact lip at the seam, line load {line_load:.0f} N/m [guessed]: drag torque {T_lip:.2f} N m; in flight at {Om:.0f} rad/s that is {T_lip*Om:.0f} W = {100*T_lip*Om/P_bus:.0f} % of hover power [calc] -> REJECT a contact lip for flight.")
print(f"  at rolling speed 13.6 rad/s the same lip costs {T_lip*13.6:.1f} W [calc]. Choice: non-contact labyrinth (0.4 mm gap, two grooves) at the seam, plus a lip on a lift-off ring that centrifugal force opens above ~400 rpm (unproven).")
print("  other joints: 3 blade slits (closed by TPU flap lips, no sliding in flight) ; pole bearing double lip seal (small radius, 10 mm: lip drag ~0.01 N m) ; 4 leg doors with a silicone bead, spring shut, static.")
print("  Protection goal: dust and splash while rolling (IP4x class [guessed]); not water-tight. Seal length total about "
      f"{seam_len + 3*0.17*2 + 4*0.35:.1f} m [calc].")

# =====================================================================================
# 10. TRANSFORM SEQUENCE AND TIMES
# =====================================================================================
print("\n=== 10. TRANSFORM SEQUENCE ===")
e_ax = 0.44 * 0.09 / M
T_tip = M * g * e_ax
w_n = math.sqrt(T_tip / (0.164 + M * RB**2))
print(f"  tip-up (step 1): pack axial shift 0.09 m moves the CG {e_ax*1000:.1f} mm along the axis; restoring torque {T_tip:.2f} N m; rolling pendulum quarter period = (pi/2)/sqrt(T/(I_c+M R^2)) = {math.pi/2/w_n:.1f} s [calc, I_c 0.164 repo]")
t_leg = 0.133 * 90 / 60 * 2          # STS3250 0.133 s per 60 deg, 90 deg twice [looked-up speed, no load]
print(f"  legs out (step 3): doors 0.3 s, five-bar 90 deg at 0.133 s/60 deg = {t_leg:.1f} s, stand-up lifts the ball {(-RB-Z_FOOT)*1000:.0f} mm clear [calc]")
print(f"  spool (step 5): KE {KE:.0f} J; average 3 N m gives {I_rot*Om/3.0:.1f} s to {rpm_d} rpm; ESC 2 of the motors peak {N_MOT*kt*MN5008['Ipk']*G*0.96:.1f} N m on the rotor; the reaction is held by foot friction ({0.5*W*0.19:.1f} N m) until the feet leave the ground [calc]")
print(f"  spin-down (step 8): KE {KE:.0f} J braked by the ESC at 3 N m in {I_rot*Om/3.0:.1f} s; blades fold below ~{Om_dep0*60/2/math.pi:.0f} rpm")
print("  STEPS: 1 tip-up with the pack (axis vertical, stator cap down); 2 open 4 doors; 3 legs out, stand up; 4 (optional) walk; 5 fan-fold panels open (spring, latch, 0.5 s), ab/ad servos set the vane angle;")
print("         6 spool: blades swing out at ~110-190 rpm by centrifugal force and the pawls lock; vanes already at hover angle; 7 thrust > W, lift off, hover, fly; 8 land on the legs, ESC brakes the rotor, blades spring back into the slits;")
print("         9 fold panels, legs fold, doors close; 10 pack axial shift to the opposite sign + radial offset tips the ball onto the band, axis horizontal; 11 roll.")
OUT["t_spool"] = I_rot * Om / 3.0

# =====================================================================================
# 11. SUMMARY LINES
# =====================================================================================
print("\n=== SUMMARY ===")
print(f"mass {M:.2f} kg ({M_lo:.2f}-{M_hi:.2f}); hover {t_c:.2f} min ({t_worst:.2f}-{t_best:.2f}); P42A pack {t_p42:.2f} min; rpm {rpm_d}; tip {tip:.0f} m/s; Q {Q_rot:.2f} N m; TW {TW:.2f}")
print(f"CL_hold {CL_hold:.2f}; vane moment {M_vane:.2f} N m; gust held {V_fast:.1f}/{V_slow:.1f} m/s; H {H:.2f} N m s; root pull {F_root:.0f} N")
print(f"walk: torques {wt[0]:.2f}/{wt[1]:.2f}/{wt[2]:.2f} N m, rated margin {TM_rate_ab:.2f}/{TM_rate_5:.2f}, SSM {ssm*1000:.1f} mm, v {v_walk:.3f} m/s")
