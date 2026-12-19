"""C7 aero/structure/drive attack.  Own arithmetic; all inputs tagged. Run: python3 -I c7_aero_struct.py
Study reference values (scoring_peel.py C7): M 4.912 kg, rpm 956 (scaled from 979 @5.146), FM 0.55, k 1.28, R 0.5, 2 rotors x 2 blades,
blade 75 g (3 x 25 g), segments 0.17 m, hinge force 'F=290 N' used in the score.
"""
import math

RHO, G = 1.2, 9.81
M = 4.912; W = M * G
R, c = 0.5, 0.06
A = math.pi * R * R
KINT, FM, ETA, PAV = 1.28, 0.55, 0.83, 30.0

print("== 1. headline reproduction (study recipe) ==")
Pid = W ** 1.5 / math.sqrt(2 * RHO * A)
Psh = Pid * KINT / FM
bus = Psh / ETA + PAV
print(f" Pid {Pid:.1f} W, Psh {Psh:.1f} W, bus {bus:.1f} W, {3600/bus:.2f} min  (study 244/567/713/5.05) -> reproduces")
om = 956 * 2 * math.pi / 60
Qh = Psh / 2 / om
print(f" Q/rotor {Qh:.2f} N m; motor torque after 4:1 and 0.97: {Qh/4/0.97:.2f} N m; motor shaft power {Psh/2/0.97:.0f} W each")
print(f" repo hub motor 1.3 N m cont @ 215 rad/s (=2053 rpm) = {1.3*215:.0f} W continuous  -> hover needs {Psh/2/0.97/(1.3*215):.2f}x continuous POWER (study quotes 0.54x, a torque ratio across a 4:1 gear)")
print(f" rough.py own mass line: motors '~0.6 N m cont. @3900 rpm' 0.35 kg each -> hover needs {Qh/4/0.97/0.6:.2f}x that at the study's central FM")
print(f" pack: 8S x 3.7 V x 2.7 Ah = {8*3.7*2.7:.1f} Wh nominal (study uses 60 Wh; 6S2.7Ah = {6*3.7*2.7:.1f}); hover bus current at 26 V = {bus/26:.1f} A = {bus/26/2.7:.1f} C")

print("\n== 2. endurance corrections not in the study recipe (each [guessed] size) ==")
base = 3600 / bus
def minutes(Psh_, extra_bus=0.0):
    return 3600 / (Psh_ / ETA + PAV + extra_bus)
print(f" base {base:.2f}")
print(f" belt 3 % [study's own guess]: {minutes(Psh/0.97):.2f} (4 % {minutes(Psh/0.96):.2f}); tooth-belt+two idler/tension loss 6 %: {minutes(Psh/0.94):.2f}")
for dl in (1.05, 2.5, 4.0):
    Wn = W + dl
    Pi2 = Wn ** 1.5 / math.sqrt(2 * RHO * A) * KINT / FM
    print(f" download {dl:.2f} N (study 1.05 N, ball+dome in the contracted wake can be 2-4 N): {minutes(Pi2):.2f}")
for extra in (0, 0.3, 0.5):
    Wn = (M + extra) * G
    Pi2 = Wn ** 1.5 / math.sqrt(2 * RHO * A) * KINT / FM
    print(f" mass +{extra:.1f} kg: {minutes(Pi2):.2f} ; with belt 3 % + 2.5 N download: {minutes((Wn+2.5)**1.5/math.sqrt(2*RHO*A)*KINT/FM/0.97):.2f}")
print(" combined 'my honest' case FM 0.50, belt 3 %, download 2.5 N, +0.3 kg:", end=" ")
Wn = (M + 0.3) * G + 2.5
print(f"{minutes(Wn**1.5/math.sqrt(2*RHO*A)*KINT/0.50/0.97):.2f} min")
print(" ... FM 0.45 same:", f"{minutes(Wn**1.5/math.sqrt(2*RHO*A)*KINT/0.45/0.97):.2f} min")

print("\n== 3. hinge/centrifugal worst cases ==")
mb = 0.075; mseg = mb / 3
rc = [0.085, 0.255, 0.42]
def Froot(rpm, mseg=mseg):
    w = rpm * 2 * math.pi / 60
    return mseg * w * w * sum(rc)
def couple(Tfac):
    return (W / 4) * (2 / 3 * R) / 0.020 * Tfac           # study's lug couple (20 mm lug), per blade at root
hov = 956
for tag, rpm, tf in (("hover", hov, 1.0), ("study 1.3x overspeed", 1.3 * hov, 1.3 ** 2),
                     ("scoring Tmax/W 1.91 (rpm x sqrt(1.91))", hov * math.sqrt(1.91), 1.91),
                     ("full-throttle runaway 8S 4.2 V/cell, Kv 230: no-load 7700 -> 1925 rotor rpm cap, loaded ~1.6x hover", hov * 1.6, 1.6 ** 2)):
    Fc = Froot(rpm); Cp = couple(tf)
    print(f" {tag:75s} rpm {rpm:5.0f} Fc {Fc:4.0f} N couple {Cp:4.0f} N resultant {math.hypot(Fc, Cp):4.0f} N  (score used F=290 N at hover)")
print(" if hinge hardware/ballast adds 20 g per blade at the outer 2 segments (CG balancing for flutter) -> root force at hover:", f"{Froot(hov, (0.075+0.020)/3):.0f} N")

print("\n== 4. torsion / divergence of a 60 mm chord, 5 mm thick (stow stack 3 x 5 mm) closed-skin blade, 0.51 m ==")
L = 0.51; mprime = 0.075 / L
Ic = mprime * (c * c / 12)               # about CG, EA at CG
print(f" Itheta' about EA at CG {Ic:.2e} kg m")
Aenc = 0.06 * 0.005 * 0.7; per = 0.125
Gm = 20e9                                # +-45 CFRP skin [guessed]
for ts in (0.3e-3, 0.5e-3, 0.8e-3):
    J = 4 * Aenc ** 2 / (per / ts)
    GJ = Gm * J
    w0 = math.pi / 2 / L * math.sqrt(GJ / Ic)
    wt = math.sqrt(w0 ** 2 + om ** 2)
    # divergence: Rayleigh with mode sin(pi y/2L)
    K = GJ * (math.pi / (2 * L)) ** 2 * L / 2
    Kc = om ** 2 * Ic * L / 2
    I_aero = 0.268 * L ** 3
    a = 5.0
    e_crit = (K + Kc) / (0.5 * RHO * om ** 2 * c * a * I_aero) / c      # e/c at which the aero moment equals structure + centrifugal
    print(f" skin {ts*1e3:.1f} mm: GJ {GJ:.4f} N m2, non-rotating torsion {w0/om:.2f}/rev, rotating {wt/om:.2f}/rev; divergence if AC-to-elastic-axis offset e > {e_crit*100:.1f} % chord")
GJ3 = Ic * (2 * L * 3 * om / math.pi) ** 2
print(f" GJ needed for 3/rev non-rotating torsion: {GJ3:.2f} N m2  (about {GJ3/(Gm*4*Aenc**2/(per/0.5e-3)):.0f}x the 0.5 mm-skin value)")
print(f" hinge pin slop: 0.10 mm over 20 mm lug span = {math.degrees(0.1e-3/20e-3):.2f} deg per hinge x 3 hinges (root, 0.17, 0.34) = {3*math.degrees(0.1e-3/20e-3):.2f} deg tip pitch play vs 0.34 deg the swash is meant to resolve")
print(f" blade KE per rotor {0.5*(2*(1/3)*0.075*R**2)*om**2:.0f} J, both rotors {2*0.5*(2*(1/3)*0.075*R**2)*om**2:.0f} J; 25 g tip segment at {om*R:.0f} m/s = {0.5*0.025*(om*R)**2:.0f} J")

print("\n== 5. control authority ==")
a = 5.0
Mbe = 0.5 * RHO * a * c * om ** 2 * math.radians(1) * R ** 4 / 4 * (2 / 2)
print(f" rigid-hub cyclic moment per deg per rotor {Mbe:.2f} N m (study 0.88 for 2 rotors uses same a=5)")
print(" CL margin: untwisted BEMT CLmax ~0.87 at hover (c7_aero_bemt.py); stall ~1.15 -> usable cyclic before stall about", f"{math.degrees((1.15-0.87)/a):.1f} deg; study quotes +-3 and +-6 deg as authority")
for d in (1.0, 2.0, 3.0):
    print(f"   +-{d:.0f} deg x 0.88 = {0.88*d:.2f} N m = {0.88*d/0.3:.1f}x of 0.3; CG tolerance {0.88*d/W*1000:.0f} mm")
print(" free-flap alternative (hinge at axis, no stop): thrust-vector tilt only: moment per deg = W*h*sin(1deg)")
for h in (0.15, 0.20, 0.25):
    print(f"   hub height above CG {h*1000:.0f} mm: {W*h*math.sin(math.radians(1)):.2f} N m per deg of tip-path tilt (needs {0.3/(W*h*math.sin(math.radians(1))):.1f} deg for 0.3)")

print("\n== 6. belt/pulley fit inside upper dome (own check, [guessed] sizes) ==")
Rin = 0.148
Dp = 0.127; dp = Dp / 4; fl = 0.004
print(f" rotor pulley OD {Dp*1000:.0f} mm (study script: tension 37 N at 63.5 mm radius) + flanges; motor pulley {dp*1000:.1f} mm")
Cmin = (Dp + dp) / 2 + 0.006
print(f" min belt centre distance {Cmin*1000:.0f} mm -> motor axis at r {Cmin*1000:.0f} mm, 60 mm outrunner outer radius at r {1000*(Cmin+0.03):.0f} mm")
for zc in (0.02, 0.04, 0.06, 0.08, 0.10):
    ravail = math.sqrt(Rin ** 2 - (zc + 0.02) ** 2)          # motor top at zc+20 mm
    rp = math.sqrt(Rin ** 2 - (zc + 0.012) ** 2)             # pulley top (15 mm belt + flange)
    print(f"   belt plane z={zc*1000:3.0f} mm above equator: sphere radius at motor top {ravail*1000:5.1f} mm vs needed {1000*(Cmin+0.03):.0f}; at pulley top {rp*1000:5.1f} vs {Dp*500+4:.0f} -> motor fits {ravail>=Cmin+0.03}, pulley fits {rp>=Dp/2+0.004}")
print(" two belts need two planes >= 20 mm apart and both motors beside the mast; stage needs the equatorial +-100 mm slab; swash and hubs sit above the pole.")
Q4 = 1.91 * Qh
for dpul in (0.127, 0.08):
    Fnet = Qh / (dpul / 2); Fmax = Q4 / (dpul / 2)
    print(f" pulley {dpul*1000:.0f} mm: net belt force hover {Fnet:.0f} N, Tmax {Fmax:.0f} N; radial load on mast bearing ~2.2x net+pretension {2.2*Fmax:.0f} N at Tmax")
print(f" bearing L10, 6800-class C~2 kN, P=200 N at 956 rpm: {(2000/200)**3*1e6/(956*60):.0f} h  (belt not binding)")

print("\n== 7. fold-hinge bending couple with a physically available stop arm (own check) ==")
# lift per blade L = W/4 distributed ~ r^2 (BEMT shows CL roughly flat, so r^2 is the right first cut)
Lb = W / 4
k = Lb / (R ** 3 / 3)
def Mbend(rh):
    return k * (R ** 4 / 4 - rh * R ** 3 / 3 - (rh ** 4 / 4 - rh * rh ** 3 / 3))
for rh, name in ((0.0, "root hinge (hub)"), (0.17, "fold hinge 1 (r 0.17)"), (0.34, "fold hinge 2 (r 0.34)")):
    Mh = Mbend(rh)
    # outboard centrifugal: segments outboard of the hinge
    outer = {0.0: rc, 0.17: rc[1:], 0.34: rc[2:]}[rh]
    for arm in (0.005, 0.010, 0.020):
        Fc = mseg * om ** 2 * sum(outer)
        cp = Mh / arm
        print(f" {name:24s} M {Mh:4.2f} N m  stop arm {arm*1000:2.0f} mm -> stop force {cp:5.0f} N, +centrifugal {Fc:4.0f} N = {math.hypot(cp, Fc):5.0f} N hover; x1.91 at Tmax ({math.hypot(cp*1.91, Fc*1.91):5.0f} N)")
print(" blade thickness in the study's stow stack: 3 x 5 mm = 15 mm (guessed); the study's 20 mm lug arm is larger than the whole stack")
print(f" PETG bearing: 4 mm pin x two 2 mm lugs = 16 mm2; 550 N -> {550/16:.0f} MPa (PETG yield ~45 MPa, creeps) -> metal fittings needed, +mass not in the 75 g blade")

print("\n== 8. standing-on-legs geometry for take-off spin-up (study rough.py: hip height 219 mm) ==")
print(f" equator at ~0.22 m above floor, pole at ~{0.219+0.148:.2f} m, rotor hub ~{0.219+0.148+0.05:.2f} m: a 1.0 m disc at 51 m/s tips sweeps at knee/shin height; 125 J total rotor energy")
vi = math.sqrt(W / (2 * RHO * A))
print(f" disc loading {W/A:.0f} N/m2, v_i {vi:.1f} m/s: descent faster than ~0.3-0.5 v_i = {0.3*vi:.1f}-{0.5*vi:.1f} m/s risks vortex-ring thrust loss (study has no descent case)")
Wd = W
print(f" thrust-vector tilt needed to hold station in a 5 m/s gust (flat plate drag Cd 0.47 on 0.0707 m2): D = {0.5*RHO*0.47*0.0707*25:.2f} N = {math.degrees(math.atan(0.5*RHO*0.47*0.0707*25/W)):.1f} deg tilt, moment about hub-to-CG 0.2 m: {0.5*RHO*0.47*0.0707*25*0.2:.2f} N m")
