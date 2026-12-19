"""Swappable module interface: hand calcs (WIDEN stage). Units mm, N, N*mm, MPa.
All inputs tagged (guess) or (looked up) in iface.md."""
import math
SF = 3.0                       # safety factor on printed parts (guess)
T  = 0.3e3                     # bit reaction twist about x, N*mm (attach.md max, 0.3 N*m)
Fpush, Fpull = 30.0, 15.0      # axial push / stuck-bit pull, N (brief / guess)
Fside, lside = 10.0, 40.0      # side knock at 40 mm lever (guess)
Td, Pd, Md = SF*T, SF*Fpull, SF*Fside*lside
print(f"design: twist {Td/1e3:.2f} N.m  pull {Pd:.0f} N  bend {Md/1e3:.2f} N.m  push {SF*Fpush:.0f} N")

# A dovetail 25 long, 16 wide, 2 mm flank
w_eff, L, h = 14.0, 25.0, 2.0
F = Td/w_eff; A = L*h/math.sin(math.radians(60))
print(f"A dovetail flank force {F:.0f} N, bearing {F/A:.2f} MPa")
# printed cantilever snap: L 8, t 1.2, b 5, y 0.8, E 2000 (PETG guess)
Ls,t,b,y,E = 8.0,1.2,5.0,0.8,2000.0
I=b*t**3/12; P=3*E*I*y/Ls**3; eps=1.5*t*y/Ls**2
mu=0.3; W45=P*(mu+1)/(1-mu*1)
print(f"A snap deflect force {P:.1f} N, strain {eps*100:.1f}%, pull-off if 45deg face {W45:.1f} N (so use 90deg catch)")
# 90deg catch: catch tooth 0.8 deep x 5 wide sheared over 1.5 mm length
print(f"A 90deg catch shear stress at design pull {Pd/(5*1.5):.1f} MPa")

# B bayonet, axis z, 3 lugs r=8, lug 4 wide x 2 thick, 1.5 overhang
r=8.0; Flug=Td/(2*r); M=Flug*0.75; Z=4*2**2/6
print(f"B lug lift {Flug:.0f} N, root bend {M/Z:.1f} MPa; pull/lug {Pd/3:.0f} N")
Tdet = Md   # side knock about z tries to unlock
print(f"B friction detent would need {Tdet/r:.0f} N at r=8 -> use positive latch pin")

# C magnets: 2x 6.35x3.18 N52 disc, 12.7 N each on steel (looked up 2.85 lb); 50-70% through 0.4 mm skin (guess)
Fm=2*2.85*4.448; Fm_lo,Fm_hi=0.5*Fm,0.7*Fm; s=12.0
print(f"C magnets contact {Fm:.0f} N, real {Fm_lo:.0f}-{Fm_hi:.0f} N vs design pull {Pd:.0f} N")
print(f"C peel moment capacity {Fm_lo*s/2/1e3:.2f}-{Fm_hi*s/2/1e3:.2f} N.m vs design bend {Md/1e3:.2f} N.m")
print(f"C pin side load, 2 pins 12 apart: {Td/s:.0f} N; 3 mm steel pin shear {Td/s/(math.pi*1.5**2):.0f} MPa")

# Electrical: motor stall 1.6 A (Pololu HP 6V), contact R 20 mOhm (Mill-Max looked up)
I=1.6; R=0.020*2
print(f"pogo drop at stall {I*R*1e3:.0f} mV, heat {I*I*R*1e3:.0f} mW (V+ and GND pins)")
# DRV8830 current limit: 200 mV / Rsense
Rs=0.2; print(f"DRV8830 limit {0.2/Rs:.2f} A with {Rs} ohm")
# torque at 1 A for Pololu 150:1 HP 6V: 2.4 kg.cm stall at 1.6 A, no-load ~0.1 A (guess)
Tst=2.4*0.0980665; print(f"150:1 torque at 1.0 A limit ~ {Tst*(1.0-0.1)/(1.6-0.1):.2f} N.m")
# battery tester pulse load
V,Rl=1.5,3.0; print(f"tester pulse {V/Rl:.2f} A, {V*V/Rl:.2f} W for 0.1 s = {V*V/Rl*0.1:.3f} J")
