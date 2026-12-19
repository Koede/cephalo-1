#!/usr/bin/env python3
"""Adversarial review of V4 refine (independent arithmetic). Inputs tagged [repo-V4] come from ../../calc/V4/refine_out.txt.
Run: python3 -I attack.py > attack_out.txt"""
import math
import numpy as np
G, RHO, RS, L0 = 9.81, 1.2, 0.150, 0.015
def P(*a): print(*a)

# ---------- geometry (same definition as refine.py rotor_geom, re-typed) [repo-V4 design]
def geom(polar, segs):
    r0 = RS*math.sin(math.radians(polar)) + L0; st=[]; r=r0
    for s,c,t in segs: st.append((r,r+s,c,t)); r+=s
    rr=np.arange(r0,r,0.001)
    cc=np.array([next(c for a,b,c,t in st if a<=x<=b+1e-9) for x in rr]); tt=np.array([next(t for a,b,c,t in st if a<=x<=b+1e-9) for x in rr])
    return dict(r0=r0,R=r,st=st,rr=rr,cc=cc,tt=tt,polar=polar)
A = geom(46, [(0.062,0.060,0.029)]+[(0.050,0.090,0.0165)]*3)
B = geom(75, [(0.062,0.060,0.029)]+[(0.040,0.090,0.0165)]*3)
P(f"A r0 {A['r0']*1e3:.0f} R {A['R']*1e3:.0f}; B r0 {B['r0']*1e3:.0f} R {B['R']*1e3:.0f} mm [calc, repo-V4 geometry]")

def gap(thA, thB, bA, bB):
    zA0=-RS*math.cos(math.radians(46)); zB0=-RS*math.cos(math.radians(75))
    r=np.arange(max(A['r0'],B['r0']),min(A['R'],B['R']),0.001)
    env=lambda g,th: 0.5*(np.interp(r,g['rr'],g['cc'])*math.sin(math.radians(th))+np.interp(r,g['rr'],g['tt'])*math.cos(math.radians(th)))
    zA=zA0+(r-(A['r0']-L0))*math.tan(math.radians(bA)); zB=zB0+(r-(B['r0']-L0))*math.tan(math.radians(bB))
    g_=(zB-env(B,thB))-(zA+env(A,thA)); i=int(np.argmin(g_)); return g_[i]*1e3, r[i]*1e3
P("\n== 1. A/B blade gap sensitivity (box envelope, refine.py method) [calc]")
P(f"check pick: pitch 23.5+4 / 23.4+4, cone +6/+8 -> gap {gap(27.5,27.4,6,8)[0]:.1f} mm (refine says 8.1)")
for dA,dB in [(0,-1),(0,-2),(0,-3),(0,-3.5),(1,0),(2,0),(2,-2),(-2,-2)]:
    g_,r_=gap(27.5,27.4,6+dA,8+dB); P(f"  cone error A {dA:+.1f} / B {dB:+.1f} deg -> gap {g_:+.1f} mm at r {r_:.0f}")
for dth in (8, 12, 16):
    P(f"  pitch hover + {dth} deg on both (climb + yaw collective), nominal cone -> gap {gap(23.5+dth,23.4+dth,6,8)[0]:+.1f} mm")
P(f"  max feather +30 deg on A only (spin-up/brown-out transient), B at hover+4 -> gap {gap(30,27.4,6,8)[0]:+.1f} mm")
P(f"  repo rev6 review: printed bore play 2-3 deg per hinge [repo stage7 review-mech-elec line 114/168]")

P("\n== 2. coning-induced gust/translation pitch moment (direction-independent: ADDS between counter-rotating rotors) [calc]")
# front blade of a coned rotor in edgewise flow V sees upflow V sin(beta) cos(psi): dL = 1/2 rho Omega r c a V sin(beta) cos(psi) dr
# hub pitch moment, Nb blades, average of cos^2 = 1/2:  M = Nb/2 * 1/2 rho Omega c a V sin(beta) * int r^2 dr
a_slope = 0.0384*180/math.pi   # /rad, refine.py lift slope [repo-V4]
tot=0
for nm,g,om,cb,beta in (("A",A,1716*2*math.pi/60,0.081,6),("B",B,1627*2*math.pi/60,0.080,8)):
    I2=(g['R']**3-g['r0']**3)/3
    M=3/2*0.5*RHO*om*cb*a_slope*3.0*math.sin(math.radians(beta))*I2
    tot+=M; P(f"  rotor {nm}: cone {beta} deg, Omega {om:.0f} rad/s, cbar {cb}, a {a_slope:.2f}/rad -> {M:.3f} N m at 3 m/s")
P(f"  sum {tot:.3f} N m at 3 m/s ({tot/3:.3f} N m per m/s); half lift slope (inflow feedback) {tot/2:.3f}")
auth=1.2*G*0.1*math.sin(math.radians(15))
P(f"  authority {auth:.3f}; left after 0.10 CG error {auth-0.10:.3f}; refine.py budget for gust+drag 0.041")
P(f"  speed at which coning moment alone uses the remaining authority: {3*(auth-0.10)/tot:.1f} m/s (half slope {3*(auth-0.10)/(tot/2):.1f} m/s)")

P("\n== 3. profile drag sensitivity: flat box blade at alpha about 13 deg [calc]")
cd_ref=0.1396; kap=1.15
cdfm=lambda fm: cd_ref*((1/fm-kap)/(1/0.40-kap))
cdA=cdfm(0.45)*(0.65+0.35*(0.64/0.538)**2); cdB=cdfm(0.40)*(0.65+0.35*(0.65/0.538)**2)
P0A,PiA=894*0.40,894*0.60; P0B,PiB=848*0.48,848*0.52     # [repo-V4]
P(f"  model Cd at hover: A {cdA:.3f}, B {cdB:.3f}")
alpha=-3.9+0.64/0.0384 - 3.9*0  # geometric alpha above zero-lift = Cl/a
al=0.64/0.0384-3.9
P(f"  alpha (geometric, from refine theta75 model) = Cl/a + alpha0 = {0.64/0.0384:.1f} - 3.9 = {al:.1f} deg; flat plate normal-force drag Cl*tan(alpha) = {0.64*math.tan(math.radians(al)):.3f}")
hold=63.7
for cd in (cdA, 0.18, 0.22, 0.28):
    P_=PiA+P0A*cd/cdA+PiB+P0B*cd/cdB if cd!=cdA else 1742
    bus=P_/0.83+30+hold
    P(f"  Cd {cd:.3f} both rotors -> shaft {P_:.0f} W, bus {bus:.0f} W, hover {3600/bus:.2f} min (fixed rpm, no re-trim)")

P("\n== 4. thrust margin: motor voltage and pack current [calc]")
KV,R_m,Kt=320,0.0475,9.549/320*0.96
n_h=1716*3.7; I_h=24.4
for V in (28.0, 26.4):
    lo,hi=n_h,KV*V
    for _ in range(60):
        n=(lo+hi)/2; f=n/KV+I_h*(n/n_h)**2*R_m*1.0-V*0.95
        lo,hi=(n,hi) if f<0 else (lo,n)
    tm=(n/n_h)**2*72.5/72.5
    P(f"  pack {V} V (x0.95 modulation): max motor rpm {n:.0f} vs hover {n_h:.0f} -> thrust ratio {tm:.2f}")
for k in (1.30, 1.50, 1.81):
    bus=(1742*k**1.5)/0.83+30+64
    P(f"  thrust x{k}: bus {bus:.0f} W = {bus/28:.0f} A at 28 V = {bus/28/2.7:.0f} C on 2.7 Ah")

P("\n== 5. regen spin-down [calc]")
KE=761+859; t=0.7
Pr=KE*0.5/t   # assume half the energy goes to regen (aero 5 vs regen 9 N m -> 9/14 share)
Pr=KE*9/14/t
P(f"  rotor KE {KE} J [repo-V4]; regen share 9/14 over 0.7 s -> {Pr:.0f} W into the pack = {Pr/30:.0f} A = {Pr/30/2.7:.0f} C charge (LiPo charge ratings are usually 1-5 C [guessed])")

P("\n== 6. root group CF and the shell/hub load path [calc]")
mroot=0.234+0.0195
for nm,pol,rpm,pull in (("A",46,1716,1743),("B",75,1627,1672)):
    om=rpm*2*math.pi/60; rh=RS*math.sin(math.radians(pol))
    Fr=mroot*rh*om**2; F=Fr+pull
    M_ring=0.189*F*rh    # Roark ring, 3 equal radial loads: M at load ~ (PR/2)(1/alpha - cot alpha), alpha = 60 deg
    Z=M_ring*1.3/15e6
    P(f"  {nm}: root group {mroot*1e3:.0f} g at r {rh*1e3:.0f} mm -> {Fr:.0f} N; total radial per root {F:.0f} N (x1.3 {F*1.3:.0f}); "
      f"if a rim ring takes it: M {M_ring:.0f} N m, PETG Z needed {Z*1e9:.0f} mm3 at 15 MPa [guessed allowable] = e.g. 12 x {math.sqrt(6*Z/0.012)*1e3:.0f} mm section")

P("\n== 7. knee GT2 belt [calc]")
for T_j in (1.41, 2.0*1.41):
    Ts=T_j/2/0.95; F=Ts/(15*0.002/math.pi/2)
    P(f"  joint {T_j:.2f} N m -> servo {Ts:.2f} N m on 15T GT2 (r 4.77 mm) -> belt pull {F:.0f} N, about 7 teeth in mesh")

P("\n== 8. printed hip gear 2.5:1 (Lewis, PETG) [calc, sizes guessed]")
for m_,z,b in ((1.0,16,8),(1.25,16,10),(1.5,16,12)):
    Ts=2.95/2.5/0.95; Ft=Ts/(m_*z/2e3); Y=0.296
    P(f"  module {m_}, pinion {z}T, face {b} mm, wheel PD {m_*z*2.5:.0f} mm: Ft {Ft:.0f} N, sigma {Ft/(b*m_*Y):.0f} MPa (x2 stumble {2*Ft/(b*m_*Y):.0f})")

P("\n== 9. fragment energy if a knuckle lets go at hover [calc]")
om=1716*2*math.pi/60
segs=[(0.1087,0.123+0.015+0.031),(0.0633,0.123+0.015+0.062+0.025),(0.0535,0.123+0.015+0.062+0.075),(0.0323,0.123+0.015+0.062+0.125)]
for i in range(1,4):
    m=sum(s[0] for s in segs[i:]); rc=sum(s[0]*s[1] for s in segs[i:])/m
    P(f"  outboard of knuckle {i}: {m*1e3:.0f} g at r {rc*1e3:.0f} mm, v {om*rc:.0f} m/s, KE {0.5*m*(om*rc)**2:.0f} J")

P("\n== 10. tripod margin by walking direction [calc]")
for rf in (230,220):
    P(f"  rf {rf}: inscribed r/2 {rf/2:.0f}; walk along an edge-parallel axis {rf/2-30*math.sin(math.radians(60))-1.5:.1f} mm; walk toward an edge {rf/2-30-1.5:.1f} mm")

P("\n== 11. seg 1 aspect and the C7 claim [calc]")
P("  seg 1 pitch 62 mm x width 60 mm (root chord) [repo-V4 mass budget line 251] -> longer than wide; refine.py C7 = 10 is hard-coded and its print uses the 90 mm chord")
P("  nearest row in refine's own grid with seg 1 wider than long (root chord 90): pA 46 pB 75 sA 50 c 90/90 D3 -> hover 1.40 min, TM 1.36, C1 0.00 [repo-V4 line 198]")
P(f"  C1 0.72 -> 0 costs {0.18*0.72:.2f} weighted points")
