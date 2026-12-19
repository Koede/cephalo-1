import math, numpy as np
R=0.150
print("== A. straight 0.17 m segment vs R=150 dome ==")
L=0.17
sag=R-math.sqrt(R*R-(L/2)**2)
print(f" chord inscribed: mid sits {sag*1000:.1f} mm BELOW the dome surface; if laid tangent at mid, ends stand {1000*(math.sqrt(R*R+(L/2)**2)-R):.1f} mm proud")
print(f" 3-layer stack 15 mm + sag => pocket depth at mid {1000*sag+15:.1f} mm below surface (study says 'about 15 mm deep')")
phi=2*math.asin(L/(2*R)); print(f" chord from pole reaches polar angle {math.degrees(phi):.0f} deg, r={R*math.sin(phi)*1000:.0f} mm, z={R*math.cos(phi)*1000:.0f} mm; seg inclined {math.degrees(phi/2):.0f} deg below rotor plane")
print(f" slot-gap drop for 60 mm wide open slot crossing: w^2/8R = {0.06**2/(8*R)*1000:.2f} mm (limit 0.15 mm)")
# lid curvature mismatch across blade width
print(f" cross-width sag over 60 mm chord: {1000*(R-math.sqrt(R*R-0.03**2)):.2f} mm")
print("== B. upper rotor hub above pole ==")
for S in (0.05,0.08,0.10):
    zh=R+S
    # end point on sphere at 170 mm from hub
    z=(zh**2 - R**2 - L**2 + R**2)/ (2*zh) if False else None
    # solve r^2+z^2=R^2, r^2+(z-zh)^2=L^2 -> z=(R^2 - L^2 + zh^2)/(2 zh)
    z=(R*R-L*L+zh*zh)/(2*zh); r=math.sqrt(max(R*R-z*z,0))
    # max standoff of seg1 above sphere along its length
    ts=np.linspace(0,1,200); P=np.array([(0,zh)])+ts[:,None]*(np.array([r,z])-np.array([0,zh]))
    stand=np.max(np.hypot(P[:,0],P[:,1])-R)
    print(f" coax spacing S={S*1000:.0f} mm: upper seg1 end on sphere at r={r*1000:.0f}, z={z*1000:.0f}; stays up to {stand*1000:.0f} mm PROUD of dome -> not flush, not a sphere")
print("== C. pole crowding of 4 stowed 60 mm strips ==")
print(f" adjacent strips (90 deg) overlap for r < {0.06/math.sqrt(2)*1000:.0f} mm; with 3-layer stack and hinge barrels, root zone needs hub radius ~>= 45 mm; blade root cutout reduces swept area: A_eff = {math.pi*(0.5**2-0.045**2):.3f} vs {math.pi*.25:.3f} m2 ({100*(1-(0.25-0.045**2)/0.25):.1f} %)")
print("== D. flap freq of 0.5 m thin blade ==")
Om=2*math.pi*979/60
for EI in (38.0,19.0,10.0):
    m=0.15; Lb=0.5
    f_nr=3.516/(2*math.pi)*math.sqrt(EI/(m*Lb**4))
    f_rot=math.sqrt(f_nr**2+ (1.2*Om/(2*math.pi))**2)  # Southwell approx
    print(f" EI {EI} Nm2: non-rot f1 {f_nr:.1f} Hz, rotating {f_rot:.1f} Hz = {f_rot/(Om/2/math.pi):.2f}/rev  (2/rev excitation from 2-blade rotor)")
print(" tip static deflection at hover lift (uniform 25 N/m): ", [round(25*0.5**4/(8*EI)*1000,1) for EI in (38,19,10)], "mm")
print("== E. coning / hinge-unlocked equilibrium ==")
m=0.075; rc=0.25; w=Om
Mc=12.6*0.333
print(f" unlocked root flap: beta = {Mc:.2f}/({m}*{w:.1f}^2*{rc}^2) = {math.degrees(Mc/(m*w*w*rc*rc)):.1f} deg; hub moment from tilt only: T*h*sin(tilt)= {48*0.17*math.sin(math.radians(1)):.2f} Nm per deg vs 0.88 claimed")
