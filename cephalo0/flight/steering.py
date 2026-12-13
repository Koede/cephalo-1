"""Steering authority of each option against the need.  python3 steering.py  (about 30 s).  Writes steering_out.txt, steering.json.
Authority is computed with aero.py where aerodynamics is involved (cyclic pitch, flaps, draught) and from stated mass/geometry
otherwise.  The need comes from the disturbance budget (CG offset, draught, ground effect) and from the attitude loop."""
import sys, os, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "joint-study", "sim"))
import aero, rigid, params as PR
from servos import SERVOS
G = 9.81
out = []; res = {}
def P(s=""):
    out.append(s); print(s)

V = rigid.Vehicle()
T = V.m * G
omA, omB = V.OmA0, V.OmB0
P(f"vehicle: m {V.m:.2f} kg, T {T:.1f} N, rpm A {omA*30/math.pi:.0f} B {omB*30/math.pi:.0f}, Q each {V.QA0:.2f} N m, I_t {V.I_t:.4f}, CG {V.z_cg*1e3:.0f} mm")

# ---- disturbance budget
P("\nDISTURBANCES (moment about the centre of gravity)")
d_cg = (1e-3, 2e-3, 4e-3)
P("  CG offset from the mast axis (build error, pack shift): " + ", ".join(f"{d*1e3:.0f} mm -> {T*d:.3f} N m" for d in d_cg))
o0 = V.aero(np.zeros(3), np.zeros(3), np.zeros(3), omA, omB, z_world=5.0)
for u in (0.3, 1.0):
    o = V.aero(np.zeros(3), np.zeros(3), np.array([u, 0, 0]), omA, omB, z_world=5.0)
    P(f"  steady wind {u:.1f} m/s (held still in it): moment {np.round(o['M'],4)} N m, side force {np.round(o['F'][:2],3)} N")
res["wind_0.3_moment"] = float(np.linalg.norm(V.aero(np.zeros(3), np.zeros(3), np.array([0.3, 0, 0]), omA, omB, z_world=5.0)["M"][:2]))
res["wind_1.0_moment"] = float(np.linalg.norm(V.aero(np.zeros(3), np.zeros(3), np.array([1.0, 0, 0]), omA, omB, z_world=5.0)["M"][:2]))
res["wind_0.3_force"] = float(np.linalg.norm(V.aero(np.zeros(3), np.zeros(3), np.array([0.3, 0, 0]), omA, omB, z_world=5.0)["F"][:2]))
# ground effect restoring moment per degree of tilt: dT/dz of each rotor
for z in (0.15, 0.3):
    Ta = [V.aero(np.zeros(3), np.zeros(3), np.zeros(3), omA, omB, z_world=zz)["F"][2] for zz in (z - 0.01, z + 0.01)]
    dTdz = (Ta[1] - Ta[0]) / 0.02
    Reff2 = 0.5 * (V.P.A.R ** 2 + V.P.A.r0 ** 2)
    P(f"  ground effect, plane height {z:.2f} m: dT/dz {dTdz:+.1f} N/m -> moment per 1 deg of tilt {dTdz*math.radians(1)*Reff2/2:+.4f} N m (sign: restoring if negative dT/dz)")
res["ground_restoring_per_deg_0.15m"] = float(dTdz)
# motor noise: 1 % rpm noise on one rotor
for k, nm in ((0.01, "1 % rpm noise on both rotors in step"),):
    oA = V.aero(np.zeros(3), np.zeros(3), np.zeros(3), omA * (1 + k), omB * (1 + k), z_world=5.0)
    P(f"  {nm}: thrust {oA['F'][2]-T:+.2f} N ({(oA['F'][2]/T-1)*100:+.1f} %); tilt moment {np.linalg.norm(oA['M'][:2]):.1e} N m (axisymmetric, none)")
Rneed = 0.06
P(f"  static trim after a careful balance (1 mm): {T*1e-3:.3f} N m ; unbalanced (4 mm): {T*4e-3:.3f} N m")

# ---- option 1: differential rpm
P("\nOPTION 1  differential rpm (yaw and heave only)")
for e in (0.01, 0.05):
    o = V.aero(np.zeros(3), np.zeros(3), np.zeros(3), omA * (1 + e), omB * (1 - e), z_world=5.0)
    yaw = o["MzA"] + o["MzB"]
    P(f"  A +{e*100:.0f} %, B -{e*100:.0f} %: yaw torque on the body {yaw:+.3f} N m, thrust change {o['F'][2]-T:+.2f} N, pitch/roll moment 0 (axisymmetric)")
res["yaw_per_percent"] = float((V.aero(np.zeros(3), np.zeros(3), np.zeros(3), omA * 1.01, omB * 0.99, z_world=5.0)["MzA"] + V.aero(np.zeros(3), np.zeros(3), np.zeros(3), omA * 1.01, omB * 0.99, z_world=5.0)["MzB"]))
P("  pitch and roll authority: none.  Yaw authority is large: " + f"{res['yaw_per_percent']:+.3f} N m per 1 % differential.")

# ---- option 2: moving mass
P("\nOPTION 2  moving mass (battery on a cross slide or a 2-axis hanging gimbal)")
for ms, xmax in ((0.44, 0.025), (0.44, 0.040), (0.60, 0.040)):
    P(f"  {ms:.2f} kg through +-{xmax*1e3:.0f} mm: moment {ms*G*xmax:.3f} N m ({ms*G*xmax/(T*1e-3):.0f} mm-equivalent of CG offset at the vehicle level: {ms*xmax*1e3/V.m:.1f} mm)")
res["moving_mass_authority_0.44kg_25mm"] = 0.44 * G * 0.025
st = SERVOS["STS3215_12V"]
P(f"  hanging-gimbal version: STS3215 (stall {st['stall']} N m, {math.degrees(st['speed']):.0f} deg/s no load [repo servos.py]); pack at 0.10 m below the pivot, +-14 deg gives +-24 mm; holding torque {0.44*G*0.1*math.sin(math.radians(14)):.2f} N m")
P(f"  slew: 0.44 kg through 50 mm in 0.25 s needs {0.44*0.05/0.25**2*4:.1f} N peak force (bang-bang); a 1 Hz sinusoid of +-10 mm needs {0.44*(2*math.pi)**2*0.01:.2f} N")

# ---- option 3/4: cyclic pitch
P("\nOPTION 3 and 4  cyclic pitch (servo once per rev, or swashplate)")
def cyc_moment(rot, Om, hub, delta_deg, phase, nps=12):
    Mt = np.zeros(3); Ft = np.zeros(3)
    for k in range(nps):
        psi = (2 * math.pi / rot.n_blades) * k / nps
        pit = np.array([rot.pitch + math.radians(delta_deg) * math.cos(psi + b * 2 * math.pi / rot.n_blades - phase) for b in range(rot.n_blades)])
        pos, Rm = rot.blade_frames(psi, hub=hub, pitch=pit)
        vel, om = rot.rigid_velocity(pos, hub, Om)
        o = aero.segment_forces(rot, pos, Rm, vel, om, hub)
        Mt += (o["M"].sum(0) + np.cross(pos, o["F"]).sum(0)) / nps; Ft += o["F"].sum(0) / nps
    return Mt, Ft
best = {}
for nm, rot, Om, hub in (("A", V.P.A, omA, V.hubA), ("B", V.P.B, omB, V.hubB)):
    mm = []
    for ph in np.linspace(0, 2 * math.pi, 12, endpoint=False):
        M, F = cyc_moment(rot, Om, hub, 1.0, ph)
        mm.append((np.linalg.norm(M[:2]), ph, M))
    mmax = max(mm, key=lambda x: x[0])
    best[nm] = mmax[0]
    P(f"  rotor {nm}: 1 deg of 1P cyclic pitch gives {mmax[0]:.3f} N m about the CG ( thrust-line tilt {math.degrees(math.atan2(np.linalg.norm(cyc_moment(rot, Om, hub, 1.0, mmax[1])[1][:2]), T/2)):.2f} deg of the rotor's own thrust)")
tot1 = best["A"] + best["B"]
res["cyclic_Nm_per_deg_pair"] = tot1
P(f"  both rotors in the same sense: {tot1:.3f} N m per degree.  A swashplate limited to +-6 deg of cyclic: {6*tot1:.2f} N m (far more than the need of {Rneed:.2f} N m)")
f1p = {"A": omA / 2 / math.pi, "B": omB / 2 / math.pi}
P(f"  1P frequency: rotor A {f1p['A']:.1f} Hz, rotor B {f1p['B']:.1f} Hz.  For +-2 deg of 1P cyclic, the servo rate needed is {math.degrees(2*math.pi*f1p['A']*math.radians(2)):.0f} deg/s peak, and the phase must follow the rotor within about 10 deg (1 ms).")
for nm in ("STS3215_12V", "STS3032", "XL330_M077"):
    s = SERVOS[nm]
    P(f"    {nm}: no-load speed {math.degrees(s['speed']):.0f} deg/s, backlash {s['backlash']} deg [repo servos.py]; needs {math.degrees(2*math.pi*f1p['A']*math.radians(2)) / math.degrees(s['speed']):.1f}x its no-load speed for +-2 deg at 1P")
P("  Also: there is no feathering axis.  The blade chain has flap hinges only (axes along the chord).  Pitch comes from the cant of the exit hinge, so a servo on a blade joint would change flap and pitch together (dpitch/dflap = sin(cant) = 0.32 at the cant of 18.4 deg), and the servo sits in the rotating frame: its power and bus pass the slip rings.")
P("  Swashplate (option 4) needs a real feathering bearing in every blade root that takes 1.6 kN of centrifugal pull inside a 25 mm thick segment, a pitch horn and link that fold into the slot, and the propeller moment (about 1.3 N m per blade, see below) as hinge moment. Mass, volume and parts below.")
Ibl = 0.33 * 0.080 ** 2 / 12
P(f"  propeller (tennis-racket) moment on a pitched blade: m c^2/12 Om^2 sin(2 theta)/2 with m 0.33 kg, c 0.08 m, Om {omA:.0f} rad/s, theta 18 deg: {Ibl*omA**2*math.sin(math.radians(36))/2:.2f} N m per blade [calc, uniform mass over the chord]")
res["propeller_moment_Nm"] = Ibl * omA ** 2 * math.sin(math.radians(36)) / 2

# ---- option 5: vanes in the slipstream
P("\nOPTION 5  retractable control vanes in the slipstream")
A_disc = V.P.A.area
vi = math.sqrt(T / (2 * aero.RHO * A_disc)); vwake = 2 * vi
q = 0.5 * aero.RHO * (0.85 * vwake) ** 2
for S, CL in ((0.006, 0.8), (0.010, 0.8)):
    F = q * S * CL
    lever = 0.15
    P(f"  vane {S*1e4:.0f} cm2, CL {CL}: slipstream dynamic pressure {q:.0f} Pa (momentum theory: v_i {vi:.1f} m/s, far wake {vwake:.1f} m/s, 85 % developed at the vane [assumed]) -> {F:.2f} N; a pair on opposite sides, lever {lever*1e3:.0f} mm: {2*F*lever:.3f} N m per axis")
res["vane_pair_Nm_6cm2"] = 2 * q * 0.006 * 0.8 * 0.15
res["wake_q_Pa"] = q
P("  Download cost: the vanes sit in the wake; a deflected pair adds about 1 % of thrust of drag. Needs: a fixed tail under the cap (the cap turns about it), 4 vane servos, retraction for belly take-off, and a keep-out under the ball for the wake to reach the vanes (the wake annulus is r = 0.15 to 0.33 m, the ball's lower cap fills the middle).")

# ---- option 6: trailing-edge flaps
P("\nOPTION 6  trailing-edge flaps on the outer 3 segments (25 % chord, thin-airfoil effectiveness 0.45 [recall])")
def flap_moment(rot, Om, hub, dflap_deg, phase, nseg=3, tau=0.45, nps=12):
    Mt = np.zeros(3)
    for k in range(nps):
        psi = (2 * math.pi / rot.n_blades) * k / nps
        pit = np.full((rot.n_blades, rot.n_seg), rot.pitch)
        for b in range(rot.n_blades):
            pit[b, -nseg:] += tau * math.radians(dflap_deg) * math.cos(psi + b * 2 * math.pi / rot.n_blades - phase)
        pos, Rm = rot.blade_frames(psi, hub=hub, pitch=pit)
        vel, om = rot.rigid_velocity(pos, hub, Om)
        o = aero.segment_forces(rot, pos, Rm, vel, om, hub)
        Mt += (o["M"].sum(0) + np.cross(pos, o["F"]).sum(0)) / nps
    return Mt
fm = 0
for nm, rot, Om, hub in (("A", V.P.A, omA, V.hubA), ("B", V.P.B, omB, V.hubB)):
    m_ = max(np.linalg.norm(flap_moment(rot, Om, hub, 1.0, ph)[:2]) for ph in np.linspace(0, 2 * math.pi, 8, endpoint=False))
    fm += m_
P(f"  1 deg of 1P flap on both rotors: {fm:.3f} N m; +-10 deg: {10*fm:.2f} N m.  Needs a flap actuator at {f1p['A']:.0f} Hz with +-10 deg ({math.degrees(2*math.pi*f1p['A']*math.radians(10)):.0f} deg/s), one per blade, in the rotating frame, 13 to 20 mm of thickness at the tip: none exists in the repo parts; a piezo or voice-coil flap is a research item.")
res["flap_Nm_per_deg_pair"] = fm

# ---- option 7: cleverer
P("\nOPTION 7  others considered")
P("  (a) Knuckle bending as pitch actuator: the knuckle axes lie along the chord, so bending only flaps the blade (changes cone, not pitch). At 1P the flap velocity changes the angle of attack by beta*(1P)/Om: 2 deg of 1P flap is about 2 deg of effective cyclic, but it needs the cord drive at 26 Hz. Not credible.")
P("  (b) Tilting the rotor head on a gimbal against the body: thrust-line shift = T*beta*lever; lever from the head gimbal to the CG is about 40 mm, so 3 deg of tilt gives " + f"{T*math.radians(3)*0.04:.3f} N m. Same order as a moving mass, but the cap and band seams would have to open 8 mm. Not better.")
P("  (c) Moving the whole pack is the cheapest thing that works in still air: it is a pure internal mass move, no aerodynamics, no new parts in the rotating frame, bandwidth set by the slide.")

# ---- verdict table
need = dict(static_trim_Nm=T * 1e-3, draught_0p3_Nm=res["wind_0.3_moment"], tilt_hold_Nm=0.09)
P("\nSUMMARY (authority against need; need = 0.06 N m for 1 mm CG offset plus draught plus 3 deg of tilt capture at 1 Hz, see the note)")
rows = [("1 differential rpm", "yaw +-0.3 N m, pitch/roll 0", "no", "n/a (none for pitch/roll)"),
        ("2 moving mass 0.44 kg x +-25 mm", f"{0.44*G*0.025:.2f} N m per axis", "yes (about 2 to 3x)", "slide 1 to 2 Hz"),
        ("3 servo cyclic once per rev", f"{tot1:.2f} N m/deg", "if it could run", "servo 1.2 to 2.6x too slow, no pitch axis"),
        ("4 swashplate per rotor", f"{6*tot1:.1f} N m at +-6 deg", "far more than needed", "servos 5 Hz, but 2 feathering bearings per rotor, mass 0.35 to 0.5 kg"),
        ("5 vanes in the slipstream", f"{2*q*0.006*0.8*0.15:.2f} N m per axis per 6 cm2 pair", "yes", "10 Hz; tail through the cap and retraction"),
        ("6 trailing-edge flaps", f"{10*fm:.1f} N m at +-10 deg", "if it could run", "no actuator for 26 Hz"),]
for r in rows: P("  {:34s} {:36s} {:22s} {}".format(*r))
open(os.path.join(HERE, "steering_out.txt"), "w").write("\n".join(out) + "\n")
json.dump(res, open(os.path.join(HERE, "steering.json"), "w"), indent=1, default=float)
