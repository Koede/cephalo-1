"""Blade loads in hover at the design point (4.75 kg): root pull, lift moment at the exit hinge, the justification for a rigid (non-flapping) rotor
model, and what a free flap would change.  python3 blade_loads.py (about 20 s).  Writes blade_loads_out.txt."""
import sys, os, math, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import aero, rigid, params as PR
V = rigid.Vehicle()
out = []
def P(s=""): out.append(s); print(s)
G = 9.81
P(f"design point: m {V.m:.2f} kg, rpm A {V.OmA0*30/math.pi:.0f} B {V.OmB0*30/math.pi:.0f}, tip speed A {V.OmA0*V.P.A.R:.1f} B {V.OmB0*V.P.B.R:.1f} m/s, tip Mach {V.OmA0*V.P.A.R/340.3:.2f} [calc]")
for nm, rot, Om, segs in (("A", V.P.A, V.OmA0, PR.SEGS_A), ("B", V.P.B, V.OmB0, PR.SEGS_B)):
    hub = np.array([0, 0, rot.z_plane])
    pos, Rm = rot.blade_frames(0.0, hub=hub)
    vel, om = rot.rigid_velocity(pos, hub, Om)
    o = aero.segment_forces(rot, pos, Rm, vel, om, hub, w_ring=None if nm == "B" else aero.coax_wake(V.P.B, V.aero(np.zeros(3), np.zeros(3), np.zeros(3), V.OmA0, V.OmB0)["vB"], V.P.A, 0.7))
    # blade 0 only: segments 0..n_seg-1 are blade 0
    F = o["F"][:rot.n_seg]; r = rot.r_seg
    Lift = F[:, 2]
    r0 = rot.r0
    M_exit = float(np.sum(Lift * (r - r0)))
    segs_m = np.array(segs); rr = r
    cf = [Om ** 2 * float(np.sum(segs_m[j:] * rr[j:])) for j in range(rot.n_seg)]
    m_lift = [float(np.sum(Lift[j:] * (r[j:] - (r0 + rot.Lseg * j)))) for j in range(rot.n_seg)]
    I_fl = float(np.sum(segs_m * (r - r0) ** 2)); S_fl = float(np.sum(segs_m * (r - r0)))
    nu2 = 1 + r0 * S_fl / I_fl
    P(f"rotor {nm}: lift per blade {Lift.sum():.1f} N, lift moment about the exit hinge {M_exit:.2f} N m, root centrifugal pull {cf[0]:.0f} N [calc, repo mass list]")
    P(f"   lift moment at each blade joint (N m, root to tip): " + ", ".join(f"{x:.2f}" for x in m_lift) + "   (gravity at rest, repo: 0.255 at the first blade joint)")
    P(f"   flap inertia about the exit hinge {I_fl:.4f} kg m2; centrifugal flap stiffness {I_fl*Om**2:.0f} N m/rad; static cone angle if the exit hinge were free: {math.degrees(M_exit/(I_fl*Om**2*nu2/1.0)):.2f} deg (nu^2 = {nu2:.2f}, flap frequency ratio {math.sqrt(nu2):.2f})")
    P(f"   hinge-offset rotor transmits a share (nu^2-1)/nu^2 = {(nu2-1)/nu2:.2f} of the 1P blade moment to the hub if free to flap (analytic hinge-offset result) -> M_u and M_q would fall to about that fraction")
P("")
P("Justification for the rigid (non-flapping) rotor in rigid.py and for the model choice:")
P("  * The exit hinge is held at its level angle: the lift moment (1.6 to 1.8 N m per blade at 4.75 kg) needs a hard up-stop at that hinge, carried by the stop, not by the servo (the repo's swing hinge has no back stop; add one).")
P("  * With a stop the blade cannot flap up; the knuckles beyond it are held straight by 1.8 to 2.1 kN of pull; the clearance in each knuckle (0.3 mm on a 46 mm pinned width) allows up to about 0.4 degree each of play, which is below the 2 degree back-stop range and is not modelled.")
P("  * If the exit hinge were free instead (no stop), the blade would cone by the angle above and flap at 1P with the ratio above; that would lower the damping and speed derivatives to roughly the share above.  The rigid model is therefore the higher-authority-needed, higher-damping case; MuJoCo with the real joint stiffness should rerun it.")
open(os.path.join(HERE, "blade_loads_out.txt"), "w").write("\n".join(out) + "\n")
