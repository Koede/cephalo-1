"""Rev 6, item 4: the real load path of the B body-hinge lock (bolts L0 and L0n) into the band wall, and the retracted-bolt tails.

  python3 rev6_lockpath.py     -> rev6_lockpath.json and the table on stdout (about 40 s: it measures the bolt tails on the CAD)

Part A  tails.  The retracted bolt tail must end inside the inner skin of the shell (r 148.8 mm [repo body2/cephalo0-body2.md]).  Rev 5: L2 +0.76 mm, L1 +1.25 mm past it.
        Rev 6 moves the bolt axis deeper (L2 rho 10.5 -> 11.0, L1 6.2 -> 6.8) and shortens the bolts (L2 18 -> 16, L1 18 -> 15 mm).  Measured on the solids below.
Part B  load path of L0 / L0n (Ø5 hardened steel bolt, steel insert in the root segment, bush nose of the body to y 38.5, Al doubler, CFRP straps to the hub).
        Loads: 877 N per bolt at hover (rev 5 MuJoCo, physics S3, 1878 rpm [repo]), 1047 / 807 N hand at 1805 rpm, 1369 / 1050 N at 2060 rpm [repo rev5]; the task's moment is 41 to 53 N m on two
        bolts at 24 mm [repo].  Every stress below is a hand calculation [calc]; no FEA, no bench test.
"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)

R_IN, R_OUT = 148.8, 150.0        # inner and outer skin radius of the shell [repo body2]
F_HOV_SIM = 877.0                 # N per bolt, hover 1878 rpm, MuJoCo with the 0.3 mm of play [repo physics/cephalo0-physics.md]
F_HOV_HAND = (1047.0, 807.0)      # N, hand, 1805 rpm [repo rev5]
F_MAX = (1369.0, 1050.0)          # N, 2060 rpm [repo rev5]
M_BAND = (41.0, 53.0)             # N m on the two bolts at 24 mm [repo task]
LEVER = 0.024                     # m


def tails():
    import rev6_features as F
    import rev6_joints as J0
    C = J0.C
    rows = []
    for g, nm in (("A", "L2"), ("B", "L1"), ("B", "L0")):
        r = F.bolt_solids(g, True)[nm]; e = F.bolt_solids(g, False)[nm]
        mr = max(float(np.linalg.norm(C.verts(s), axis=1).max()) for _, s in r)
        me = max(float(np.linalg.norm(C.verts(s), axis=1).max()) for _, s in e)
        rows.append(dict(g=g, bolt=nm, retracted_tail_r_mm=round(mr, 2), margin_to_inner_skin_mm=round(R_IN - mr, 2), extended_max_r_mm=round(me, 2),
                         rho_mm=[lt["rho"] for lt in F.LOCK[g] if lt["name"] == nm][0], length_mm=F.BOLT_LEN[nm], stroke_mm=F.BOLT_STROKE[nm],
                         extended_tail_y_mm=F.BOLT_TIP_Y[nm] + F.BOLT_LEN[nm], retracted_tip_y_mm=F.BOLT_TIP_Y[nm] + F.BOLT_STROKE[nm]))
    return rows


def loadpath():
    out = {}
    def say(s): print(s)
    say("B body-hinge lock load path (bolts L0 and L0n, one per side of the arm, lever 24 mm about the hinge pin)")
    # --- how the loads relate
    Fm = [M / (2 * LEVER) for M in M_BAND]
    say(f"  task moment {M_BAND[0]:.0f} to {M_BAND[1]:.0f} N m on two bolts at 24 mm -> {Fm[0]:.0f} to {Fm[1]:.0f} N per bolt [calc]; rev 5 MuJoCo hover {F_HOV_SIM:.0f} N per bolt = {2*F_HOV_SIM*LEVER:.1f} N m [sim]; hand {F_HOV_HAND[0]:.0f} / {F_HOV_HAND[1]:.0f} N at 1805 rpm, {F_MAX[0]:.0f} / {F_MAX[1]:.0f} N at 2060 rpm [repo]")
    cases = [("hover, MuJoCo (877 N)", F_HOV_SIM), ("task upper moment (53 N m)", Fm[1]), ("hand 1805 rpm, loaded bolt", F_HOV_HAND[0]), ("2060 rpm, loaded bolt", F_MAX[0])]
    out["cases"] = {n: f for n, f in cases}
    # --- materials [recall]
    sy_bolt = 1000.0      # 17-4 PH H1025, yield [recall ASTM A564: 1000 MPa min]
    sy_ins = 1000.0
    tau_allow = 0.6 * sy_bolt
    sb_petg = 45.0        # printed PETG bearing / compression allowable, MPa [assumed, layer-dependent; flagged]
    sb_al = 400.0         # 6061-T6 bearing yield [recall]
    t_w, t_d = 1.2, 2.3   # PETG shell wall, Al doubler [repo body2]
    # --- geometry
    d = 5.0; Zb = math.pi * d ** 3 / 32; Ab = math.pi * d ** 2 / 4
    y_lug0, y_lug1 = 32.0, 38.5      # steel insert in the root segment (rev6_features INS_Y0, INS_END)
    y_face = 38.5                    # bush nose of the body reaches in to here (INS_END)
    lug_mid = 0.5 * (y_lug0 + y_lug1)
    e = y_face - lug_mid
    rows = []
    for lbl, F in cases:
        M = F * e; sig = M / Zb; tau = F / Ab
        vm = math.sqrt(sig ** 2 + 3 * tau ** 2)       # worst fibre combination, conservative (bending and shear peak at different points)
        ins_len = y_lug1 - y_lug0
        br_ins = F / (5.0 * ins_len)                  # bolt on insert bore (steel on steel), projected area d x length
        br_petg = F / (8.0 * ins_len)                 # insert OD 8 on the printed lug
        br_bush_al = F / (8.0 * t_d)                  # bush OD 8 through the Al doubler
        br_bush_petg = F / (8.0 * t_w)                # ... and through the 1.2 mm PETG wall (must NOT carry it)
        rows.append(dict(case=lbl, F_N=round(F, 0), e_mm=e, bolt_bending_MPa=round(sig, 0), bolt_shear_MPa=round(tau, 0), bolt_vonmises_MPa=round(vm, 0), sf_bolt_yield=round(sy_bolt / vm, 2),
                         insert_bore_bearing_MPa=round(br_ins, 0), insert_on_PETG_MPa=round(br_petg, 1), sf_PETG=round(sb_petg / br_petg, 2),
                         bush_on_Al_doubler_MPa=round(br_bush_al, 0), sf_Al=round(sb_al / br_bush_al, 1), bush_on_PETG_alone_MPa=round(br_bush_petg, 0)))
    out["bolt"] = rows
    say(f"  bolt Ø5 17-4 PH H1025 [recall, yield {sy_bolt:.0f} MPa], insert y {y_lug0:.1f} to {y_lug1:.1f}, bush nose face at y {y_face:.1f}: bending lever e = {e:.2f} mm (load at the insert mid-length) [calc]")
    for r in rows:
        say(f"    {r['case']:30s} F {r['F_N']:5.0f} N  bending {r['bolt_bending_MPa']:4.0f} MPa  shear {r['bolt_shear_MPa']:3.0f}  von Mises {r['bolt_vonmises_MPa']:4.0f}  SF to yield {r['sf_bolt_yield']:.2f}")
    say("  the same bolt as drawn in rev 5 (Ø4, free length 4.3 mm): 937 MPa at 1369 N [repo body2 calc]; Ø4 with the bore from y 38.5: 545 MPa; Ø5 with the bore from y 38.5 (this rev): %.0f MPa at 1369 N [calc]" % rows[-1]["bolt_bending_MPa"])
    for r in rows:
        say(f"    {r['case']:30s} bolt on insert bore {r['insert_bore_bearing_MPa']:3.0f} MPa (steel on steel, OK)   insert OD 8 on printed lug {r['insert_on_PETG_MPa']:5.1f} MPa (SF {r['sf_PETG']:.2f} on 45 MPa [assumed])   bush on the Al doubler {r['bush_on_Al_doubler_MPa']:3.0f} MPa (SF {r['sf_Al']:.1f})   bush on 1.2 mm PETG alone {r['bush_on_PETG_alone_MPa']:.0f} MPa (cannot carry it)")
    # --- steel insert press fit retention and its flange: the insert transmits F to the lug by bearing; add a 1 mm flange on the lateral face? not drawn.  Pull-out is zero (the bolt load is radial to the insert).
    # --- band wall: forces and moment
    F = F_MAX[0]
    Fr = 0.9 * F            # radial share of the bolt force into the wall [repo body2 calc: 0.9]
    k_skin = 4 * 2100.0 * 1.2 ** 2 / (150.0 * math.sqrt(3 * (1 - 0.38 ** 2)))
    d_skin = Fr / k_skin
    out["skin_as_path"] = dict(k_N_per_mm=round(k_skin, 0), deflection_mm=round(d_skin, 1))
    say(f"  the skin as the path: spherical-shell point stiffness {k_skin:.0f} N/mm [calc, formula from recall, E_PETG 2100 MPa recall]: {Fr:.0f} N moves it {d_skin:.0f} mm.  It cannot be the path.")
    # doubler
    A_d = (124.0 + 148.4) / 2 * math.radians(18.0) * (148.4 - 124.0) * 0.7
    tau_bond = F / A_d
    n_scr = 4; F_scr = F / n_scr; A_s = 2.07      # M2 stress area mm2 [recall]
    tau_scr = F_scr / A_s
    say(f"  Al doubler 2.3 mm (r 124 to 148.4, +-9 deg about the bolt [repo body2]): bond shear {tau_bond:.2f} MPa at {F:.0f} N on {A_d:.0f} mm2 (adhesive lap shear 2 to 4 MPa [recall]: bond is secondary, not the path)")
    say(f"    4 x M2 A2-70 screws through doubler and wall: {F_scr:.0f} N each, shear {tau_scr:.0f} MPa (A2-70 shear ~0.6 x 450 = 270 MPa [recall]: SF {270/tau_scr:.1f}); the doubler takes the bush bearing, the screws only clamp it")
    out["doubler"] = dict(bond_MPa=round(tau_bond, 2), screw_shear_MPa=round(tau_scr, 0))
    # strap
    A_str = 6.0 * 3.0
    sig_str = Fr / A_str
    lap = 40.0; tau_lap = Fr / (6.0 * lap)
    say(f"  CFRP UD strap 6 x 3 mm from each doubler to the hub bar (4 straps): tension {sig_str:.0f} MPa at {F:.0f} N (UD CFRP tension > 1000 MPa [recall]: SF {1000/sig_str:.0f}); epoxy lap {lap:.0f} mm x 6 mm: shear {tau_lap:.1f} MPa (15 MPa [recall]: SF {15/tau_lap:.1f}); screwed end 2 x M2 bearing on 3 mm CFRP: {Fr/(2*2.0*3.0):.0f} MPa (300 MPa [recall])")
    out["strap"] = dict(tension_MPa=round(sig_str, 0), lap_shear_MPa=round(tau_lap, 1))
    # moment on the band wall
    M_wall = [2 * f * LEVER for f in (F_HOV_SIM, Fm[1], F_MAX[0])]
    say(f"  net force on the band wall: 2 x F = {2*F_HOV_SIM:.0f} N (hover), {2*F_MAX[0]:.0f} N (2060 rpm); moment about the hinge pin {M_wall[0]:.1f} to {M_wall[2]:.1f} N m (task 41 to 53 N m)")
    say("  what is drawn in the rev 6 CAD: Ø5 bolts L0 / L0n, steel inserts Ø8 x 6.5 (y 32 to 38.5) in the root segment with a Ø8.6 counterbore for the bush nose (y 38.5 to the face), body bore Ø8 + clearance from y 38.5.")
    say("  NOT drawn (body2 owns them, numbers above): the Al doubler 2.3 mm, the CFRP straps and the lock housing; no FEA of the wall, no wall test.")
    out["notes"] = "hand numbers; wall flexibility is in no simulation"
    return out


def main():
    print("A. Retracted bolt tails against the inner skin (r %.1f mm) [CAD, measured on the solids]" % R_IN)
    t = tails()
    for r in t:
        print(f"   {r['g']} {r['bolt']}: rho {r['rho_mm']:.1f} mm, length {r['length_mm']:.0f} mm, stroke {r['stroke_mm']:.0f} mm -> retracted tail r {r['retracted_tail_r_mm']:.2f} mm, margin {r['margin_to_inner_skin_mm']:+.2f} mm; extended tail at y {r['extended_tail_y_mm']:.1f}, retracted tip at y {r['retracted_tip_y_mm']:.1f}")
    print("   rev 5 values for comparison [repo body2]: L2 -0.76 mm, L1 -1.25 mm (they stood that far past the inner skin)")
    print("   L1 note: the extended tail now ends at y 39.5, 0.5 mm inside the lateral face of the arm.  The body drive must pull the bolt from its retracted position and push it back from the arm side (changes_for_others.md, body2).")
    print()
    print("B. Load path")
    lp = loadpath()
    json.dump(dict(tails=t, loadpath=lp), open(os.path.join(HERE, "rev6_lockpath.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
