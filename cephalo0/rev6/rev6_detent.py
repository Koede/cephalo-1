"""Rev 6, item 3: stow detent and body-hinge hold.  Sizing of the passive seats and the simulation numbers that chose them.

  python3 rev6_detent.py     -> rev6_detent.json and a table on stdout (reads phys6/out/S1_stow_*.json; about 1 s)

What the detent is.  A spring-loaded ball plunger in the lug cheek (axis parallel to the pin) bears on a conical dimple in the facing barrel face: a passive torque about the pin that holds the
joint at its stowed angle with no servo power.  In MuJoCo (phys6/plant.py, DETENTS) it is a joint torque profile T(q): linear up to the hold torque Th at the seat half width qs (0.3 deg), then falling
to zero at the release angle qe (3 deg); zero beyond.  The real conical dimple gives a CONSTANT torque on the ramp (qs to qe), which holds at least as well and costs the servo no more than Th over 3 deg.

Candidate sets (hold torque in N m): joint list -> S1 result (15 checks; 'fails' lists the failing ones).  The first column is the rev 6 model without a detent.
"""
import json, math, os
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "phys6", "out")

SETS = {
    "none": dict(A2=0.0, B0=0.0, B1=0.0, knuckle=0.0, file="S1_stow_base.json"),
    "dD exits only": dict(A2=0.30, B0=0.60, B1=0.30, knuckle=0.0, file="S1_stow_dD.json"),
    "dC half": dict(A2=0.15, B0=0.30, B1=0.15, knuckle=0.02, file="S1_stow_dC.json"),
    "dA CHOSEN": dict(A2=0.30, B0=0.60, B1=0.30, knuckle=0.05, file="S1_stow_dA.json"),
    "dB strong": dict(A2=0.80, B0=1.50, B1=0.80, knuckle=0.10, file="S1_stow_dB.json"),
}
MU = 0.15              # ball on hardened steel pad, greased [recall 0.1 to 0.2]
RAMP_DEG = 45.0        # flank angle of the conical dimple from the pad face [chosen]
QE = 3.0               # release angle, deg


def s1(file):
    p = os.path.join(OUT, file)
    if not os.path.exists(p): return None
    d = json.load(open(p))
    ck = d["checks"]
    fails = [c["label"].split(" ")[0] + " " + " ".join(c["label"].split(" ")[1:4]) for c in ck if not c["ok"]]
    return dict(n=len(ck), passed=sum(1 for c in ck if c["ok"]), fails=fails, details=[(c["label"][:60], c["detail"][:110]) for c in ck if not c["ok"]])


def plunger(Th, r_mm, n):
    """spring force of each plunger so that the breakout torque is Th: tangential force per plunger Ft = Th / (n r); on a ramp of flank angle a with friction mu the plunger must push with
    Fs = Ft (1 - mu tan a) / (tan a + mu)"""
    Ft = Th / (n * r_mm * 1e-3)
    ta = math.tan(math.radians(RAMP_DEG))
    Fs = Ft * (1 - MU * ta) / (ta + MU)
    depth = r_mm * math.radians(QE) * ta                    # dimple depth to the release angle
    rest = Fs * (ta - MU) / (1 + MU * ta) * r_mm * 1e-3 * n  # restoring torque on the ramp, with friction against the return
    return dict(Th_Nm=Th, r_mm=r_mm, n=n, F_tangential_N=round(Ft, 1), F_spring_N=round(Fs, 1), dimple_depth_mm=round(depth, 2), restoring_torque_Nm=round(rest, 3))


def main():
    res = {"sets": {}}
    print("1. S1 (unlock and stow, 15 checks) with the detent sets, rev 6 geometry [sim, phys6/s1_stow.py]")
    for nm, s in SETS.items():
        r = s1(s["file"])
        if r is None: print(f"   {nm}: not run"); continue
        res["sets"][nm] = dict(torques={k: v for k, v in s.items() if k != "file"}, **r)
        print(f"   {nm:16s} A exit {s['A2']:.2f}  B body hinge {s['B0']:.2f}  B swing {s['B1']:.2f}  knuckles {s['knuckle']:.2f} N m: {r['passed']} of {r['n']} pass" + ("" if not r["fails"] else "   FAIL: " + "; ".join(f"{a} [{b}]" for a, b in r["details"])))
    print()
    print("2. Hardware for the chosen set (ball plunger Ø3 ball, M5 body; conical dimple in a hardened pad; flank 45 deg, mu 0.15 [assumed]; release at 3 deg) [calc]")
    hw = {
        "A exit hinge (canted pin, j2)": plunger(0.30, 11.0, 2),
        "B body hinge (j0)": plunger(0.60, 20.0, 2),
        "B swing hinge (canted pin, j1)": plunger(0.30, 8.0, 2),
        "knuckle seat (A j3, B j2): one Ø2 plunger": plunger(0.05, 7.0, 1),
    }
    res["hardware"] = hw
    for k, v in hw.items():
        print(f"   {k:44s} Th {v['Th_Nm']:.2f} N m at r {v['r_mm']:.0f} mm, {v['n']} plunger(s): tangential {v['F_tangential_N']:.1f} N each, spring {v['F_spring_N']:.1f} N each, dimple depth {v['dimple_depth_mm']:.2f} mm, restoring torque on the ramp {v['restoring_torque_Nm']:.3f} N m")
    print("   standard spring plungers: Ø3 ball (M5) 10 to 20 N end force, Ø2 ball (M3) 3 to 6 N [recall].  The knuckle seat at 5 N is at the top of what a Ø2 plunger gives: proposed alternative is a 0.5 mm printed ramp with the tail torsion spring (rev 5) taking the load.")
    print()
    print("3. What the detent costs the servos (rev 6 sims with the chosen set) [sim]")
    s3a = json.load(open(os.path.join(OUT, "S3_deploy.json")))["A_swing"]["0"]["crank_torque_peak_Nm"] if os.path.exists(os.path.join(OUT, "S3_deploy.json")) else None
    p = os.path.join(OUT, "S3_deploy_dA.json")
    s3b = json.load(open(p))["A_swing"]["0"]["crank_torque_peak_Nm"] if os.path.exists(p) else None
    if s3a and s3b:
        res["crank_torque_A_swing"] = dict(without=s3a, with_detent=s3b)
        print(f"   A exit swing, crank torque peak: {s3a:.2f} N m without, {s3b:.2f} N m with the 0.30 N m detent (stall 4.90 N m: {100*s3b/4.9:.0f} %): the crank takes the detent 1 : 1 at the start of the swing")
    print("   release energy: Th x qe = 0.30 N m x 0.052 rad = %.3f J per A exit hinge; 0.60 x 0.052 = %.3f J per B body hinge [calc]" % (0.30 * math.radians(QE), 0.60 * math.radians(QE)))
    json.dump(res, open(os.path.join(HERE, "rev6_detent.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
