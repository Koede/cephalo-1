"""Step 3 (MuJoCo, actuator commands only): how high does the rev 6.1 robot rise when the four crank servos stop at a FRACTION of today's leg swing?
Copies nothing: it imports the rev 6.1 stand-up (rev6/phys6/s2_standup.py) read only, changes the module's LEG targets in memory and runs the stand-up sequence (sync variant,
crank speed 40 deg/s, winches follow the firmware table, bolts as in S2) with the original plant (cephalo0_phys.xml, 0.02 mm coupler play, mu 0.6, 5.42 kg).
Nothing but servo goals goes in.  The knuckle stops, cord, crank-rockers, bolts and floor contact are the plant's own.
   REV6_DETENT=... python3 s3_swing_sweep.py 1.0,0.9,0.8        (each fraction about 1 min)
f = 1.0 reproduces the rev 6.1 stand-up (control).  The up-bend request is f of about 0.40 (A -54 deg) to 0.68 (B -106 deg) and below.
Results: results/s3_swing_sweep_<fractions>.json
"""
import sys, os, json, time
sys.dont_write_bytecode = True
PHYS = "/home/user/cephalo-1/cephalo0/rev6/phys6"
sys.path.insert(0, PHYS); os.chdir(os.path.dirname(os.path.abspath(__file__)) + "/sim")
os.environ.setdefault("REV6_DETENT", "A:2:0.30:0.3:3,B:0:0.60:0.3:3,B:1:0.30:0.3:3,A:3:0.05:0.3:3,B:2:0.05:0.3:3")
import s2_standup as S2
fr = [float(x) for x in (sys.argv[1] if len(sys.argv) > 1 else "1.0").split(",")]
LEG0 = dict(S2.LEG); out = {}
for f in fr:
    S2.LEG["A"] = LEG0["A"] * f; S2.LEG["B"] = LEG0["B"] * f
    t = time.time()
    R, A = S2.run_variant("sync", do_down=False, tag="_f%.2f" % f, save=None)
    ft = list(A["foot_F_end_N"].values())
    out[str(f)] = dict(target_A=S2.LEG["A"], target_B=S2.LEG["B"], belly_height_mm=A["belly_height_mm"], belly_max_mm=A["belly_height_max_mm"], tilt_peak_deg=A["tilt_peak_deg"],
                       feet_N=[round(v, 1) for v in ft], crank_peak_Nm={k: round(v, 2) for k, v in A["crank_torque_peak_Nm"].items()}, winch_peak_N={k: round(v, 1) for k, v in A["winch_force_peak_N"].items()},
                       coupler_peak_N={k: round(v) for k, v in A["coupler_peak_N"].items()}, first_contact=A["first_contact"], q_end_deg=A["q_end_deg"], sag_mm=A["unpowered_sag_mm"], wall_s=time.time() - t)
    print(f"f={f:.2f} A {S2.LEG['A']:.1f} B {S2.LEG['B']:.1f}: belly {A['belly_height_mm']:.1f} mm, feet {[round(v,1) for v in ft]} N, tilt {A['tilt_peak_deg']:.1f}, crank peak {max(A['crank_torque_peak_Nm'].values()):.2f} N m, q_end {A['q_end_deg']}, {time.time()-t:.0f} s", flush=True)
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "s3_swing_sweep_%s.json" % (sys.argv[1] if len(sys.argv) > 1 else "1.0").replace(",", "_")), "w"), indent=1, default=float)
