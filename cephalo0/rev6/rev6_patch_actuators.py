"""Rev 6.1: patches the rev 6 text fields into actuators.json and arms_actuators.json after arms_deliver.py (whose text strings are the rev 5 ones).  The numbers come from arms_deliver.py (CAD);
only the descriptive fields below are replaced.  python3 arms_deliver.py && python3 rev6_patch_actuators.py"""
import json, os
HERE = os.path.dirname(os.path.abspath(__file__))
PATCH = {
 "arm0_W": {
  "rev6_changes": [
   "cord length change from stowed (hand, lever x delta, rev 6 deltas): propeller 25.9 mm, leg 36.4 mm [calc, cad_out.txt]; tendon check against the MuJoCo geometry within 0.07 mm [sim, tendon_check.json]"
  ]
 },
 "arm0_SL": {
  "rev6_changes": [
   "crank goals: propeller stop 72.776 deg (rev 5: 76.164), leg end -24.931 deg (rev 5: -24.836) [CAD, rev6_features.linkage_for]",
   "detent at the A exit hinge 0.30 N m over the first 3 deg: crank peak 0.66 N m in the propeller swing (rev 5 model without detent 0.37 N m), 13 % of stall [sim, S3 D2]",
   "S2 stand-up crank peak 3.62 N m with 0.3 mm coupler play, 3.82 N m with a rigid coupler (74 to 78 % of stall) [sim, phys6/out/s2_play_flip.log]"
  ],
  "rev5_role": "exit hinge (joint 2) for BOTH the 60 deg propeller swing and the 134 deg leg swing, crank-rocker toggle: crank radius 12.10 mm, coupler 50.7 mm, lever pin 13.3 mm from the hinge pin",
  "role": "exit hinge (joint 2) for BOTH the 63.2 deg propeller swing (canted axis, 16.0 deg of blade incidence) and the 134.5 deg leg swing, crank-rocker toggle: crank radius 12.10 mm, coupler 50.7 mm, lever pin 13.3 mm from the hinge pin",
  "crank_note": "A: the same crank swings the exit hinge to the propeller stop (63.2 deg, crank at 72.78 deg) and on to the leg end (134.5 deg, crank at -24.93 deg); the winch pays out in step (cord length change 17.1 mm at the propeller stop, 36.4 mm at the leg end [calc, lever 15.5 mm])",
  "travel": "150.8 to -24.8 deg crank (dead centre at both ends)"
 },
 "arm0_LK": {
  "rev6_changes": [
   "L2: rho 11.0, length 16, stroke 8, tip y 34.0; Ø4; retracted tail 0.49 mm inside the inner skin [CAD, rev6_lockpath.py]"
  ]
 },
 "arm1_W": {
  "rev6_changes": [
   "cord length change from stowed (hand, lever x delta, rev 6 deltas): propeller 23.2 mm, leg 10.6 mm [calc, cad_out.txt]; tendon check against the MuJoCo geometry within 0.07 mm [sim, tendon_check.json]"
  ]
 },
 "arm1_SL": {
  "rev6_changes": [
   "detent at the B body hinge 0.60 N m (hinge torque per crank torque is 7 at the ends: the crank sees under 0.1 N m at break-out) [calc, sim]",
   "S2 crank peak 3.62 to 3.82 N m [sim]"
  ]
 },
 "arm1_LK": {
  "rev6_changes": [
   "L1 stays retracted from 70 deg to 180 deg of cam angle (rev 5: back in the jaw at 170 deg): the canted L1 bolt would stop the body-hinge swing [sim, S2]",
   "L0, L0n stroke 9 mm, Ø5; L1 stroke 8 mm, length 15, rho 6.79, tip y 24.5, on the -y face; extended L1 tail ends 0.5 mm inside the arm face: the cam must pull L1 from its retracted position [CAD]"
  ],
  "rev5_role": "cam drives three bolts: L0 and L0n (body hinge, joint 0, two Ø4 bolts at +y and -y, extended in ball and propeller mode, retracted for the leg swing) and L1 (swing hinge, joint 1: stowed and propeller bore); positions: all out / L1 retracted / all retracted",
  "role": "cam drives three bolts: L0 and L0n (body hinge, joint 0, two Ø5 bolts at +y and -y, extended in ball and propeller mode, retracted for the leg swing) and L1 (swing hinge, joint 1, now on the -y side: stowed and propeller bore); positions: all out / L1 retracted (from 70 deg of cam) / all retracted (L1 stays retracted to 180 deg)"
 },
 "arm2_W": {
  "rev6_changes": [
   "cord length change from stowed (hand, lever x delta, rev 6 deltas): propeller 25.9 mm, leg 36.4 mm [calc, cad_out.txt]; tendon check against the MuJoCo geometry within 0.07 mm [sim, tendon_check.json]"
  ]
 },
 "arm2_SL": {
  "rev6_changes": [
   "crank goals: propeller stop 72.776 deg (rev 5: 76.164), leg end -24.931 deg (rev 5: -24.836) [CAD, rev6_features.linkage_for]",
   "detent at the A exit hinge 0.30 N m over the first 3 deg: crank peak 0.66 N m in the propeller swing (rev 5 model without detent 0.37 N m), 13 % of stall [sim, S3 D2]",
   "S2 stand-up crank peak 3.62 N m with 0.3 mm coupler play, 3.82 N m with a rigid coupler (74 to 78 % of stall) [sim, phys6/out/s2_play_flip.log]"
  ],
  "rev5_role": "exit hinge (joint 2) for BOTH the 60 deg propeller swing and the 134 deg leg swing, crank-rocker toggle: crank radius 12.10 mm, coupler 50.7 mm, lever pin 13.3 mm from the hinge pin",
  "role": "exit hinge (joint 2) for BOTH the 63.2 deg propeller swing (canted axis, 16.0 deg of blade incidence) and the 134.5 deg leg swing, crank-rocker toggle: crank radius 12.10 mm, coupler 50.7 mm, lever pin 13.3 mm from the hinge pin",
  "crank_note": "A: the same crank swings the exit hinge to the propeller stop (63.2 deg, crank at 72.78 deg) and on to the leg end (134.5 deg, crank at -24.93 deg); the winch pays out in step (cord length change 17.1 mm at the propeller stop, 36.4 mm at the leg end [calc, lever 15.5 mm])",
  "travel": "150.8 to -24.8 deg crank (dead centre at both ends)"
 },
 "arm2_LK": {
  "rev6_changes": [
   "L2: rho 11.0, length 16, stroke 8, tip y 34.0; Ø4; retracted tail 0.49 mm inside the inner skin [CAD, rev6_lockpath.py]"
  ]
 },
 "arm3_W": {
  "rev6_changes": [
   "cord length change from stowed (hand, lever x delta, rev 6 deltas): propeller 23.2 mm, leg 10.6 mm [calc, cad_out.txt]; tendon check against the MuJoCo geometry within 0.07 mm [sim, tendon_check.json]"
  ]
 },
 "arm3_SL": {
  "rev6_changes": [
   "detent at the B body hinge 0.60 N m (hinge torque per crank torque is 7 at the ends: the crank sees under 0.1 N m at break-out) [calc, sim]",
   "S2 crank peak 3.62 to 3.82 N m [sim]"
  ]
 },
 "arm3_LK": {
  "rev6_changes": [
   "L1 stays retracted from 70 deg to 180 deg of cam angle (rev 5: back in the jaw at 170 deg): the canted L1 bolt would stop the body-hinge swing [sim, S2]",
   "L0, L0n stroke 9 mm, Ø5; L1 stroke 8 mm, length 15, rho 6.79, tip y 24.5, on the -y face; extended L1 tail ends 0.5 mm inside the arm face: the cam must pull L1 from its retracted position [CAD]"
  ],
  "rev5_role": "cam drives three bolts: L0 and L0n (body hinge, joint 0, two Ø4 bolts at +y and -y, extended in ball and propeller mode, retracted for the leg swing) and L1 (swing hinge, joint 1: stowed and propeller bore); positions: all out / L1 retracted / all retracted",
  "role": "cam drives three bolts: L0 and L0n (body hinge, joint 0, two Ø5 bolts at +y and -y, extended in ball and propeller mode, retracted for the leg swing) and L1 (swing hinge, joint 1, now on the -y side: stowed and propeller bore); positions: all out / L1 retracted (from 70 deg of cam) / all retracted (L1 stays retracted to 180 deg)"
 }
}
for fn in ("actuators.json", "arms_actuators.json"):
    p = os.path.join(HERE, fn)
    if fn == "arms_actuators.json": d = json.load(open(os.path.join(HERE, "actuators.json")))
    else: d = json.load(open(p))
    for r in d["actuators"]:
        for f, v in PATCH.get(r["id"], {}).items(): r[f] = v
    json.dump(d, open(p, "w"), indent=1, default=float)
print("patched", sum(len(v) for v in PATCH.values()), "fields in", len(PATCH), "actuators")
