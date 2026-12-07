"""Rev 6.1, item 3: pose_table.json.  For every arm (0 and 2 are group A on the cap, 1 and 3 are group B on the band) and every pose (stowed, propeller, leg_end, stance):
  cad_stop_deg      the CAD stop or design angle of each joint of the pose [CAD, rev6_config.json, arms_common.deltas_mine]
  mj_limit_deg      where the MuJoCo joint-range limit sits (the physical stop of the plant) [sim, phys6/arm_gen.py]
  loaded_deg        the angle the plant reaches with the load on, read from the S1, S2, S3 and S6 runs of rev 6.1 (REV6_TAG=_p) [sim]
  loaded_minus_cad  the difference, with the reason (reasons below)
  lock_window_deg   the lock-sense window for the pose: [loaded - w, loaded + w] [assumed rule below]
  servo_goal        crank and winch goal in counts (4096 counts per turn [recall], relative to the stowed home), from the CAD linkage and cord paths [calc]
Stop compliance (stated, as the task asks): every stop is a MuJoCo joint-range limit with solref (0.002 s, damping ratio 1) and solimp (0.99, 0.995, width 0.0005 rad).  The stiffness
is read from the S3 payout run as limit force / penetration (stop_compliance in the file).  The plant limit sits 0.1 deg beyond the CAD stop for the swing hinges (arm_gen: swing - 0.1)
and 0.5 deg beyond the CAD value of the knuckle curl (arm_gen: kmin = -(seg_deg + stop_deg)).  A real stop is stiffer than a penetration of 0.01 deg per 0.5 N m; the loaded angle of the plant
is therefore an upper bound of what the hardware shows at a stop, except where a toggle (crank dead centre) and not a stop holds the pose; there the difference is the lost motion and the
elasticity of the coupler chain, read from the S2 sweep.
Lock-sense window rule [assumed, labelled]: half width w = round up to 0.5 deg of (|loaded - CAD| + 3 counts of the output encoder + 0.5 deg for the sensor and mounting tolerance), at least 1.0 deg.
python3 rev6_pose_table.py   (3 s; needs phys6/out/S1_stow_p.json, S2_play_p.json, S3_deploy_p.json, S6_return_p.json from the rev 6.1 runs, see README)
"""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); PHYS = os.path.join(HERE, "phys6"); OUT = os.path.join(PHYS, "out")
sys.path.insert(0, HERE); sys.path.insert(0, PHYS)
import rev6_features as RF
import arms_common as AC
import fwtables as FW

TAG = os.environ.get("REV6_TAG", "_p")
COUNTS = 4096; DEG_PER_COUNT = 360.0 / COUNTS; SPOOL_R = FW.SPOOL_MM; MM_PER_COUNT = 2 * math.pi * SPOOL_R / COUNTS
GROUP = {0: "A", 1: "B", 2: "A", 3: "B"}
DESIGN_PLAY = "0.02"            # the cone seat with Belleville stack, worst case [calc]


def load(name):
    p = os.path.join(OUT, name + TAG + ".json")
    return json.load(open(p)) if os.path.exists(p) else None


S1 = load("S1_stow"); S2 = load("S2_play"); S3 = load("S3_deploy"); S6 = load("S6_return")
conf = json.load(open(os.path.join(HERE, "rev6_config.json")))


def window(loaded, cad):
    w = abs(loaded - cad) + 3 * DEG_PER_COUNT + 0.5
    return max(1.0, math.ceil(w * 2) / 2.0)


def joints_of(g):
    n = AC.arm_params(g)["n_seg"]; fm = 2 if g == "A" else 0
    return list(range(fm, n))


def cad_angles(g, pose):
    n = AC.arm_params(g)["n_seg"]; d = AC.deltas_mine(g, "propeller" if pose == "propeller" else ("leg" if pose in ("leg_end", "stance") else "propeller"))
    if pose == "stowed": return {j: 0.0 for j in joints_of(g)}
    return {j: round(float(d[j]), 3) for j in joints_of(g)}


def mj_limits(g, pose):
    """plant range limit (deg) on the side of the stop in this pose (arm_gen.build: jr)"""
    d = RF.DESIGN[g]; Pa = AC.arm_params(g); kmin = -(Pa["seg_deg"] + AC.J["stop_deg"]); ps = RF.prop_swing(g)
    swing_l = FW.tables(g)["leg_swing"]; out = {}
    for j in joints_of(g):
        kind = "exit" if (g == "A" and j == 2) else ("swing" if (g == "B" and j == 1) else ("body" if (g == "B" and j == 0) else "knuckle"))
        if pose == "stowed": out[j] = 0.0
        elif kind == "knuckle": out[j] = round(kmin, 3) if pose == "propeller" else 0.0
        elif kind == "exit": out[j] = round((ps if pose == "propeller" else swing_l) - 0.1, 3) if pose != "stowed" else 0.0
        elif kind == "swing": out[j] = round(ps - 0.1, 3) if pose == "propeller" else 0.0
        elif kind == "body": out[j] = round(swing_l - 0.1, 3) if pose in ("leg_end", "stance") else 0.0
    return out


def loaded_angles(k, g, pose):
    """angles of the plant (deg) per joint in this pose, with the source; None where no run covers the joint"""
    out = {}; src = {}
    key = str(k)
    if pose == "stowed" and S6:
        q = S6["stowed"]["q_deg"][key]
        for j, v in q.items(): out[int(j)] = round(v, 3); src[int(j)] = "S6 stowed after return (all joints within %.3f deg)" % S6["stowed"]["max_abs_q_deg"]
    elif pose == "propeller" and S3:
        q = S3["payout"]["q_deg"][key]
        for j, v in q.items(): out[int(j)] = round(v, 3); src[int(j)] = "S3 cord payout to the stops, rotor at rest"
        if g == "A" and key in S3["A_swing"]:
            out[2] = round(S3["A_swing"][key]["q2_deg"], 3); src[2] = "S3 A swing by the crank to the table goal, rotor at rest"
    elif pose == "stance" and S2 and DESIGN_PLAY in S2:
        q = S2[DESIGN_PLAY]["q_end_deg"][key]
        for j, v in q.items(): out[int(j)] = round(v, 3); src[int(j)] = "S2 stand-up end, play %s mm, foot load %.1f N" % (DESIGN_PLAY, S2[DESIGN_PLAY]["foot_F_end_N"][key])
    return out, src


def servo_goals(g, pose):
    t = FW.tables(g); goals = {}
    if pose == "stowed": return dict(crank_counts=0, winch_counts=0, note="home; the stowed pose is the zero of both servos")
    d = AC.deltas_mine(g, "propeller" if pose == "propeller" else "leg"); lev = t["lever"]
    mm = sum(lev[j] * math.radians(abs(d[j])) for j in lev)               # cord payout of the pose [calc]; A cord joints 2..6, B cord joints 0..4
    if g == "A":
        sw = t["prop_swing"] if pose == "propeller" else t["leg_swing"]
        cd = FW.crank_deg_for_swing("A", sw)
        goals = dict(crank_deg=round(cd, 3), crank_counts=int(round(cd / DEG_PER_COUNT)), winch_mm=round(mm, 2), winch_counts=int(round((mm + 0.2) / MM_PER_COUNT)),
                     note="A: the crank drives the exit hinge in both modes; the winch curls the knuckles (propeller) or stays on the exit hinge cord (leg). 0.2 mm slack included")
    else:
        if pose == "propeller": goals = dict(crank_deg=0.0, crank_counts=0, winch_mm=round(mm, 2), winch_counts=int(round((mm + 0.2) / MM_PER_COUNT)), note="B: the swing hinge is cord driven; the body hinge is held at 0 by L0, L0n and the detent")
        else:
            cd = FW.crank_deg_for_swing("B", t["leg_swing"])
            goals = dict(crank_deg=round(cd, 3), crank_counts=int(round(cd / DEG_PER_COUNT)), winch_mm=round(mm, 2), winch_counts=int(round((mm + 0.2) / MM_PER_COUNT)), note="B: the body-hinge crank swings the leg; the winch pays out the body-hinge cord")
    return goals


def crank_slope(g, swing):
    """crank deg per hinge deg at this swing (for the lock-window in crank counts)"""
    t = FW.tables(g); ths = t["ths"]; phis = t["phis"]; i = int(np.argmin(abs(ths - swing)))
    i0, i1 = max(i - 1, 0), min(i + 1, len(ths) - 1)
    return float((phis[i1] - phis[i0]) / (ths[i1] - ths[i0])) if ths[i1] != ths[i0] else float("nan")


def stop_compliance():
    out = dict(model="MuJoCo joint-range limit, solref 0.002 s damping ratio 1, solimp 0.99 0.995 0.0005 rad [sim, phys6/arm_gen.py]", plant_limit_beyond_cad_deg=dict(swing_hinges=0.1, knuckle_curl=0.5))
    if S3 and "payout" in S3:
        q = S3["payout"]["q_deg"]; lp = S3["payout"]["limit_peak"]; ps = RF.prop_swing("B")
        pen = abs(q["1"]["1"]) - abs(ps - 0.1)
        if pen > 1e-4 and lp.get("a1_limit_j1", 0) > 0:
            out["B_swing_hinge_stop"] = dict(penetration_deg=round(pen, 4), limit_force_Nm=round(lp["a1_limit_j1"], 3), stiffness_Nm_per_deg=round(lp["a1_limit_j1"] / pen, 1),
                                             source="S3 payout run: stop force over penetration [sim]")
    out["reading"] = "A real stop (steel pad on a boss) is stiffer; the plant angle at a stop is the CAD stop - 0.1 deg (swing hinges) or -0.5 deg (knuckle curl) minus the penetration above [sim]."
    return out


table = dict(
    note="Rev 6.1 pose table.  Angles in deg, joint sign of the MJCF (swings negative).  Counts: 4096 per turn, from the stowed home.  See the script header for the rules.",
    counts_per_turn=COUNTS, deg_per_count=round(DEG_PER_COUNT, 5), spool_radius_mm=SPOOL_R, mm_per_winch_count=round(MM_PER_COUNT, 5),
    seam_ref=conf.get("seam_ref"), design_play_mm=float(DESIGN_PLAY), stop_compliance=stop_compliance(),
    source_runs={k: (v is not None) for k, v in dict(S1=S1, S2=S2, S3=S3, S6=S6).items()}, arms={})
reasons = {
    "A_exit_leg": "Toggle, not a stop: the crank sits at its end dead centre (crank %.3f deg) and the exit hinge follows the linkage; the load takes up the lost motion of the coupler and its elasticity.  Offset = play / 2 / (dL/dtheta = 0.1140 mm/deg) plus the stretch of the chain (coupler/coupler_analysis_out.txt)." % FW.tables("A")["phi_end"],
    "B_body_leg": "The B body hinge is driven through its crank-rocker with the same lost motion in the lever pin; the foot load on the leg and the cord take the rest.  The plant shows the angle at the end of the stand-up with 8 to 17 N on the feet.",
    "prop": "Propeller stop: the plant limit is 0.1 deg beyond the CAD stop and the soft limit penetrates under the cord or crank force (stop_compliance); the rotor is at rest in S3 so no centrifugal load is on the stop.",
    "stowed": "Stowed: end faces and the ball-plunger detent hold the pose; the plant settles within the detent seat (0.3 deg half width).",
}
for k in range(4):
    g = GROUP[k]; arm = dict(group=g, joints=joints_of(g), poses={})
    for pose in ("stowed", "propeller", "leg_end", "stance"):
        cad = cad_angles(g, pose); lim = mj_limits(g, pose); ld, src = loaded_angles(k, g, pose)
        jj = {}
        for j in joints_of(g):
            e = dict(cad_stop_deg=cad[j], mj_limit_deg=lim[j])
            if j in ld:
                e.update(loaded_deg=ld[j], loaded_minus_cad_deg=round(ld[j] - cad[j], 3), loaded_source=src[j])
                if pose != "stowed" or abs(ld[j] - cad[j]) > 0.05: e["lock_window_deg"] = [round(ld[j] - window(ld[j], cad[j]), 3), round(ld[j] + window(ld[j], cad[j]), 3)]
                else: e["lock_window_deg"] = [-1.0, 1.0]
            else:
                e.update(loaded_deg=None, loaded_source="not covered by a rev 6.1 run" if pose != "leg_end" else "the leg end is read at stance (S2): no ground-free run")
                if pose in ("stowed", "propeller", "leg_end", "stance"): e["lock_window_deg"] = [round(cad[j] - window(cad[j], cad[j]), 3), round(cad[j] + window(cad[j], cad[j]), 3)]
            jj[str(j)] = e
        # leg end: read from the stance run (the foot load is on); say so
        if pose == "leg_end" and S2 and DESIGN_PLAY in S2:
            q = S2[DESIGN_PLAY]["q_end_deg"][str(k)]
            for j, v in q.items():
                e = jj[str(int(j))]; cd = e["cad_stop_deg"]; e.update(loaded_deg=round(v, 3), loaded_minus_cad_deg=round(v - cd, 3), loaded_source="S2 stand-up end (the foot load is on: no run without ground contact)")
                e["lock_window_deg"] = [round(v - window(v, cd), 3), round(v + window(v, cd), 3)]
        pr = dict(joints=jj, servo_goal=servo_goals(g, pose))
        if pose in ("propeller", "leg_end", "stance"):
            sw = {"A": dict(propeller=FW.tables("A")["prop_swing"], leg_end=FW.tables("A")["leg_swing"], stance=FW.tables("A")["leg_swing"]),
                  "B": dict(propeller=None, leg_end=FW.tables("B")["leg_swing"], stance=FW.tables("B")["leg_swing"])}[g][pose]
            if sw is not None:
                sl = crank_slope(g, sw); pr["crank_deg_per_hinge_deg"] = round(sl, 4)
                main = "2" if g == "A" else "0"; w = (jj[main].get("lock_window_deg") or [0, 0]); pr["lock_window_crank_counts"] = round(abs(sl) * (w[1] - w[0]) / DEG_PER_COUNT, 1)
        arm["poses"][pose] = pr
    table["arms"][str(k)] = arm
table["why_cad_and_loaded_differ"] = reasons
json.dump(table, open(os.path.join(HERE, "pose_table.json"), "w"), indent=1)
print("pose_table.json written;", {k: v for k, v in table["source_runs"].items()})
# print the main joints
for k in range(4):
    g = GROUP[k]; main = "2" if g == "A" else ("0", "1")
    for pose in ("stowed", "propeller", "leg_end", "stance"):
        for mj in ([main] if g == "A" else list(main)):
            e = table["arms"][str(k)]["poses"][pose]["joints"][mj]
            print(f"arm{k} {pose:9s} j{mj} cad {e['cad_stop_deg']:9.3f} limit {e['mj_limit_deg']:9.3f} loaded {e.get('loaded_deg')} window {e.get('lock_window_deg')} goal {table['arms'][str(k)]['poses'][pose]['servo_goal'].get('crank_counts')}/{table['arms'][str(k)]['poses'][pose]['servo_goal'].get('winch_counts')}")
