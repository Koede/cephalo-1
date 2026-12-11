"""Cephalo-0 body3 (VERSION 3, rev 6.1 arms, new park, pose sensing): writes body_spec.json, the INTERFACE FILE for the physics model, electronics and firmware engineers.
python3 body_spec.py     (run after body_design, body_mass_loop, body_mjcf, body_calcs, body_checks, body_physics, robot_mjcf)
Every number has a tag in its own "prov" field or in the section "tags".  Units: mm, g, s, N, N m unless the key says otherwise.
Frame: sphere centre at the origin, +z up, arm 0 on +x, arms 1, 2, 3 at +90, +180, +270 deg.  Rotor A = cap = arms 0 and 2, rotor B = band = arms 1 and 3.
"""
import os, sys, json, math, csv, datetime
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import body_design as BD
import body_mjcf as BM
import arm_masses as AM

OUT = os.path.join(HERE, "out")
def J(name):
    p = os.path.join(OUT, name)
    return json.load(open(p)) if os.path.exists(p) else {}

def main():
    parts, sh = BD.build()
    loop, calcs, checks, phys = J("body_mass_loop.json"), J("calcs.json"), J("checks.json"), J("physics.json")
    path, info = BM.build_mjcf(fixed=False, write=False)
    IN = info["IN"]
    # ---- mass table
    rows = []
    for p in parts:
        m, c, I, V = p.props()
        rows.append(dict(name=p.name, owner=p.owner, material=p.mat or "lumped", mass_g=round(float(m), 3), com_mm=[round(float(x), 3) for x in c],
                         I_com_g_mm2=[[round(float(x), 1) for x in r] for r in np.asarray(I)], bought=bool(p.bought), drawn=p.solid is not None, stl=(p.fn + ".stl") if p.solid is not None else None, prov=p.prov))
    arm_rows = []                                  # v2: the real rev 5 arm lumps are inside `rows` (names arm{k}_segment_i, arm{k}_servo_*, arm{k}_<hardware>)
    M = sum(r["mass_g"] for r in rows) + sum(r["mass_g"] for r in arm_rows)
    cg = (sum(np.array(r["com_mm"]) * r["mass_g"] for r in rows) + sum(np.array(r["com_mm"]) * r["mass_g"] for r in arm_rows)) / M
    groups = {}
    for k, (m, c, I) in IN.items():
        groups[k] = dict(mass_g=round(float(m), 3), com_mm=[round(float(x), 3) for x in c], I_com_g_mm2=[[round(float(x), 1) for x in r] for r in np.asarray(I)],
                         I_com_kg_m2=[[float(x) * 1e-9 for x in r] for r in np.asarray(I)],
                         members={"F": "owner F and the lock pins excluded", "rotorA": "owner A parts (arms are separate bodies arm0, arm2)", "rotorB": "owner B parts (arms are separate bodies arm1, arm3)",
                                  "carriage": "owner MX", "tray": "owner MY (pack)", "crankX": "owner CX", "crankY": "owner CY", "lockA": "the two seam pins (a child of rotor B; engaged = tip in the lug of A)", "lockB": "the B park pin (a child of F)"}.get(k, "rev 5 arm " + k[3:] + " lump body (segments, servos, hardware as one body, propeller pose)"))
    PARK = J("../park_spec.json") or json.load(open(os.path.join(HERE, "park_spec.json")))
    POSE = json.load(open(os.path.join(HERE, "pose_sense.json")))
    th_x = BD.CRANK["theta_max_deg"]
    mx = sum(p.props()[0] for p in parts if p.owner == "MX"); my = sum(p.props()[0] for p in parts if p.owner == "MY")
    spec = dict(
        file="body_spec.json", version=3, model="Cephalo-0 body3, rev 2026-12-06 (rev 6.1 arms, seam park, pose sensing, ESC boxes)", supersedes="cephalo0/body2/body_spec.json (version 2); see cephalo0-body3.md section 1", frame="sphere centre at the origin, +z up, arm 0 on +x; mm, g, s; MJCF is in m, kg",
        tags="[CAD] taken from the solids, [calc], [repo] repo file, [web] search-result text only, [recall] unverified memory, [assumed] chosen here, [sim] MuJoCo run",
        fidelity="Rigid bodies from the CAD solids; ideal bearings; motors modelled as FOC voltage-limited drives with the constants below (no inductance dynamics, no thermal state); servo = torque and speed limited position loop, no backlash; "
                 "lock and yoke contacts are soft contacts tuned stiff. No aero in the MJCF: aero torque is applied from outside by the caller (kQ below).",
        mass=dict(total_raw_g=dict(value=round(M, 2), prov="[CAD solids x density + bought masses + the real rev 6.1 arm lumps in the propeller pose (arm_masses.py)]; the CG here is the parts-list CG in the propeller pose without ballast: the z value differs from the ball-mode CG in mjcf/robot_cad_list.json (z -17.9 mm) because the arms are posed differently; the ballast is listed separately and is in the MJCF and the mass loop"), margin=dict(value=loop.get("margin", 1.05), prov="[assumed] 5 % for unmodelled wire, glue, fasteners; applied in the mass loop only"),
                  total_with_margin_g=round(M * loop.get("margin", 1.05), 1), total_mjcf_g=round(info["M_total_g"], 1), total_mjcf_prov="raw + blade-tip ballast (side in ballast_side); this is the mass the propeller-mode MJCF carries", cg_mm=[round(float(x), 3) for x in cg], cg_prov="[CAD] slide at zero; v2 has no brass balance weights: the pack and BMS offset on the tray (clamped 1.5 mm), two steel ballast cups at the stage outrigger ends and the stage neutral trim the static CG",
                  ballast=dict(value_g=loop.get("ballast_g"), side=loop.get("ballast_side"), at_radius_mm=loop.get("ballast_radius_m", 0.32) * 1e3, prov="[calc] so that I_A w_A = I_B w_B at hover (net spin momentum zero)"),
                  groups=groups, parts=rows, arm_placeholders=arm_rows, body2_reference=dict(mass_kg=5.26, hover_min=3.06, note="body2 figures from its body_spec.json [repo]; body3 is heavier because of the ESC boxes, the park hardware, the sensor board and the rev 6.1 arm lumps"), flight_study_design_case_kg=4.746, compare=dict(flight_study=loop.get("flight_design_case"), body_v1=loop.get("body_v1"), power_study=loop.get("power_study"), body2=dict(mass_kg=loop.get("mass_kg"), raw_kg=loop.get("mass_raw_kg"), hover_min=loop.get("hover_min"), Q=loop.get("Q"), P_el=loop.get("P_el"))), arm_masses_g=dict(A_rev5_definition=357.7, B_rev5_definition=345.7, A_lump_total=AM.totals("A", "propeller")["mass_all_g"], B_lump_total=AM.totals("B", "propeller")["mass_all_g"], note="lump total = rev5 definition + fixed segments 0,1 of group A (52.8 g) - 3 g cam/housing placeholder (body2 draws and weighs those parts)")),
        rotors=dict(A=dict(arms=[0, 2], shell="cap", polar_deg=[0.0, SEAM_PHI[0]], tie_plane_z_mm=Z_TIE_A, hover_rad_s=loop.get("omA"), hover_rpm=loop.get("rpmA"), spin_inertia_kg_m2=loop.get("I_A"), kQ_N_m_per_rad2_s2=loop.get("kQ_A"), blade_pull_N=PULL_A, thrust_N=loop["envelope"][2]["TA"] if loop else None),
                    B=dict(arms=[1, 3], shell="band", polar_deg=list(SEAM_PHI), tie_plane_z_mm=Z_TIE_B, hover_rad_s=loop.get("omB"), hover_rpm=loop.get("rpmB"), spin_inertia_kg_m2=loop.get("I_B"), kQ_N_m_per_rad2_s2=loop.get("kQ_B"), blade_pull_N=PULL_B, thrust_N=loop["envelope"][2]["TB"] if loop else None),
                    aero_torque_law="Q = kQ * omega^2 per rotor, applied against the rotation; kQ from flight/aero.py Pair.trim at the closed-loop mass [calc]; hover torque each", hover_torque_Nm=loop.get("Q"),
                    closed_loop_mass_kg=loop.get("mass_kg"), seams_deg=list(SEAM_PHI), seam_prov="[CAD]"),
        motor=dict(model=MOTOR["name"], mass_g=MOTOR["mass_g"], KV_rpm_per_V=MOTOR["KV_rpm_per_V"], Ke_phase_sine_V_s_rad=MOTOR["Ke_phase_sine"], KT_N_m_per_A_pk=MOTOR["KT_sine_per_Apk"], R_phase_ohm=MOTOR["R_phase"], L_phase_H=MOTOR["L_phase"],
                   pole_pairs=MOTOR["pole_pairs"], rated_torque_Nm=MOTOR["rated_torque"], peak_torque_Nm=MOTOR["peak_torque"], peak_current_A=MOTOR["peak_A"], rated_current_A=MOTOR["rated_A"],
                   prov="mass, KV, rated and peak [web] store listing text, page not opened; R, L, pole pairs, geometry [assumed]; Ke and KT [calc from KV]", bus_V_nom=PACK["V_nom"], Vq_limit_V=info["Vlim"],
                   mjcf_actuator=dict(gain_N_m_per_duty=info["gain_motor"], bias_N_m_s_per_rad=info["bias_motor"], ctrl="duty -1..1 (Vq / Vbus*sqrt3)", force_limit_Nm=3.9),
                   hover=dict(Iq_pk_A=loop.get("driveA", {}).get("Iq_pk"), Vq_A=loop.get("headroom", {}).get("Vq_A"), Vq_B=loop.get("headroom", {}).get("Vq_B"), copper_W_each=loop.get("driveA", {}).get("P_cu"), drive_eta_A=loop.get("driveA", {}).get("eta"), drive_eta_B=loop.get("driveB", {}).get("eta")),
                   thermal=dict(rise_steady_K=loop.get("thermal", {}).get("dT_steady_K"), time_to_plus95K_s=loop.get("thermal", {}).get("time_to_120C_s"), prov="Rth 2.5 K/W, capacity 160 J/K [assumed]"),
                   where="stator fixed on the mast (sleeve), bell on the rotor hub; no motor current crosses a slip ring"),
        pack=dict(**{k: PACK[k] for k in ("cells_S", "cap_Ah", "V_nom", "V_full", "V_cut", "Wh", "mass_g", "size", "I_cont_A", "fuse_A")}, usable_Wh=loop.get("pack_usable_Wh"), hover_min=loop.get("hover_min"), hover_electrical_W=loop.get("P_el"), bus_A=loop.get("I_bus"),
                  prov="8S 2.7 Ah LiPo scaled from an HRB 6S 4000 mAh listing (590 g, 88.8 Wh) [web search text]; internal resistance, shape [assumed]; no cell chosen", position="on the Y' tray (moving mass)"),
        steering=dict(type="two-axis scotch yoke, moving mass = the pack on a cross slide", az_X_deg=BD.STAGE_AZ, az_Y_deg=BD.STAGE_AZ + 90.0, crank_r_mm=BD.CRANK["r"], travel_mm=BD.CRANK["travel"], crank_theta_max_deg=th_x,
                      x_slides_mass_g=round(mx + my, 1), y_slides_mass_g=round(my, 1), cg_shift_mm_per_30mm=dict(X=round((mx + my) * 30.0 / M, 3), Y=round(my * 30.0 / M, 3)),
                      servo=dict(model=SERVO["name"], mass_g=SERVO["mass_g"], stall_Nm=SERVO["stall_Nm_12V"], no_load_rad_s=SERVO["no_load_rad_s"], backlash_deg=SERVO["backlash_deg"], prov="[repo joint-study/sim/servos.py]"),
                      mjcf=dict(joints=["hingeCX", "hingeCY", "slideX", "slideY"], actuators=["servoX", "servoY"], ctrl_range_rad=[-info["th_max"], info["th_max"]], slide_per_rad="40 mm * sin(theta)"),
                      cg_resolution="one servo count of 4096 per turn [recall] is 0.088 deg = 0.06 mm of slide = about 8 um of CG; trim to 1.5 mm is not limited by the stage",
                      unpowered_hold="the load torque on the crank at 20 deg tilt is 0.09 N m; the servo gear train must hold that unpowered. STS3215 breakaway torque is not known: unproven",
                      static_cg_trim="two fixed brass balance weights (computed) put the static CG on the axis to " + f"{max(abs(cg[0]), abs(cg[1])):.2f} mm in the CAD; two M5 slugs give about +-0.1 g mm trim; the real vehicle needs a weighing and a re-set of the counterweights"),
        park=PARK,
        sweep_zones=dict(prov="[CAD] from the solids; the zone a part carried by rotor A (B) may occupy while that rotor turns, at r 110 to 134 mm (changed from 86 to 125 in body3: the arm hardware reaches z -41 (A) and -88 (B) inside r 110)", **(checks.get("rotor_sweep_free_z_mm") or {}),
                         pocket="45 mm radially below the slot floor, |y| <= 45 mm, polar 25 to 100 deg, plus the slot; parked pockets are clear of every body part [check]"),
        slipring=dict(**(calcs.get("slipring_plan") or {}), per_rotor=calcs.get("slipring"), drum_ring_radius_mm=STACK["drum"]["ring_r"], brush_carrier_outer_radius_mm=STACK["drum"]["brush_ro"], rotor_board=dict(mass_g=30.0, ring_pcb_od_mm=72.0, id_mm=52.0, thickness_mm=4.0, z_A_mm=Z_TIE_A + 4.0, z_B_mm=Z_TIE_B + 4.0, content="buck 29.6 V to 12 V and 6 V, MCU, RS-485 or half-duplex servo bus, lock driver [assumed]"),
                      crosses_ring="servo power (V+ at 29.6 V, GND) and the two arm buses per rotor; nothing else", wiring=calcs.get("wiring")),
        electronics_volumes=[dict(name=r["name"], com_mm=r["com_mm"], mass_g=r["mass_g"], stl=r["stl"]) for r in rows if r["name"] in ("esc_A", "esc_B", "flight_controller", "radio_compute", "power_board", "rotor_board_A", "rotor_board_B", "encoder_board_A", "encoder_board_B", "flow_tof_board", "eye_camera", "lock_solenoid_A", "lock_servo_B", "brush_carrier_A", "brush_carrier_B")],
        bearings=calcs.get("bearings"),
        mjcf=dict(file="mjcf/cephalo0_body.xml", fixed_file="mjcf/cephalo0_body_fixed.xml", free_body="F (freejoint Ffree)", joints=["Ffree", "hingeA", "hingeB", "slideX", "slideY", "hingeCX", "hingeCY", "slideLA", "slideLB"],
                  actuators=dict(motorA="duty", motorB="duty", servoX="rad", servoY="rad", pullA="0..1 (1 = pin pulled)", pullB="0..1"), sensors=["encA", "velA", "encB", "velB", "posCX", "posCY", "posX", "posY", "posLA", "posLB", "tauA", "tauB", "cg", "vcg", "quatF", "wF"],
                  timestep_s=0.0002, aero="apply the air torque as xfrc_applied[rotor body, 5] = -kQ * w_abs * |w_abs| (about world z, w_abs = hinge speed + yaw rate of F), on the rotor body only. Do not use qfrc_applied on the hinge: that force also reacts on F. The motor reaction on F comes from the hinge itself.", units="m, kg, rad"),
        checks=dict(body=checks.get("summary"), physics={k: v for k, v in (phys or {}).items() if k.startswith("T") and isinstance(v, dict) and "ok" in v and False}),
        decisions_open=[],
        generated=datetime.date.today().isoformat())
    # ---- version 2 blocks
    armsif = {k: v for k, v in checks.items() if k.startswith("ARMS-IF")}
    spec["rev6_interface"] = dict(
        parts_dir="../rev6/stl/parts (via rev6_cache.py and the rev6 modules; body3 keeps the rev5 module names as aliases)", actuators_file="../rev6/arms_actuators.json", pose_table="../rev6/pose_table.json (exists, used)", checks=armsif, summary=checks.get("summary"),
        findings_for_arm_engineer=[
            "the retracted bolt tails stay inside the inner skin with 0.29 to 0.49 mm margin on L1 and L2: close, and the margin is CAD-only [check]",
            "arm hardware in the r 110 to 134 annulus (A to z -57, B to z -58) leaves 2 mm to the seam pin tip: the seam park rides in this layer, do not move the lock housings inward",
            "pose_table.json has no B propeller winch window and no stowed windows in counts: the pose bits for those cannot be computed (pose_sense.json open_items)",
            "the bolt tail needs a magnet pocket (2 x 1 mm disc) for the pose Hall switch; the places drawn here are [assumed]",
            "the crank and coupler solids used in the interface checks are the uncanted rev 5 STL (no canted rev 6.1 STL in the repo): the check says gap"],
        sweep_zones=checks.get("rotor_sweep_free_z_mm"))
    spec["power"] = dict(
        esc=dict(box_mm=ESC_BOX, count=2, place="on the deck top at azimuth 225 and 315 deg, each on a 2 mm Al plate (z 9 to 11), in a printed PETG housing 58.5 x 49.9 x 14.6 mm, wall 1.5 mm (board 55.5 x 46.9 x 11.6 [repo power2 s7])", loss_W_each=ESC_LOSS_W, thermal=calcs.get("thermal_esc"), prov="[repo power2 s7] board size; housing [calc]; mass 35 g [assumed v1 value kept]"),
        bms=dict(box_mm=BMS_BOX, place="on the pack top, z 75.5 to 83.5, moves with the pack", mass_g=BOARD_MASS["bms"]),
        rotor_board=dict(od_mm=ROTOR_BOARD["OD"], id_mm=ROTOR_BOARD["ID"], slot_mm=6.0, needed_mm=ROTOR_BOARD["H_needed"], retention="4 x M2.5 into the boss flange; centrifugal 43 N at 147 g [calc]"),
        power_board=dict(box_mm=POWER_BOARD_BOX), phase_leads=dict(spec=PHASE_LEAD, bore_fill_power_study=BORE_FILL, bore_fill_body2=calcs.get("wiring", {}).get("fill_frac"), through="mast bore; 4 wall slots (calcs.json mast_slot_13, mast_slot_14)"),
        rotor_board_enable="rotor board enable and the separate MCU supply ride the existing ring pair: no 9th ring (calcs.json slipring_plan). Pose sensing adds no ring and no conductor across a hinge (pose_sense.json)", pack=dict(R_total_ohm=PACK_R_TOTAL, land_by_V=V_LAND, prov="[assumed] 40 mohm; land by 27 V because the BMS under-voltage cut kills the ESC logic"),
        loop=dict(hover_min=loop.get("hover_min"), electrical_W=loop.get("P_el"), mass_kg=loop.get("mass_kg"), Iq_A=loop.get("driveA", {}).get("Iq_pk")))
    spec["locks"] = dict(housings="per bolt: bush (O8), housing (O12 to y 62), cam sleeve (O16, y 50 to 60), cam lever; one Al doubler plate per slot side (2.3 mm, r 124 to 148.4, +-9 deg about each bolt) screwed to the shell",
                         A_drive="shaft extension + horn + link from the B-independent A servo", B_drive="cross torque tube O5 at (x 118, z -18) across the pocket to L0, L0n and L1 through levers and cam links",
                         load_path=calcs.get("lock_path"), bolt_bending=calcs.get("bolt_bending"),
                         verdict="the skin cannot carry the 1369 N bolt load (50 N/mm point stiffness, 24 mm deflection): the doubler must be screwed (bond shear 1.87 MPa is too high to rely on) and tied to the B plate bars by a CFRP strap (68 MPa); the strap is not drawn")
    spec["pose_sense"] = dict(file="pose_sense.json", summary=POSE.get("sensor"), halls=POSE.get("hall_count"), masks=POSE.get("bit_masks"), open_items=POSE.get("open_items"))
    spec["holdup_cap"] = HOLDUP_CAP; spec["sensor_board"] = SENSOR_BOARD; spec["theta_mech"] = THETA_FIELD
    spec["bearings_v2"] = calcs.get("bearings"); spec["thermal_v2"] = dict(model=calcs.get("thermal"), options=calcs.get("thermal_options")); spec["avionics"] = calcs.get("avionics_room")
    spec["park_v3"] = dict(file="park_spec.json", chain=calcs.get("park_chain"), T3=phys.get("T3"), T4=phys.get("T4"))
    spec["mjcf_robot"] = dict(file="mjcf/cephalo0_robot.xml", names="mjcf/ROBOT_NAMES.md", smoke_test="python3 mjcf/robot_smoke_test.py", cad_list="mjcf/robot_cad_list.json", mode="ball (all arm joints at q = 0)",
                              joints="Ffree, hingeA, hingeB, slideX, slideY, hingeCX, hingeCY, slideLA, slideLB + per arm a{k}_j*, a{k}_winch, a{k}_bolt_*, a{k}_crank, a{k}_coupler (A arms)",
                              actuators="motorA, motorB, servoX, servoY, pullA, pullB + a{k}_winch_motor, a{k}_crank_motor (arms 0, 2), a{k}_bolt_*_act", sensors="encA velA encB velB ... + a{k}_cord_len, a{k}_winch_x, a{k}_bolt_*_x, a{k}_q*, a{k}_F*, a{k}_T*",
                              not_modelled="bistable detent of the park pins (friction 0.5 N instead), rolling over the seams (contact spheres), aero", smoke_test_status="robot_smoke_test: 4 FAIL (3 are in the rev 6.1 A arm model itself, same numbers in rev6/mjcf/cephalo0_phys.xml; slideX 0.1135 mm against 0.1 mm is body)")
    # physics summary
    ps = {}
    for k, v in phys.items():
        if isinstance(v, dict) and "ok" in v: ps[k] = dict(ok=v["ok"], detail=v["detail"])
    spec["checks"]["physics"] = ps
    spec["checks"]["smoke_test"] = "python3 mjcf/smoke_test.py"
    json.dump(spec, open(os.path.join(HERE, "body_spec.json"), "w"), indent=1, default=float)
    print("body_spec.json:", os.path.getsize(os.path.join(HERE, "body_spec.json")), "bytes;", len(rows), "parts, mass", round(M, 1), "g, cg", np.round(cg, 2))

if __name__ == "__main__":
    main()
