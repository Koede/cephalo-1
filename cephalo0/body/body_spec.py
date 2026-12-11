"""Cephalo-0 body: writes body_spec.json, the INTERFACE FILE for the physics model, electronics and firmware engineers.
python3 body_spec.py     (run after body_design, body_mass_loop, body_mjcf, body_calcs, body_checks, body_physics)
Every number has a tag in its own "prov" field or in the section "tags".  Units: mm, g, s, N, N m unless the key says otherwise.
Frame: sphere centre at the origin, +z up, arm 0 on +x, arms 1, 2, 3 at +90, +180, +270 deg.  Rotor A = cap = arms 0 and 2, rotor B = band = arms 1 and 3.
"""
import os, sys, json, math, csv, datetime
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import body_design as BD
import body_mjcf as BM

OUT = os.path.join(HERE, "out")
def J(name):
    p = os.path.join(OUT, name)
    return json.load(open(p)) if os.path.exists(p) else {}

def main():
    parts, sh = BD.build()
    loop, calcs, checks, phys = J("body_mass_loop.json"), J("calcs.json"), J("checks.json"), J("physics.json")
    path, info = BM.build_mjcf(fixed=False)
    IN = info["IN"]
    # ---- mass table
    rows = []
    for p in parts:
        m, c, I, V = p.props()
        rows.append(dict(name=p.name, owner=p.owner, material=p.mat or "lumped", mass_g=round(float(m), 3), com_mm=[round(float(x), 3) for x in c],
                         I_com_g_mm2=[[round(float(x), 1) for x in r] for r in np.asarray(I)], bought=bool(p.bought), drawn=p.solid is not None, stl=(p.fn + ".stl") if p.solid is not None else None, prov=p.prov))
    arms = BD.lumped_arms("propeller")
    arm_rows = [dict(name=n, owner=g, mass_g=round(m, 2), com_mm=[round(float(x), 2) for x in c], prov="[assumed] placeholder: 20 g per segment in the flight plan, root part in the slot [repo flight/params.py SEGS_A, SEGS_B, ARM_A_G, ARM_B_G]") for n, g, m, c in arms]
    M = sum(r["mass_g"] for r in rows) + sum(r["mass_g"] for r in arm_rows)
    cg = (sum(np.array(r["com_mm"]) * r["mass_g"] for r in rows) + sum(np.array(r["com_mm"]) * r["mass_g"] for r in arm_rows)) / M
    groups = {}
    for k, (m, c, I) in IN.items():
        groups[k] = dict(mass_g=round(float(m), 3), com_mm=[round(float(x), 3) for x in c], I_com_g_mm2=[[round(float(x), 1) for x in r] for r in np.asarray(I)],
                         I_com_kg_m2=[[float(x) * 1e-9 for x in r] for r in np.asarray(I)],
                         members={"F": "owner F and the lock pins excluded", "rotorA": "owner A + arms 0, 2 placeholders", "rotorB": "owner B + arms 1, 3 placeholders + ballast",
                                  "carriage": "owner MX", "tray": "owner MY (pack)", "crankX": "owner CX", "crankY": "owner CY", "lockA": "lock_pin_A", "lockB": "lock_pin_B"}[k])
    th_x = BD.CRANK["theta_max_deg"]
    mx = sum(p.props()[0] for p in parts if p.owner == "MX"); my = sum(p.props()[0] for p in parts if p.owner == "MY")
    spec = dict(
        file="body_spec.json", model="Cephalo-0 body, rev 2026-12-06", frame="sphere centre at the origin, +z up, arm 0 on +x; mm, g, s; MJCF is in m, kg",
        tags="[CAD] taken from the solids, [calc], [repo] repo file, [web] search-result text only, [recall] unverified memory, [assumed] chosen here, [sim] MuJoCo run",
        fidelity="Rigid bodies from the CAD solids; ideal bearings; motors modelled as FOC voltage-limited drives with the constants below (no inductance dynamics, no thermal state); servo = torque and speed limited position loop, no backlash; "
                 "lock and yoke contacts are soft contacts tuned stiff. No aero in the MJCF: aero torque is applied from outside by the caller (kQ below).",
        mass=dict(total_raw_g=dict(value=round(M, 2), prov="[CAD solids x density + bought masses + arm placeholders]; the ballast is listed separately and is in the MJCF and the mass loop"), margin=dict(value=loop.get("margin", 1.05), prov="[assumed] 5 % for unmodelled wire, glue, fasteners; applied in the mass loop only"),
                  total_with_margin_g=round(M * loop.get("margin", 1.05), 1), total_mjcf_g=round(info["M_total_g"], 1), total_mjcf_prov="raw + ballast on rotor B; this is the mass the MJCF carries", cg_mm=[round(float(x), 3) for x in cg], cg_prov="[CAD] slide at zero, balance weights set the static CG on the mast axis",
                  ballast_B_g=dict(value=loop.get("ballast_B_g"), at_radius_mm=loop.get("ballast_radius_m", 0.32) * 1e3, prov="[calc] so that I_A w_A = I_B w_B at hover (net spin momentum zero)"),
                  groups=groups, parts=rows, arm_placeholders=arm_rows, flight_study_design_case_kg=4.746),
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
        park=dict(A=dict(kind="radial 4 x 4 mm steel pin into a 4.2 mm notch in the pole disc (r 15 to 26), funnel 7.2 mm at the bore", pin_travel_mm=9.0, fail_state="locked (spring 1.5 N preload, 250 N/m)", puller="8 mm push-pull solenoid, 6 g [assumed], 6 N pull in the model", axis_xy="radial, +y at the pole", z_mm=-144.0, capture_deg=calcs.get("capture_deg", {}).get("A")),
                  B=dict(kind="radial 4 mm round pin into a 4.2 mm hole with a 1.5 mm countersink in the flange ring (r 24 to 34) on drum sleeve B", pin_travel_mm=10.0, fail_state="locked (spring 1.5 N)", puller="9 g micro servo with linear arm [assumed], 6 N pull in the model", axis_xy="radial, +y", z_mm=Z_TIE_B + 2 + STACK["boss_h"] + STACK["drum"]["L"] + 2.35, capture_deg=calcs.get("capture_deg", {}).get("B")),
                  slot_clearance_deg=SLOT_TOL_DEG, slot_clearance_mm=SLOT_GAP,
                  sensing=dict(encoder="14-bit magnetic angle chip, AS5047P class [web: parts_candidates.md], reading a 28-pole ring magnet (OD 60, ID 48, 3.9 mm) on each bell face, 1.5 mm gap, board at r 27 mm; one index pellet [assumed]", deg_per_count=calcs.get("encoder_deg_per_count"),
                               note="the index pellet gives the absolute angle; the lock funnel needs it within +-2.9 deg (B) and +-6.3 deg (A); the encoder is not what sets the park accuracy, the pin and notch are"),
                  sequence=["firmware spins down to 0.1 to 0.3 rad/s", "pull ctrl released: pin spring-loaded out against the ring surface", "creep to the index; torque cut 0.15 deg before it", "the pin drops in the funnel; hold with the motor off (fail-locked)", "to unlock: ctrl pullA/pullB = 1 before torque is applied"],
                  chain=calcs.get("park_chain"), sim=phys.get("T3")),
        sweep_zones=dict(prov="[CAD] from the solids; the zone a part carried by rotor A (B) may occupy while that rotor turns, at r 86 to 125 mm", **(checks.get("rotor_sweep_free_z_mm") or {}),
                         pocket="45 mm radially below the slot floor, |y| <= 45 mm, polar 25 to 100 deg, plus the slot; parked pockets are clear of every body part [check]"),
        slipring=dict(**(calcs.get("slipring_plan") or {}), per_rotor=calcs.get("slipring"), drum_ring_radius_mm=STACK["drum"]["ring_r"], brush_carrier_outer_radius_mm=STACK["drum"]["brush_ro"], rotor_board=dict(mass_g=30.0, ring_pcb_od_mm=72.0, id_mm=52.0, thickness_mm=4.0, z_A_mm=Z_TIE_A + 4.0, z_B_mm=Z_TIE_B + 4.0, content="buck 29.6 V to 12 V and 6 V, MCU, RS-485 or half-duplex servo bus, lock driver [assumed]"),
                      crosses_ring="servo power (V+ at 29.6 V, GND) and the two arm buses per rotor; nothing else", wiring=calcs.get("wiring")),
        electronics_volumes=[dict(name=r["name"], com_mm=r["com_mm"], mass_g=r["mass_g"], stl=r["stl"]) for r in rows if r["name"] in ("esc_A", "esc_B", "flight_controller", "radio_compute", "power_board", "rotor_board_A", "rotor_board_B", "encoder_board_A", "encoder_board_B", "flow_tof_board", "eye_camera", "lock_solenoid_A", "lock_servo_B", "brush_carrier_A", "brush_carrier_B")],
        bearings=calcs.get("bearings"),
        mjcf=dict(file="mjcf/cephalo0_body.xml", fixed_file="mjcf/cephalo0_body_fixed.xml", free_body="F (freejoint Ffree)", joints=["Ffree", "hingeA", "hingeB", "slideX", "slideY", "hingeCX", "hingeCY", "slideLA", "slideLB"],
                  actuators=dict(motorA="duty", motorB="duty", servoX="rad", servoY="rad", pullA="0..1 (1 = pin pulled)", pullB="0..1"), sensors=["encA", "velA", "encB", "velB", "posCX", "posCY", "posX", "posY", "posLA", "posLB", "tauA", "tauB", "cg", "vcg", "quatF", "wF"],
                  timestep_s=0.0002, aero="apply the air torque as xfrc_applied[rotor body, 5] = -kQ * w_abs * |w_abs| (about world z, w_abs = hinge speed + yaw rate of F), on the rotor body only. Do not use qfrc_applied on the hinge: that force also reacts on F. The motor reaction on F comes from the hinge itself.", units="m, kg, rad"),
        checks=dict(body=checks.get("summary"), physics={k: v for k, v in (phys or {}).items() if k.startswith("T") and isinstance(v, dict) and "ok" in v and False}),
        decisions_open=["ARMS-IF: arm engineer's A servos (S_L, W) straddle the rotor B tie plane z = -30.25 and sweep through the B spokes; B Lk servo reaches z = +13.6 above the deck. See sweep_zones for the limits.",
                        "Rotor bearings: stacked 61806 class pair, 7 mm span: tilt under couple, needs preload or wider span.",
                        "Slip ring speed rating (1650 to 1900 rpm) unverified."],
        generated=datetime.date.today().isoformat())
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
