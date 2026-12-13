"""Writes the interface files: actuators.json, parts_list.csv, parts_spec.json (+ stl/parts/*.stl).  python3 arms_deliver.py
Every number carries a tag: [CAD] [calc] [repo] [datasheet] [recall] [assumed] [sim]."""
import os, sys, json, math, csv
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np, trimesh
import arms_common as AC, arms_cad as CD, mjcf_gen as G, arms_linkage as LK
import rev6_features as RF

SIM = json.load(open(os.path.join(HERE, "sim_results.json"))) if os.path.exists(os.path.join(HERE, "sim_results.json")) else {}      # rev 6.1: SIM is not used below; arms_sim.py (straight axes) is not run for rev 6
LOADS = json.load(open(os.path.join(HERE, "loads.json")))
ARM_GROUP = {0: "A", 1: "B", 2: "A", 3: "B"}
MOUNT = {"A": "cap shell wall (pocket, polar angle 25 to 63.8 deg from the bottom pole, all parts below z = -32.8)", "B": "band shell wall (pocket, polar angle 63.8 to 86.6 deg from the bottom pole, all parts below z = +6.0)"}
SERVO_SRC = {"STS3215": "[repo] octopus-drone/cephalo1-design-state.md, joint-study/sim/servos.py: 2.94 N m stall, 55 g, 45.2 x 24.7 x 35 mm",
             "STS3250": "[repo] same: 4.9 N m stall, 74.5 g (rated stall/3 assumed in the repo)",
             "SCS0009": "[repo] joint-study/sim/servos.py: 14 g, 23.2 x 12.1 x 25.3 mm, stall 0.23 N m (6 V)"}
RATIO = 345.0          # [recall] STS family 1:345 metal gear train; not read from a datasheet here
EFF = 0.65             # [assumed] gear train efficiency (back-driving torque is the stall torque x this)
RES_COUNTS = 4096      # [recall]


def act_rows():
    rows = []
    for arm in range(4):
        g = ARM_GROUP[arm]; d = G.DESIGN[g]; lk = G.linkage_for(g); jl = d["jl"]; jp = d["jp"]
        cps = CD.cord_points(g)
        cord_travel = {"A": 45.0, "B": 27.0}[g]                     # mm of cord travel needed [calc] (A leg 36.3 + margin, prop 25.0; B prop 22.6 + margin)
        # winch
        w = AC.SERVO["STS3215"]
        spool_r = G.SPOOL_R
        rows.append(dict(
            id=f"arm{arm}_W", model="STS3215", mass_g=w["mass"], arm=arm, group=g, joint=sorted(cps), mounted_on=MOUNT[g],
            role="cord winch (one cord per arm): reels the cord over every knuckle and swing hinge from the exit hinge to the last cord joint",
            supply_V=12.0, stall_torque_Nm=w["stall"], stall_current_A=w["I_stall"], no_load_speed_rad_s=w["w_nl"], no_load_current_A=w["I_nl"],
            gear_ratio=RATIO, gear_efficiency=EFF, rotor_inertia_kg_m2=AC.J_ROTOR, output_inertia_kg_m2=AC.J_ROTOR * RATIO ** 2,
            position_resolution_deg=360.0 / RES_COUNTS, backlash_deg=w["backlash_deg"],
            transmission=f"cord, spool radius {spool_r:.0f} mm; cord force = torque / {spool_r * 1e-3:.3f} m; 1 count = {2 * math.pi * spool_r / RES_COUNTS:.4f} mm of cord",
            cord_force_stall_N=w["stall"] / (spool_r * 1e-3), cord_travel_mm=cord_travel,
            travel=f"0 to -{cord_travel:.0f} mm of cord from the stowed (taut) position; home = stowed",
            joint_resolution_deg_at_knuckle=math.degrees(2 * math.pi * spool_r / RES_COUNTS / G.CD.KNUCKLE_LEVER),
            lock_sense="none on the winch; the cord is slack-checked by the winch position error and motor current (load) read back on the bus",
            bus=f"arm{arm}_bus", bus_id=3 * arm + 1,
            provenance=SERVO_SRC["STS3215"] + "; ratio, resolution, efficiency per the tags in the note"))
        # crank servo
        s = AC.SERVO["STS3250"]
        sweep = abs(lk["phi_end"] - lk["phi0"])
        rows.append(dict(
            id=f"arm{arm}_SL", model="STS3250", mass_g=s["mass"], arm=arm, group=g, joint=[jl],
            role=(f"exit hinge (joint {jl}) for BOTH the {abs(G.DESIGN[g]['prop_swing']):.0f} deg propeller swing and the {abs(G.leg_swing(g)):.0f} deg leg swing, crank-rocker toggle: " if g == "A" else f"leg-exit swing hinge (joint {jl}, body hinge), crank-rocker toggle: ") + f"crank radius {lk['a']:.2f} mm, coupler {lk['b']:.1f} mm, lever pin {lk['c']:.1f} mm from the hinge pin",
            supply_V=12.0, stall_torque_Nm=s["stall"], stall_current_A=s["I_stall"], no_load_speed_rad_s=s["w_nl"], no_load_current_A=s["I_nl"],
            gear_ratio=RATIO, gear_efficiency=EFF, rotor_inertia_kg_m2=AC.J_ROTOR, output_inertia_kg_m2=AC.J_ROTOR * RATIO ** 2,
            position_resolution_deg=360.0 / RES_COUNTS, backlash_deg=s["backlash_deg"],
            transmission=f"crank-rocker; crank sweep {sweep:.1f} deg for a hinge swing of {abs(G.leg_swing(g)):.1f} deg; hinge torque per crank torque {float(np.min(lk['adv'][int(0.2*len(lk['adv'])):int(0.8*len(lk['adv']))])):.2f} (middle, minimum) to {float(np.max(lk['adv'])):.0f} (ends) [calc, arms_linkage]",
            crank_axis_xz_mm=[float(lk["O"][0]), float(lk["O"][1])], crank_start_deg=lk["phi0"], crank_end_deg=lk["phi_end"],
            crank_at_propeller_stop_deg=(float(np.interp(G.DESIGN[g]["prop_swing"], lk["ths"][::-1], lk["phis"][::-1])) if g == "A" else None),
            crank_note=("A: the same crank swings the exit hinge to the propeller stop (60 deg) and on to the leg end (134 deg); the winch pays out in step (cord length change 16.3 mm at the propeller stop, 36.3 mm at the leg end [calc])" if g == "A" else "B: leg swing only; the propeller swing hinge (joint 1) is driven by the cord and the centrifugal load"), travel=f"{lk['phi0']:.1f} to {lk['phi_end']:.1f} deg crank (dead centre at both ends)",
            lock_sense="servo position and load on the bus; at the leg end the crank sits on its over-centre stop (3 deg past dead centre), servo can be unpowered (sim: sag 0.24 mm at W/4 group A, 0.52 mm group B)",
            bus=f"arm{arm}_bus", bus_id=3 * arm + 2,
            provenance=SERVO_SRC["STS3250"]))
        # lock selector
        k = dict(mass=14.0, stall=0.23, I_stall=0.9, I_nl=0.1, w_nl=10.5, backlash_deg=1.0)
        if g == "A":
            lock_desc = "cam drives lock bolt L2 (exit hinge, joint 2; two bores in the lug band: stowed and propeller): extended in ball mode, retracted for the swing, extended again at the propeller up-stop; retracted in leg mode (the crank toggle holds the leg)"
            sw = 90.0
        else:
            lock_desc = "cam drives three bolts: L0 and L0n (body hinge, joint 0, two Ø4 bolts at +y and -y, extended in ball and propeller mode, retracted for the leg swing) and L1 (swing hinge, joint 1: stowed and propeller bore); positions: all out / L1 retracted / all retracted"
            sw = 180.0
        rows.append(dict(
            id=f"arm{arm}_LK", model="SCS0009", mass_g=k["mass"], arm=arm, group=g, joint=[jp] if g == "A" else [0, 1],
            role=lock_desc,
            supply_V=6.0, stall_torque_Nm=k["stall"], stall_current_A=k["I_stall"], no_load_speed_rad_s=k["w_nl"], no_load_current_A=k["I_nl"],
            gear_ratio=None, gear_efficiency=None, rotor_inertia_kg_m2=None, output_inertia_kg_m2=None,
            position_resolution_deg=360.0 / RES_COUNTS, backlash_deg=k["backlash_deg"],
            transmission=f"cam sweep {sw:.0f} deg, bolt stroke {(str(int(RF.BOLT_STROKE["L2"])) + " mm") if g == "A" else (str(int(RF.BOLT_STROKE["L0"])) + " mm (L0, L0n) and " + str(int(RF.BOLT_STROKE["L1"])) + " mm (L1)")}; self-locking by a cam rise angle under 8 deg [assumed], bolt load goes into the cam housing, not the servo",
            travel=f"{sw:.0f} deg cam", lock_sense="servo position (cam end stops) and load on the bus; 'jaw present' is NOT sensed. A reed or tact switch per bolt is proposed, not designed",
            bus=f"arm{arm}_bus", bus_id=3 * arm + 3, note="6 V part: needs a 12 V to 6 V buck on the rotor (electronics)",
            provenance=SERVO_SRC["SCS0009"]))
    return rows


def parts_rows(acts):
    P = []
    def add(arm, part, qty, mat, mass_each_g, mounted, src, note=""):
        P.append(dict(arm=arm, part=part, qty=qty, material=mat, mass_each_g=round(mass_each_g, 2), mass_total_g=round(qty * mass_each_g, 2), mounted_on=mounted, source=src, note=note))
    for arm in range(4):
        g = ARM_GROUP[arm]
        tab = AC.segment_table(g); fm = G.DESIGN[g]["fm"]
        for r in tab[fm:]:
            add(arm, f"segment {r['i']}", 1, "PETG shell 40 % fill (PA-CF at stop pads) + steel pin + brass bushes", r["mass_g"], "moves", "[CAD] solid x density x fill [assumed]")
        for a in acts:
            if a["arm"] == arm:
                add(arm, f"servo {a['model']} ({a['id']})", 1, "servo", a["mass_g"], MOUNT[g], a["provenance"][:60])
        add(arm, "winch spool Ø20 with cord anchor", 1, "6061 alu", 6.0, "on the winch servo horn", "[assumed]")
        add(arm, "cord Ø1.0 braid (UHMWPE class), about 0.4 m", 1, "UHMWPE braid", 0.4, "winch to last cord joint", "[assumed] spec, not a part number")
        add(arm, "crank arm + coupler (2 links) incl. crank pin Ø3", 1, "steel/alu", 4.0 + 5.0, "crank on S_L horn; coupler to the lever pin on the exit-hinge segment", "[assumed]")
        add(arm, "lock bolt Ø4 steel dowel with spring", 1 if g == "A" else 3, "hardened steel dowel", 3.0, "cap/band shell wall (pocket, bolt housing)", "[assumed]")
        add(arm, "lock cam + housing", 1, "PA-CF", 3.0, "cap/band shell wall (pocket)", "[assumed]")
        if g == "A":
            add(arm, "hard up-stop pad (steel insert Ø6 in the exit hinge lug, propeller bore)", 1, "hardened steel", 0.5, "swinging segment 2 (lug band)", "[assumed] sized for 1.77 N m and 2.1 kN, see note")
        add(arm, "lever pin Ø3 (coupler to the swinging segment)", 1, "hardened steel", 0.5, "swinging segment (exit hinge lug)", "[assumed]")
        n_tail = 3 if g == "A" else 2
        add(arm, f"tail knuckle torsion springs ({'A: joints 7-9' if g == 'A' else 'B: joints 5-6'})", n_tail, "spring steel", 0.4, "tail joints (seat cut in the centre barrel)", "[assumed] 0.5 N m/rad")
        add(arm, "hinge pin retention (E-clip in the ring groove, Ø4 / Ø3 pins, 2 per joint)", 2 * (len(AC.arm_params(g) and range(AC.arm_params(g)["n_seg"])) - fm), "spring steel", 0.1, "pin ends", "[assumed]")
    return P


def solids_spec(acts):
    """Part solids for the body engineer's boolean check: boxes/cylinders in the arm frame (x outward, y across, z up), stowed pose, mm."""
    spec = dict(frame="arm frame: x outward, z up, y across the arm; polar angle phi from the bottom pole; mm; poses are STOWED unless 'leg_end' is given",
                zone="pocket: radius 78.5 to 123.5 mm (45 mm below the slot floor), |y| <= 45, polar angle 25 to 100 deg; parts attach to the cap/band shell wall; rotor A parts below z = -32.8 and rotor B parts below z = +6.0 for r 86 to 125 (rev 5 body check)",
                arms={})
    for g in "AB":
        d = G.DESIGN[g]; lk = G.linkage_for(g)
        pk = LOADS["pocket"][g]
        parts = []
        # servos: shaft axis along y; long side tangent to the sphere at the shaft's polar angle, body centre offset along the tangent (shaft 11.4 mm from the output end, STS)
        for nm, it in pk.items():
            dm = AC.SERVO.get(it["model"], dict(dims=(23.2, 12.1, 25.3)))["dims"]
            if it["model"] == "SCS0009": dm = (23.2, 12.1, 25.3)
            ax = np.array(it["axis"]); phi = math.atan2(ax[0], -ax[1])
            t = np.array([math.cos(phi), math.sin(phi)])
            off = 0.5 * dm[0] - 11.4 if it["model"].startswith("STS") else 0.0
            best = None
            for sgn in (1.0, -1.0):
                c = ax + sgn * off * t
                n_r = np.array([math.sin(phi), -math.cos(phi)])
                cs = np.array([c + a * 0.5 * dm[0] * t + b * 0.5 * dm[1] * n_r for a in (-1, 1) for b in (-1, 1)])
                rr_ = np.hypot(cs[:, 0], cs[:, 1])
                # rev 5: S_L ("low") takes the side of the shaft that puts the body LOWEST (rotor sweep zone limit on z); the others the side with the smaller outer radius (pocket depth)
                rmax = (bool(rr_.min() < 79.5), float(cs[:, 1].max())) if it.get("pick") == "low" else rr_.max()
                if best is None or rmax < best[0]: best = (rmax, c, sgn)
            c = best[1]
            parts.append(dict(id=f"servo_{nm}", model=it["model"], kind="obox", center_xyz_mm=[float(c[0]), float(it["body_y_mm"]), float(c[1])],
                              size_xyz_mm=[dm[0], dm[2], dm[1]], rotation_about_y_deg=-math.degrees(phi), shaft_axis_point_xz_mm=[float(ax[0]), float(ax[1])], mass_g=it["mass_g"],
                              mounted_on="shell wall", note="long side tangent to the sphere; shaft axis along y through shaft_axis_point; W and Lk positions are mine, to confirm with the body engineer"))
        # crank + coupler
        O = lk["O"]; Q0 = lk["Q0"]; P0 = lk["P0"]
        parts.append(dict(id="crank", kind="capsule", from_xyz_mm=[O[0], 0.0, O[1]], to_xyz_mm=[Q0[0], 0.0, Q0[1]], radius_mm=2.5, mounted_on="S_L horn",
                          sweeps_to_leg_end_xyz_mm=[float((O + lk['a'] * np.array([math.cos(math.radians(lk['phi_end'])), math.sin(math.radians(lk['phi_end']))]))[0]), 0.0,
                                                    float((O + lk['a'] * np.array([math.cos(math.radians(lk['phi_end'])), math.sin(math.radians(lk['phi_end']))]))[1])]))
        parts.append(dict(id="coupler", kind="capsule", from_xyz_mm=[Q0[0], 0.0, Q0[1]], to_xyz_mm=[P0[0], 0.0, P0[1]], radius_mm=2.5, mounted_on="crank pin / lever pin on the first swinging segment",
                          note="rev 5: the slit in the slot floor and the lug slot are CUT in rev6_features.py (apply_body_features / features)"))
        # lock bolts: positions from the CAD features (rev6_features.features), extended pose, side by side (+y and -y for B L0)
        for lt in RF.features(g)["info"]["locks"]:
            nm = lt["name"]
            for sd in lt["sides"]:
                b_ = np.array(lt["bolt"]); tip = RF.BOLT_TIP_Y[nm]; ln_ = RF.BOLT_LEN[nm]
                parts.append(dict(id=f"bolt_{nm}{'' if sd > 0 else 'n'}", kind="capsule", from_xyz_mm=[b_[0], sd * tip, b_[1]], to_xyz_mm=[b_[0], sd * (tip + ln_), b_[1]], radius_mm=RF.LOCK_DIA[nm][0] / 2,
                                  retracted_offset_y_mm=sd * RF.BOLT_STROKE[nm], mounted_on="shell wall via bolt housing",
                                  note=f"extended pose; locks hinge {lt['j']} at {lt['rho']:.1f} mm from its pin; sits in a blind bore (Ø{RF.LOCK_DIA[nm][1]}) in segment {lt['j']}; bore positions {[[round(x, 1) for x in bb] for bb in lt['bores']]}"))
        spec["arms"][g] = dict(parts=parts, linkage=dict(a_mm=lk["a"], b_mm=lk["b"], lever_c_mm=lk["c"], crank_axis_xz=[float(O[0]), float(O[1])], lever_pin_stowed_xz=[float(P0[0]), float(P0[1])],
                                                    crank_pin_stowed_xz=[float(Q0[0]), float(Q0[1])], crank_start_deg=lk["phi0"], crank_end_deg=lk["phi_end"]))
        # export STLs of the parts
        os.makedirs(os.path.join(HERE, "stl", "parts"), exist_ok=True)
        for p in parts:
            if p["kind"] == "obox":
                m = trimesh.creation.box(extents=p["size_xyz_mm"])
                R_ = trimesh.transformations.rotation_matrix(math.radians(p["rotation_about_y_deg"]), [0, 1, 0]); m.apply_transform(R_); m.apply_translation(p["center_xyz_mm"])
            else:
                a = np.array(p["from_xyz_mm"]); b = np.array(p["to_xyz_mm"])
                m = trimesh.creation.cylinder(radius=p["radius_mm"], segment=[a, b], sections=24)
            m.export(os.path.join(HERE, "stl", "parts", f"arm_{g}_{p['id']}.stl"))
    # zone containment and overlap check of the pocket boxes by boolean (manifold3d)
    import manifold3d as mf
    r_lo = AC.POCKET["r_floor"] - AC.POCKET["depth_mm"]; r_hi = AC.POCKET["r_floor"] - 2.0
    for g in "AB":
        boxes = [p for p in spec["arms"][g]["parts"] if p["kind"] == "obox"]
        mans = []
        for p in boxes:
            sx, sy, sz = p["size_xyz_mm"]
            m = mf.Manifold.cube([sx, sy, sz], True).rotate([0, p["rotation_about_y_deg"], 0]).translate(p["center_xyz_mm"])
            mans.append(m)
            V = np.array(m.to_mesh().vert_properties)[:, :3]
            r = np.hypot(V[:, 0], V[:, 2]); ph_ = np.degrees(np.arctan2(V[:, 0], -V[:, 2]))
            p["radius_range_mm"] = [float(r.min()), float(r.max())]; p["polar_range_deg"] = [float(ph_.min()), float(ph_.max())]
            p["y_range_mm"] = [float(V[:, 1].min()), float(V[:, 1].max())]
            p["in_zone"] = bool(r.min() >= r_lo and r.max() <= r_hi and ph_.min() >= 25.0 and ph_.max() <= 100.0 and np.abs(V[:, 1]).max() <= 45.0)
            # rotor sweep zones (body engineer): rotor A (cap) parts must be below z = -32.8 and rotor B (band) parts below z = +6.0 wherever r is 86 to 125
            zlim = -32.8 if g == "A" else 6.0
            rin = (np.hypot(V[:, 0], V[:, 2]) >= 86.0) & (np.hypot(V[:, 0], V[:, 2]) <= 125.0)
            p["z_top_mm"] = float(V[:, 2].max()); p["rotor_sweep_limit_z_mm"] = zlim
            p["rotor_sweep_clear"] = bool((V[rin, 2].max() if rin.any() else -1e9) <= zlim)
        ov = {}
        for i in range(len(mans)):
            for j in range(i + 1, len(mans)):
                ov[f"{boxes[i]['id']}~{boxes[j]['id']}"] = float((mans[i] ^ mans[j]).volume())
        spec["arms"][g]["pocket_overlaps_mm3"] = ov
        spec["arms"][g]["pocket_zone"] = dict(r_lo=r_lo, r_hi=r_hi, note="r_hi = slot floor radius minus 2 mm cover wall")
    return spec


def main():
    acts = act_rows()
    json.dump(dict(note="Every actuator instance of the four arms (arms 0 and 2 are group A on the cap, arms 1 and 3 group B on the band). Tags in 'provenance'. "
                        "stall_torque and stall_current at the listed supply; torque-speed line: torque = stall x (V/supply) - (stall/no_load_speed) x speed [calc from the repo table].",
                   units=dict(torque="N m", current="A", speed="rad/s output", mass="g", inertia="kg m2"), actuators=acts), open(os.path.join(HERE, "actuators.json"), "w"), indent=1, default=float)
    P = parts_rows(acts)
    with open(os.path.join(HERE, "parts_list.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(P[0].keys())); w.writeheader(); w.writerows(P)
    spec = solids_spec(acts)
    json.dump(spec, open(os.path.join(HERE, "parts_spec.json"), "w"), indent=1, default=float)
    tot = {}
    for r in P:
        tot[r["arm"]] = tot.get(r["arm"], 0.0) + r["mass_total_g"]
    print("actuators", len(acts), "parts rows", len(P), "mass per arm (segments + drive), g:", {k: round(v, 1) for k, v in tot.items()})


if __name__ == "__main__":
    main()
