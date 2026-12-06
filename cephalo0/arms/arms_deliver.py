"""Writes the interface files: actuators.json, parts_list.csv, parts_spec.json (+ stl/parts/*.stl).  python3 arms_deliver.py
Every number carries a tag: [CAD] [calc] [repo] [datasheet] [recall] [assumed] [sim]."""
import os, sys, json, math, csv
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np, trimesh
import arms_common as AC, arms_cad as CD, mjcf_gen as G, arms_linkage as LK

SIM = json.load(open(os.path.join(HERE, "sim_results.json")))
LOADS = json.load(open(os.path.join(HERE, "loads.json")))
ARM_GROUP = {0: "A", 1: "B", 2: "A", 3: "B"}
MOUNT = {"A": "cap shell wall (pocket, polar angle 25 to 100 deg from the bottom pole)", "B": "band shell wall (pocket, polar angle 25 to 100 deg from the bottom pole)"}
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
        cord_travel = {"A": 45.0, "B": 27.0}[g]                     # mm of cord travel needed [calc] (A leg 42.5 + margin; B prop 22.6 + margin)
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
            role=f"leg-exit swing hinge (joint {jl}), crank-rocker toggle: crank radius {lk['a']:.2f} mm, coupler {lk['b']:.1f} mm, lever pin {lk['c']:.0f} mm from the hinge pin",
            supply_V=12.0, stall_torque_Nm=s["stall"], stall_current_A=s["I_stall"], no_load_speed_rad_s=s["w_nl"], no_load_current_A=s["I_nl"],
            gear_ratio=RATIO, gear_efficiency=EFF, rotor_inertia_kg_m2=AC.J_ROTOR, output_inertia_kg_m2=AC.J_ROTOR * RATIO ** 2,
            position_resolution_deg=360.0 / RES_COUNTS, backlash_deg=s["backlash_deg"],
            transmission=f"crank-rocker; crank sweep {sweep:.1f} deg for a hinge swing of {abs(G.leg_swing(g)):.1f} deg; hinge torque per crank torque 1.02 (middle) to 8 (ends)",
            crank_axis_xz_mm=[float(lk["O"][0]), float(lk["O"][1])], crank_start_deg=lk["phi0"], crank_end_deg=lk["phi_end"], travel=f"{lk['phi0']:.1f} to {lk['phi_end']:.1f} deg crank (dead centre at both ends)",
            lock_sense="servo position and load on the bus; at the leg end the crank sits on its over-centre stop (3 deg past dead centre), servo can be unpowered (sim: sag 0.5 mm at W/4, group B)",
            bus=f"arm{arm}_bus", bus_id=3 * arm + 2,
            provenance=SERVO_SRC["STS3250"]))
        # lock selector
        k = dict(mass=14.0, stall=0.23, I_stall=0.9, I_nl=0.1, w_nl=10.5, backlash_deg=1.0)
        if g == "A":
            lock_desc = "cam drives lock bolt L2 (prop-exit swing hinge, joint 2): extended in ball and leg mode, retracted during deployment, extended again at the propeller stop"
            sw = 90.0
        else:
            lock_desc = "cam drives two bolts: L0 (body hinge, joint 0, extended in ball and propeller mode) and L1 (prop-exit swing hinge, joint 1); positions: both out / L1 retracted / both retracted"
            sw = 180.0
        rows.append(dict(
            id=f"arm{arm}_LK", model="SCS0009", mass_g=k["mass"], arm=arm, group=g, joint=[jp] if g == "A" else [0, 1],
            role=lock_desc,
            supply_V=6.0, stall_torque_Nm=k["stall"], stall_current_A=k["I_stall"], no_load_speed_rad_s=k["w_nl"], no_load_current_A=k["I_nl"],
            gear_ratio=None, gear_efficiency=None, rotor_inertia_kg_m2=None, output_inertia_kg_m2=None,
            position_resolution_deg=360.0 / RES_COUNTS, backlash_deg=k["backlash_deg"],
            transmission=f"cam sweep {sw:.0f} deg, bolt stroke {G.BOLT_STROKE:.0f} mm; self-locking by a cam rise angle under 8 deg [assumed], bolt load goes into the cam housing, not the servo",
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
        add(arm, "crank arm + coupler (2 links) incl. 2 x Ø3 pins", 1, "steel/alu", 4.0 + 5.0, "crank on S_L horn; lever pin on first swinging segment", "[assumed]")
        add(arm, "lock bolt Ø3 or Ø4 with bush and spring", 2 if g == "B" else 1, "hardened steel dowel", 3.0, "cap/band shell wall (pocket)", "[assumed]")
        add(arm, "lock cam + housing", 1, "PA-CF", 3.0, "cap/band shell wall (pocket)", "[assumed]")
        add(arm, "lock jaw lug (printed tooth, reinforced)", 2 if g == "B" else 2, "PA-CF", 0.8, "swinging segment", "[assumed]")
        add(arm, "tail knuckle torsion springs (A: joints 7-9, B: joints 5-6)", 3 if g == "A" else 2, "spring steel", 0.4, "tail joints", "[assumed] 0.5 N m/rad")
        add(arm, "hinge pin Ø4 / Ø3 dowel retention (circlip or press)", 1, "hardened steel", 0.0, "see note section on pin retention", "[assumed]")
    return P


def solids_spec(acts):
    """Part solids for the body engineer's boolean check: boxes/cylinders in the arm frame (x outward, y across, z up), stowed pose, mm."""
    spec = dict(frame="arm frame: x outward, z up, y across the arm; polar angle phi from the bottom pole; mm; poses are STOWED unless 'leg_end' is given",
                zone="pocket: radius 78.5 to 123.5 mm (45 mm below the slot floor), |y| <= 45, polar angle 25 to 100 deg; parts attach to the cap/band shell wall",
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
                rmax = np.hypot(cs[:, 0], cs[:, 1]).max()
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
                          note="the coupler needs a slit in the slot floor and a slot through the segment lug; neither is cut in the CAD yet"))
        # lock bolts and jaws
        pins = AC.pins(g); ph = AC.C.joint_phis(AC.arm_params(g))
        if g == "A":
            lts = [("L2", 2, 14.0, 1.5, False)]
        else:
            lts = [("L0", 0, 24.0, 2.0, True), ("L1", 1, 14.0, 1.5, False)]
        for nm, j, rho, br, along in lts:
            vec = np.array([math.cos(math.radians(ph[j])), math.sin(math.radians(ph[j]))]) if along else np.array([-math.sin(math.radians(ph[j])), math.cos(math.radians(ph[j]))])
            b = pins[j] + rho * vec
            parts.append(dict(id=f"bolt_{nm}", kind="capsule", from_xyz_mm=[b[0], G.BOLT_TIP_Y, b[1]], to_xyz_mm=[b[0], G.BOLT_TIP_Y + 24.0, b[1]], radius_mm=br,
                              retracted_offset_y_mm=G.BOLT_STROKE, mounted_on="shell wall via bolt housing", note=f"extended pose; locks hinge {j} at {rho:.0f} mm from its pin; engages the jaw lug on segment {j}"))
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
