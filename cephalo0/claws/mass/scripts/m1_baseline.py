"""M1: mass table of today's Cephalo-0 (body3 mass list) by group.
Reads (read only): cephalo0/body3/out/parts_table.json (284 parts and lumps, the CAD mass list of body3),
                   cephalo0/body3/out/body_mass_loop.json (raw 5140.077 g, margin 1.05, ballast 24.0 g, closed loop 5.421 kg),
                   cephalo0/arms/actuators.json (servo models and masses).
Writes: results/m1_baseline.json
Tags: [CAD] body3 solids x density, [repo] file read, [assumed] none here (grouping is my choice, labelled).
Run: PYTHONDONTWRITEBYTECODE=1 python3 m1_baseline.py
"""
import sys, json, os, re
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"

ROOT = "/home/user/cephalo-1/cephalo0"
OUT = os.path.join(ROOT, "claws/mass/results")
parts = json.load(open(f"{ROOT}/body3/out/parts_table.json"))
loop = json.load(open(f"{ROOT}/body3/out/body_mass_loop.json"))
acts = json.load(open(f"{ROOT}/arms/actuators.json"))["actuators"]

def group_of(p):
    n = p["name"]
    # arm servos (lumps)
    if re.match(r"arm\d_servo_", n):
        return "arm_servos"
    # arm structure
    if re.match(r"arm\d_segment_", n):
        return "arm_segments_blade"
    if re.match(r"arm\d_(winch_spool_and_cord|stop_pad_and_lever_pin|lever_pin|torsion_springs_and_E_clips)", n):
        return "arm_cord_springs_pads"
    if re.match(r"arm\d_crank_and_coupler_links", n):
        return "couplers_and_slip_rings"
    if re.match(r"arm\d_", n):
        return "arm_lock_hardware"          # bolts, housings, doublers, straps, torque tubes, horns
    # rotors
    if n in ("shell_cap", "seam_cap_rim", "hub_plate_A", "hub_boss_A", "pole_disc_A", "ribs_and_pads_A", "fasteners_A") or n.startswith("spoke_A") or n.startswith("snap_cover_A"):
        return "rotor_A_cap"
    if n in ("shell_band", "seam_band_lower_rim", "seam_band_upper_rim", "hub_plate_B", "hub_boss_B", "band_ring_B", "ribs_and_pads_B", "fasteners_B") or n.startswith("spoke_B"):
        return "rotor_B_band"
    # drive motors (bell, stator, sleeve, encoder, bearings, preload)
    if re.match(r"(motor_|stator_sleeve_|encoder_|bearing_|preload_)", n):
        return "drive_motors_and_bearings"
    if n.startswith("rotor_board_"):
        return "rotor_boards_servo_supply"
    if re.match(r"(esc_|holdup_cap_)", n):
        return "esc_boards"
    if n in ("pack", "bms"):
        return "pack_and_bms"
    if re.match(r"(x_|y_|tray|servo_X|servo_Y|crank_X|crank_Y|pack_lock_and_cranks)", n):
        return "cg_steering_stage"
    if n in ("flight_controller", "radio_compute", "power_board", "sensor_board", "sensor_sleeve") or n.startswith("av_rib"):
        return "flight_sensor_boards"
    if n in ("eye_lens", "eye_camera", "camera_bracket", "mast"):
        return "eye_and_mast"
    if re.match(r"(park_|seam_lug|seam_bush|seam_bracket|seam_pin|seam_servo|seam_horn|drum_flange_B)", n):
        return "park_lock_hardware"
    if n.startswith("drum_sleeve") or n.startswith("brush_carrier"):
        return "couplers_and_slip_rings"
    if n == "harness_and_connectors":
        return "harness"
    if n in ("shell_upper", "seam_upper_lower_rim", "deck", "ribs_and_pads_F", "fasteners_fixed") or n.startswith("ballast_"):
        return "structure_fixed"
    if n == "pack_lock_and_cranks":
        return "cg_steering_stage"
    return "UNASSIGNED"

SRC = {
    "rotor_A_cap": "body3/out/parts_table.json (shell_cap, seam rim, hub plate/boss, spokes, pole disc, ribs/pads A, fasteners A, snap covers)",
    "rotor_B_band": "body3/out/parts_table.json (shell_band, seam rims, hub plate/boss, spokes, band ring, ribs/pads B, fasteners B)",
    "arm_segments_blade": "body3/out/parts_table.json (arm*_segment_*, rev5 lens-plate segment lumps, 'propeller')",
    "arm_servos": "body3/out/parts_table.json arm*_servo_S_L (STS3250 74.5 g), _W (STS3215 55 g), _Lk (SCS0009 14 g); arms/actuators.json",
    "arm_lock_hardware": "body3/out/parts_table.json (arm*_bush/housing/cam/doubler/strap/torque tube/horn/levers/links, rev 6.1)",
    "arm_cord_springs_pads": "body3/out/parts_table.json (arm*_winch_spool_and_cord, stop pad, lever pin, torsion springs, E-clips lumps)",
    "drive_motors_and_bearings": "body3/out/parts_table.json (motor_*_bell/stator [web RO80 352 g], stator sleeves, encoders, bearings 61806, preload)",
    "rotor_boards_servo_supply": "body3/out/parts_table.json rotor_board_A/B (30 g each [assumed]) + screws; electronics/design2 power2 s7",
    "esc_boards": "body3/out/parts_table.json esc_A/B 35 g [assumed], esc housings, plates, hold-up caps",
    "pack_and_bms": "body3/out/parts_table.json pack 531 g (body_spec.json pack: 8S 2.7 Ah, 79.92 Wh, scaled from a 590 g 6S listing [web]), bms 20 g [assumed]",
    "cg_steering_stage": "body3/out/parts_table.json (X'/Y' rods, carriage, tray, bushes, 2 x STS3215, cranks, pack lock lump)",
    "flight_sensor_boards": "body3/out/parts_table.json flight_controller 12 g, radio_compute 25 g, power_board 45 g, sensor_board 8 g (+sleeve), av ribs; masses [assumed]",
    "eye_and_mast": "body3/out/parts_table.json eye_lens, eye_camera 10 g, camera bracket, mast (Al tube OD 30 / ID 24)",
    "park_lock_hardware": "body3/out/parts_table.json park_* (B pin, bush, bracket, servo, horn), seam_* (2 units), drum_flange_B; body3/park_spec.json",
    "couplers_and_slip_rings": "body3/out/parts_table.json drum_sleeve_A/B, brush_carrier_A/B (slip rings [assumed] 35 g / 25 g) + arm*_crank_and_coupler_links lumps (9 g each)",
    "harness": "body3/out/parts_table.json harness_and_connectors (70 g lump, not drawn)",
    "structure_fixed": "body3/out/parts_table.json shell_upper, seam rim, deck, ribs/pads F lump 40 g, fasteners lump 25 g, CG ballast cups and fill",
}

groups = {}
for p in parts:
    g = group_of(p)
    d = groups.setdefault(g, dict(mass_g=0.0, n=0, items=[]))
    d["mass_g"] += p["mass_g"]; d["n"] += 1
    d["items"].append((p["name"], p["mass_g"]))
assert "UNASSIGNED" not in groups, [i for i in groups.get("UNASSIGNED", {}).get("items", [])]

raw = sum(p["mass_g"] for p in parts)
assert abs(raw - loop["mass_raw_kg"] * 1e3) < 0.1, (raw, loop["mass_raw_kg"])

# servo check against arms/actuators.json
srv = {}
for a in acts:
    srv.setdefault(a["model"], dict(mass_g=a["mass_g"], n=0))["n"] += 1
srv_mass = sum(v["mass_g"] * v["n"] for v in srv.values())
assert abs(srv_mass - groups["arm_servos"]["mass_g"]) < 0.01, (srv_mass, groups["arm_servos"]["mass_g"])

out = dict(
    note="Raw CAD mass list of body3 grouped. Sum of groups equals the raw 5140.077 g of body3/out/body_mass_loop.json. Closed-loop mass 5.421 kg = raw x 1.05 margin + 24.0 g ballast [repo].",
    raw_total_g=raw,
    margin=loop["margin"], margin_basis="[assumed in body3] 5 % for what is not drawn",
    ballast_g=loop["ballast_g"], ballast_note="24.0 g on rotor A at r 0.32 m for the flight spin-momentum balance [repo]; not part of the raw list",
    closed_loop_mass_kg=loop["mass_kg"],
    check_raw_x_margin_plus_ballast_kg=(raw * loop["margin"] + loop["ballast_g"]) / 1e3,
    servo_models_in_robot=srv,
    groups={g: dict(mass_g=round(v["mass_g"], 2), n_parts=v["n"], pct_of_raw=round(100 * v["mass_g"] / raw, 1), source=SRC[g]) for g, v in sorted(groups.items(), key=lambda kv: -kv[1]["mass_g"])},
    group_items={g: v["items"] for g, v in groups.items()},
    provenance="[CAD] CAD solids x density and bought-part masses in body3 (bought masses mostly [assumed] or [web] there, see each file); grouping is mine; sums checked against body_mass_loop.json",
)
json.dump(out, open(f"{OUT}/m1_baseline.json", "w"), indent=1)
print(f"raw {raw:.2f} g; x1.05 + ballast = {out['check_raw_x_margin_plus_ballast_kg']:.4f} kg (repo 5.4211)")
for g, v in out["groups"].items():
    print(f"{g:28s} {v['mass_g']:8.1f} g  {v['pct_of_raw']:5.1f} %  n={v['n_parts']}")
