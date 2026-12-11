"""M2b: mass of the no-flight claw tetrapod: what goes away, what stays, what is added; low / planned / high.
Inputs (read only): results/m1_baseline.json (today's groups, from body3 parts list), results/m2_lune_shell.json (claw shell mass),
                    cephalo0/arms/actuators.json (servo masses), joint-study/sim/servos.py values copied below with provenance.
Writes results/m2_mass_range.json.  Run: PYTHONDONTWRITEBYTECODE=1 python3 m2_mass_range.py
This is accounting, not a design: every added item is a planning number, tagged [assumed] with its basis.
"""
import sys, json, os
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"

R = "/home/user/cephalo-1/cephalo0/claws/mass/results"
m1 = json.load(open(f"{R}/m1_baseline.json"))
lune = json.load(open(f"{R}/m2_lune_shell.json"))
G = {k: v["mass_g"] for k, v in m1["groups"].items()}
items = {g: dict(m1["group_items"][g]) for g in m1["group_items"]}      # name -> mass

# --- servo masses [repo joint-study/sim/servos.py and cephalo0/arms/actuators.json] ---
SERVO = {"STS3215": 55.0, "STS3250": 74.5, "SCS0009": 14.0, "STS3032": 20.0}

# --- claw shell masses from m2_lune_shell.json ---
claw_12 = lune["shell_by_wall"]["1.2"]["shell_closed_g"]
claw_20 = lune["shell_by_wall"]["2.0"]["shell_closed_g"]
claw_20_inf5 = lune["infill_sensitivity_2mm"]["0.05"]["mass_each_g"]

SCEN = ["low", "planned", "high"]
rows = []          # dict(item, action, low, planned, high, prov, depends)

def row(item, action, low, planned, high, prov, depends="", today=None):
    # today_g: mass of this item in today's robot (body3 list); added rows have 0 today
    if today is None:
        today = 0.0 if action == "added" else max(low, planned, high)
    rows.append(dict(item=item, action=action, today_g=round(today, 1), low=round(low, 1), planned=round(planned, 1), high=round(high, 1), prov=prov, depends=depends))

# ---------------------------------------------------------------- stays (same in all three, except where marked)
row("pack 8S 2.7 Ah (79.9 Wh)", "stays", G["pack_and_bms"] - items["pack_and_bms"]["bms"], G["pack_and_bms"] - items["pack_and_bms"]["bms"], G["pack_and_bms"] - items["pack_and_bms"]["bms"],
    "[CAD] body3 pack 531 g, scaled from a 590 g 6S listing [web]", "pack size; a smaller pack is not studied (runtime is set by servo holding, section M3)")
row("BMS board", "stays", items["pack_and_bms"]["bms"], items["pack_and_bms"]["bms"], items["pack_and_bms"]["bms"], "[CAD] body3 bms 20 g [assumed there]")
fs = G["flight_sensor_boards"]
row("controller board, radio/compute, power board, sensor board, IMU boards, ribs", "stays", fs, fs, fs,
    "[CAD] body3: flight_controller 12 + radio_compute 25 + power_board 45 + sensor_board 8 + sleeve + 3 ribs (masses [assumed] there)")
eye = sum(items["eye_and_mast"][k] for k in ("eye_lens", "eye_camera", "camera_bracket"))
row("eye (lens, camera, bracket)", "stays", eye, eye, eye, "[CAD] body3 eye_lens 4.94 + eye_camera 10 + camera_bracket 1.65")
up = items["structure_fixed"]["shell_upper"] + items["structure_fixed"]["seam_upper_lower_rim"]
row("upper dome shell (1.2 mm PETG, eye pocket) and its seam rim", "stays", up, up, up, "[CAD] body3 shell_upper 241.54 + seam_upper_lower_rim 8.36",
    "the dome now ends in a flat base at the equator; seam trim differs a little [assumed no change]")
row("deck (2 mm Al disc r 68, outriggers)", "stays", items["structure_fixed"]["deck"], items["structure_fixed"]["deck"], items["structure_fixed"]["deck"], "[CAD] body3 deck 74.69", "becomes the core of the dome base")
row("fixed-body ribs and pads lump + fasteners lump", "stays", items["structure_fixed"]["ribs_and_pads_F"] + items["structure_fixed"]["fasteners_fixed"],
    items["structure_fixed"]["ribs_and_pads_F"] + items["structure_fixed"]["fasteners_fixed"], items["structure_fixed"]["ribs_and_pads_F"] + items["structure_fixed"]["fasteners_fixed"],
    "[CAD] body3 lumps 40 + 25 (not drawn)")
bal = sum(v for k, v in items["structure_fixed"].items() if k.startswith("ballast_"))
row("CG trim cups and steel fill", "stays", bal, bal, bal, "[CAD] body3 ballast_cup/fill x2", "CG of the new layout is not known; re-trim")
rb = G["rotor_boards_servo_supply"]
row("two rotor boards (12 V servo supply and bus, 4 servo buses)", "stays (re-used as servo supply)", rb, rb, rb,
    "[CAD] body3 rotor_board_A/B 30 g each [assumed there] + screws", "stand-alone, no rotor, no ring input (see M3 list)")
stage = G["cg_steering_stage"]
row("CG steering stage (X'/Y' rods, carriage, tray, 2 x STS3215)", "optional", 0.0, stage, stage,
    "[CAD] body3 stage 323.5 g incl. 2 x 55 g servos, rods, tray, cranks, pack lock lump", "kept only if the closed ball must roll by moving its own CG: Forest to decide (question Q1). Low = removed")
row("wiring harness lump (today)", "stays", G["harness"], G["harness"], G["harness"], "[CAD] body3 harness_and_connectors 70 g lump (includes slip-ring and motor-phase leads that go away; kept as the base)")

# ---------------------------------------------------------------- goes away
away = [
    ("rotor A cap structure (shell 1.2 mm with slots, hub, spokes, pole disc, ribs, fasteners)", "rotor_A_cap", "replaced by the claws"),
    ("rotor B band structure (shell, hub, spokes, ring, ribs, fasteners)", "rotor_B_band", "replaced by the claws"),
    ("arm blade segments (4 x lens-plate segment lumps, propeller grade)", "arm_segments_blade", "no blades"),
    ("arm servos (4 x STS3250 74.5, 4 x STS3215 55, 4 x SCS0009 14)", "arm_servos", "re-bought as 3 per leg below (could be re-used: same models)"),
    ("arm lock hardware (bolts, housings, doublers, CFRP straps, torque tubes)", "arm_lock_hardware", "no propeller / stow bolts"),
    ("arm cord, winch spool, springs, stop pads", "arm_cord_springs_pads", "no cord-driven curl"),
    ("two drive motors with bearings, encoders, stator sleeves (2 x RO80 class 352 g)", "drive_motors_and_bearings", "no rotors"),
    ("two ESC boards, housings, plates, hold-up caps", "esc_boards", "no rotors"),
    ("slip rings (drum + brush, 2 pairs) and arm crank/coupler links", "couplers_and_slip_rings", "no rotor, no coupler"),
    ("park / lock hardware (B pin, 2 seam pins, servos, bushes, flange)", "park_lock_hardware", "no rotors to park"),
]
for name, g, why in away:
    row(name, "goes away", 0, 0, 0, f"[CAD] body3 group {g} = {G[g]:.1f} g removed", why, today=G[g])
mast = items["eye_and_mast"]["mast"]
row("mast (Al tube OD 30 / ID 24, rotor axis)", "goes away", 0, 0, 0, f"[CAD] body3 mast {mast:.1f} g removed", "its job (wire bore, sensor-board holder) is taken by the dome base; a short stub may be kept [assumed not]", today=mast)
removed_total = sum(G[g] for _, g, _ in away) + mast

# ---------------------------------------------------------------- added
# 1. claws
tip_pad = 10.0   # g each [assumed]: rubber / TPU contact pad or small solid tip plug
row("4 claws: hollow 90 deg lunes, R 150, closed shell", "added",
    4 * claw_12, 4 * claw_20 + 4 * tip_pad, 4 * claw_20_inf5,
    f"[calc] manifold3d: {claw_12:.1f} g (1.2 mm wall, today's wall [repo]) / {claw_20:.1f} g (2 mm [assumed]) / {claw_20_inf5:.1f} g (2 mm + 5 % infill) each, PETG 1.27 [repo]; planned adds a 10 g tip pad [assumed] each",
    "wall thickness and infill; solid lunes would be 2243 g EACH (negative result)")
# 2. servos
row("leg servos", "added", 8 * SERVO["STS3215"], 12 * SERVO["STS3215"], 12 * SERVO["STS3250"],
    "[repo] STS3215 55 g (2.94 N m stall at 12 V); STS3250 74.5 g (4.90 N m); low = 2 per leg, planned = 3 per leg [assumed brief], high = 3 STS3250 per leg",
    "servos per leg (geometry agent) and joint torque: at 1 N m an STS3215 is at 102 % of the repo's continuous figure stall/3 = 0.98 N m; at 2 N m it needs the STS3250 and is still above its 1.63")
# 3. locks
row("claw locks: 1 SCS0009 (6 V) per claw + latch hardware", "added", 4 * SERVO["SCS0009"], 4 * (SERVO["SCS0009"] + 6.0), 4 * (SERVO["SCS0009"] + 14.0),
    "[repo] SCS0009 14 g, 0.23 N m; latch hardware 0 / 6 / 14 g each [assumed]", "how the closed ball keeps four lunes shut and what pops them out (question Q2); this row has no drive of its own: the leg servos pop the claws out")
# 4. links
link = {"low": 35.0, "planned": 70.0, "high": 110.0}
row("leg links (thigh + shank per leg, 4 legs)", "added", 4 * link["low"], 4 * link["planned"], 4 * link["high"],
    "[assumed] per leg 250 / 300 / 400 mm of tube at 0.14 / 0.22 / 0.27 g/mm (CFRP-or-thin-Al / 20 x 10 x 1.5 Al tube / heavier Al) = 35 / 66 (70 used) / 108 (110 used) g",
    "leg length and tube section: the geometry agent chooses; reach is not checked here")
# 5. joints
jh = {"low": 8.0, "planned": 12.0, "high": 18.0}
row("joint hardware (servo bracket, horn, output bearing, screws) per servo", "added", 8 * jh["low"], 12 * jh["planned"], 12 * jh["high"],
    "[assumed] 8 / 12 / 18 g per servo joint", "number of joints; bracket stiffness")
# 6. dome base
row("dome base: rim spider / plate that carries the 4 hip servos out to r 150", "added", 0.0, 75.0, 180.0,
    "[assumed] 0 (deck only) / 75 g (4 Al outriggers + rim ring + servo plates) / 180 g (full 2 mm PETG disc R 150: pi 150^2 x 2 mm x 1.27 g/cm3 = 180 g [calc])", "how the legs attach at the rim")
# 7. wiring
row("added leg wiring (3-wire servo bus + connectors, 4 legs)", "added", 4 * 6.0, 4 * 10.0, 4 * 20.0,
    "[assumed] 6 / 10 / 20 g per leg", "number of joints crossed, flex cable choice")

# ---------------------------------------------------------------- totals
tot = {s: sum(r[s] for r in rows) for s in SCEN}
kept = {s: sum(r[s] for r in rows if r["action"].startswith("stays") or r["action"] == "optional") for s in SCEN}
added = {s: sum(r[s] for r in rows if r["action"] == "added") for s in SCEN}
margin = {"low": 1.05, "planned": 1.05, "high": 1.08}      # 1.05 = body3 margin [repo]; 1.08 = flight study coarse-list margin [repo, quoted in body3 mass loop]
total_margin = {s: tot[s] * margin[s] for s in SCEN}

today_raw = m1["raw_total_g"]
check_today = sum(v["mass_g"] for v in m1["groups"].values())

# sensitivity of the planned total (raw x 1.05) to single choices
base = tot["planned"] * margin["planned"]
def d(delta_raw): return delta_raw * margin["planned"]
sens = {
    "CG steering stage removed": -d(stage),
    "3 STS3250 per leg instead of 3 STS3215": d(12 * (SERVO["STS3250"] - SERVO["STS3215"])),
    "2 servos per leg instead of 3 (STS3215)": -d(4 * SERVO["STS3215"] + 4 * jh["planned"]),
    "claw wall 1.2 mm instead of 2 mm": d(4 * (claw_12 - claw_20)),
    "claw wall 2.5 mm instead of 2 mm": d(4 * (lune["shell_by_wall"]["2.5"]["shell_closed_g"] - claw_20)),
    "claw 2 mm + 5 % infill": d(4 * (claw_20_inf5 - claw_20)),
    "claw 2 mm + 10 % infill": d(4 * (lune["infill_sensitivity_2mm"]["0.10"]["mass_each_g"] - claw_20)),
    "leg links 110 g/leg instead of 70": d(4 * (110 - 70)),
    "dome base full 2 mm PETG disc (180 g) instead of 75 g": d(105),
    "margin 1.08 instead of 1.05": tot["planned"] * 0.03,
}

out = dict(
    note="Mass accounting of the no-flight claw tetrapod (ball closed -> four lower lunes pop out on legs). Raw = sum of rows. Margin factor as in body3 (1.05 on drawn masses [repo]); high uses 1.08 [repo, flight study margin on a coarse list]. No flight ballast.",
    today=dict(raw_g=today_raw, sum_of_rows_today_g=sum(r["today_g"] for r in rows), closed_loop_kg=m1["closed_loop_mass_kg"], check_sum_groups_g=check_today),
    rows=rows,
    removed_total_g=removed_total,
    kept_total_g=kept,
    added_total_g=added,
    raw_total_g=tot,
    margin=margin,
    total_with_margin_g=total_margin,
    change_vs_today_closed_loop_pct={s: 100 * (total_margin[s] / 1e3 / m1["closed_loop_mass_kg"] - 1) for s in SCEN},
    foot_load_N_each_static={s: total_margin[s] / 1e3 * 9.81 / 4 for s in SCEN},
    foot_load_today_N=m1["closed_loop_mass_kg"] * 9.81 / 4,
    sensitivity_of_planned_g=sens,
    scenarios=dict(
        low="2 servos per leg (8 STS3215); 1.2 mm closed lunes; light links; no CG stage; no dome base beyond the deck",
        planned="3 STS3215 per leg [brief]; 2 mm closed lunes + 10 g pad; CG stage kept; 75 g dome spider",
        high="3 STS3250 per leg; 2 mm lunes + 5 % infill; heavy links; full disc dome base; margin 1.08",
    ),
    provenance="[CAD]/[repo] for what stays or goes (body3 list); [calc] claw shells; [assumed] every added row other than servo masses",
)
json.dump(out, open(f"{R}/m2_mass_range.json", "w"), indent=1)

print(f"today raw {today_raw:.1f} g; removed {removed_total:.1f} g; check groups sum {check_today:.1f}")
for r in rows:
    print(f"{r['action']:34s} {r['today_g']:8.1f} | {r['low']:8.1f} {r['planned']:8.1f} {r['high']:8.1f}  {r['item'][:60]}")
print("kept", {k: round(v, 1) for k, v in kept.items()}, "added", {k: round(v, 1) for k, v in added.items()})
print("raw", {k: round(v, 1) for k, v in tot.items()}, "with margin", {k: round(v, 1) for k, v in total_margin.items()})
print("vs today %", {k: round(v, 1) for k, v in out["change_vs_today_closed_loop_pct"].items()})
for k, v in sens.items(): print(f"  {v:+8.1f} g  {k}")
