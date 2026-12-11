"""M4 support: where is the CG of the CLOSED claw ball relative to the sphere centre, on the planning masses?
The dome side (pack, boards, servos) is heavy; the lower hemisphere is four hollow lunes. If the CG is above the centre the closed ball rests dome-down.
Method: mass-weighted z of CAD COMs (body3 parts_table.json, ball-mode frame, z = 0 at the sphere centre) for the parts that stay; assumed heights for the parts that
move or are new. Validation: the same sum over today's whole list gives today's CG (repo MJCF value -17.9 mm with ballast).
Writes results/m4_cg_closed_ball.json.  Run: PYTHONDONTWRITEBYTECODE=1 python3 m5_cg_closed_ball.py
All heights of new parts are [assumed]; the result is a sign-and-size check, not a CG.
"""
import sys, json, os, math
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
R = "/home/user/cephalo-1/cephalo0/claws/mass/results"
parts = {p["name"]: p for p in json.load(open("/home/user/cephalo-1/cephalo0/body3/out/parts_table.json"))}
m1 = json.load(open(f"{R}/m1_baseline.json"))
m2 = json.load(open(f"{R}/m2_mass_range.json"))
lune = json.load(open(f"{R}/m2_lune_shell.json"))

# validation: today
M = sum(p["mass_g"] for p in parts.values()); Mz = sum(p["mass_g"] * p["com_mm"][2] for p in parts.values())
today_cg_z = Mz / M

KEEP_GROUPS = ["pack_and_bms", "flight_sensor_boards", "structure_fixed", "harness", "rotor_boards_servo_supply", "cg_steering_stage"]
KEEP_NAMES_EYE = ["eye_lens", "eye_camera", "camera_bracket"]
RELOCATE = {"sensor_board": 0.0, "sensor_sleeve": 0.0, "rotor_board_A": 10.0, "rotor_board_B": 10.0, "rotor_board_screws_A": 10.0, "rotor_board_screws_B": 10.0}   # z mm [assumed]: moved into the dome ring

def kept(include_stage):
    m = z = 0.0
    for g in KEEP_GROUPS:
        if g == "cg_steering_stage" and not include_stage: continue
        for n, mass in m1["group_items"][g]:
            zz = RELOCATE.get(n, parts[n]["com_mm"][2])
            m += mass; z += mass * zz
    for n in KEEP_NAMES_EYE:
        m += parts[n]["mass_g"]; z += parts[n]["mass_g"] * parts[n]["com_mm"][2]
    return m, z

# thin-shell centroid of a closed lune (curved skin, top quarter disc, two quarter-disc side faces), lower hemisphere, R = 150 [calc]
Rr = lune["R_mm"]
A_c, A_t, A_s = lune["areas_mm2"]["curved"], lune["areas_mm2"]["top_quarter_disc"], lune["areas_mm2"]["side_quarter_disc_each"]
z_curved = -Rr / 2.0                      # hemispherical skin centroid
z_side = -4 * Rr / (3 * math.pi)          # quarter disc centroid below the diameter
z_claw_shell = (A_c * z_curved + A_t * 0.0 + 2 * A_s * z_side) / (A_c + A_t + 2 * A_s)

rows = {r["item"]: r for r in m2["rows"]}
def addmass(s, key_sub):
    return sum(r[s] for r in m2["rows"] if r["action"] == "added" and key_sub in r["item"])

out = dict(today_cg_z_mm_from_CAD_list_raw=today_cg_z, validation_gap_mm=today_cg_z - (-17.874), validation_note="my sum of parts_table COMs gives -30.0 mm for today vs -17.9 mm in the repo robot CAD list; cause not found (probably the rev5 arm-lump COMs in parts_table versus the rev 6.1 arm models); treat every CG below as +-15 mm", drawn_only_today_cg_z_mm=-17.98, repo_MJCF_today_cg_z_mm=-17.874, repo_note="body3 MJCF ball-mode CG z -17.874 mm incl. 24 g ballast and masses x1.05 [repo]; the raw CAD sum here has no ballast",
           claw_shell_centroid_z_mm=z_claw_shell, z_assumptions_mm=dict(relocated_boards=RELOCATE, tip_pads=-145.0, leg_mechanism_case_a=0.0, leg_mechanism_case_b=-60.0, dome_base=0.0),
           cases={})
for s in ("low", "planned", "high"):
    stage = s != "low"
    mk, zk = kept(stage)
    m_claw = addmass(s, "claws")
    pad_each = 10.0 if s == "planned" else 0.0
    m_pads = 4 * pad_each
    m_claw_shell = m_claw - m_pads
    m_base = addmass(s, "dome base")
    m_mech = sum(r[s] for r in m2["rows"] if r["action"] == "added" and "claws" not in r["item"] and "dome base" not in r["item"])    # servos, locks, links, joints, wiring
    for case, zmech in (("a: leg servos/links at the rim (z 0)", 0.0), ("b: leg servos/links in the lower hemisphere (z -60)", -60.0)):
        Mt = mk + m_claw + m_base + m_mech
        Zt = zk + m_claw_shell * z_claw_shell + m_pads * (-145.0) + m_base * 0.0 + m_mech * zmech
        cg = Zt / Mt
        # ballast at z_b = -100 mm [assumed] needed to bring the CG to today's -17.9 mm
        zb, target = -100.0, -17.874
        mb = (Zt - target * Mt) / (target - zb) if cg > target else 0.0
        out["cases"][f"{s} | {case}"] = dict(raw_mass_g=Mt, cg_z_mm=cg, dome_side_mass_g=Mt - m_claw, lunes_mass_g=m_claw, ballast_to_reach_minus17p9_g_at_z_minus100=mb,
                                           sign="above the sphere centre: the closed ball is statically unstable claws-down" if cg > 0 else "below the centre: claws-down is the stable rest")
json.dump(out, open(f"{R}/m4_cg_closed_ball.json", "w"), indent=1)
print(f"today CAD raw CG z {today_cg_z:.1f} mm (repo MJCF with ballast and margin -17.9); claw shell centroid z {z_claw_shell:.1f} mm")
for k, v in out["cases"].items():
    print(f"{k:60s} CG z {v['cg_z_mm']:+7.1f} mm  dome side {v['dome_side_mass_g']:.0f} g, lunes {v['lunes_mass_g']:.0f} g, ballast for -17.9: {v['ballast_to_reach_minus17p9_g_at_z_minus100']:.0f} g")
