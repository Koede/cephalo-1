"""Cephalo-0 body3: writes park_spec.json, the park mechanism specification for electronics, firmware and physics.
python3 park_spec.py     (after body_calcs.py and body_physics.py; reads out/calcs.json, out/physics.json, pose_sense.json)
Every number carries a tag in its own "prov" field.  Units: mm, g, s, N, N m, deg unless the key says otherwise.
"""
import os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import park_parts as PP

OUT = os.path.join(HERE, "out")
def J(path):
    return json.load(open(path)) if os.path.exists(path) else {}

def main():
    calcs, phys, loop = J(os.path.join(OUT, "calcs.json")), J(os.path.join(OUT, "physics.json")), J(os.path.join(OUT, "body_mass_loop.json"))
    Z = PP.SEAM_Z
    chain = calcs.get("park_chain", {})
    v3 = chain.get("v3 tapered pin and bush (design of record)", {})
    old = chain.get("body2 match-drilled flat pin (reference)", {})
    pin = calcs.get("park_pin", {})
    t4 = pin.get("T4", {})
    servo = {s["pin"]: s for s in calcs.get("park_servo", [])}
    spec = dict(
        file="park_spec.json", version=3, model="Cephalo-0 body3 park mechanism",
        tags="[CAD] solids, [calc] computed here, [repo] repo file, [web] search text only, [recall] unverified memory, [assumed] chosen here, [sim] MuJoCo run (body_physics.py)",
        concept="Two bistable servo-driven pins with a tapered nose and a hardened bush. Parking B: one pin on the fixed body goes up into a bush in the B drum flange. Parking A: B is pinned first, then two seam pins on rotor B go down into two lugs on rotor A (A is locked to B, not to the fixed body). "
                "A bistable detent holds each pin at both ends with no power. The pins are retracted in flight.",
        why_not_body2="body2 had a flat 4 mm pin in a notch, match-drilled: 0.858 deg worst-case A-to-B error against the 0.573 deg slot clearance [calc], and a spring pin that held rotor A against the fixed pole disc while the A rotor flange had no free layer for it.",
        pin=dict(d_mm=PIN["d"], land_len_mm=PIN["land_len"], nose_len_mm=PIN["nose_len"], nose_half_angle_deg=PIN["nose_half_deg"], tip_d_mm=PIN["tip_d"], stroke_default_mm=PIN["stroke"],
                 material=PIN["mat"], yield_MPa=PIN["yield_MPa"], yield_prov="[recall] 17-4PH H1025 yield about 1000 MPa; certificate not seen",
                 bush=dict(od_mm=PIN["bush_od"], bore_mm=PIN["d"] + PIN["hole_clear"], funnel_mouth_d_mm=PIN["mouth_d"], funnel_half_angle_deg=30.0, material="hardened steel [assumed]"),
                 detent_N=PIN["detent_N"], compliant_link=dict(k_N_per_mm=PIN["spring_k_N_mm"], preload_N=PIN["spring_pre_N"]), prov="[assumed] sizes chosen here; strengths [calc]"),
        B=dict(role="parks rotor B against the fixed body", pin_on="fixed body F (bracket under the deck, z -17.5..7)", bush_in="B drum flange", r_mm=PARK_B["r_land"], az_deg=PARK_B["az_deg"], stroke_mm=8.5,
               direction="pin moves up (+z) to engage", fail_state="stays as it was (bistable detent); pin retracted in flight",
               servo=servo.get("B park pin"), capacity_N=pin.get("capacity_N", {}).get("B"), lever_mm=pin.get("lever_mm", {}).get("B"),
               capture_deg=calcs.get("capture_deg", {}).get("B"), coast_after_cut_deg=calcs.get("coast_after_cut_deg", {}).get("B")),
        A_seam=dict(role="parks rotor A against rotor B", pins=2, az_deg=list(SEAM["az_deg"]), r_mm=PP.SEAM_R, pin_on="rotor B (bracket plate z -52..-50, boss z -50..-43)", lug_on="rotor A (lug z %.1f..%.1f, 16 mm wide)" % Z["lug"],
                    tip_retracted_z_mm=Z["tip_ret"], tip_engaged_z_mm=Z["tip_ret"] - Z["stroke"], stroke_mm=Z["stroke"], direction="pin moves down (-z) to engage", lug_half_width_deg=calcs.get("capture_deg", {}).get("seam_lug_half_width_deg"),
                    servo=servo.get("seam pin"), capacity_N=pin.get("capacity_N", {}).get("seam"), lever_mm=pin.get("lever_mm", {}).get("seam"), capture_deg=calcs.get("capture_deg", {}).get("A"),
                    coast_after_cut_deg=calcs.get("coast_after_cut_deg", {}).get("A"),
                    open_item="the horn drawn in park_parts.py has radius 8 mm; the 18 mm stroke needs 11 mm (calcs.json park_servo, 110 deg swing); the margin over detent plus friction is then only 1.76 [calc]"),
        servos=dict(model=SERVO_PARK["name"], mass_g=SERVO_PARK["mass_g"], stall_Nm=SERVO_PARK["stall_Nm"], backlash_deg=SERVO_PARK["backlash_deg"], count=3, ids="B park servo on the fixed-body bus; the two seam servos on rotor B's bus [assumed]", prov="[assumed] SCS0009 class, [recall] 0.23 N m"),
        alignment_budget=dict(slot_clearance_deg=SLOT_TOL_DEG, slot_gap_mm=SLOT_GAP, v3_B=v3.get("B"), v3_A_absolute=v3.get("A"), v3_seam_A_to_B=v3.get("relative"), body2_flat_pin=old, terms_B=v3.get("terms_B"), terms_seam=v3.get("terms_seam"),
                              tolerances=TOL, prov="[calc] worst-case sum and root-sum-square of the terms; tolerances [assumed], none measured"),
        sequence=dict(
            park_B=["ESC brakes from hover to below 2 rad/s (50 A cap, about 1.4 s from hover [calc])", "index search at about 1 rad/s, at most 6.3 s for one turn [calc]", "creep 0.1 to 0.3 rad/s, B pin pressed on the flange face with 5 N", "motor torque cut 0.15 deg before the bush (firmware cx_esc.c)", "pin drops into the funnel; hold with the motor off"],
            park_A=["B already pinned", "same for A with the two seam pins, creep at the lug (only +-%.1f deg of the lug can be pressed)" % calcs.get("capture_deg", {}).get("seam_lug_half_width_deg", 3.79), "both seam pins down, A locked to B"],
            unpark=["command the pin out before any torque", "bistable detent holds it retracted without power"],
            creep=CREEP, prov="[calc] times; [repo] cut angle and torque caps (firmware cx_esc.c)"),
        coast_catch=dict(B=dict(released_rad_s=t4.get("B", {}).get("w_catch_released"), with_SF1p5_rad_s=t4.get("B", {}).get("w_catch_sf15"), pin_capacity_N=t4.get("B", {}).get("pin_capacity_N")),
                         A=dict(released_rad_s=t4.get("A", {}).get("w_catch_released"), with_SF1p5_rad_s=t4.get("A", {}).get("w_catch_sf15"), pin_capacity_N=t4.get("A", {}).get("pin_capacity_N")),
                         brake_time_s=t4.get("B", {}).get("brake_time_s"), brake_energy_J=t4.get("B", {}).get("brake_energy_J"), hover_rad_s=dict(A=loop.get("omA"), B=loop.get("omB"), prov="[sim] body_mass_loop.json"),
                         note="a rotor cannot be caught by the pin from hover with the motor released: brake with the ESC to the limit first [sim]", prov="[sim] T4, grid 0.3 / 1 / 2 / 4 / 8 / 16 / 40 rad/s"),
        loads=dict(creep_cap_Nm=CREEP["torque_cap_Nm"], plant_cap_Nm=CREEP["plant_cap_Nm"], pin_loads=pin.get("loads"), capacity_N=pin.get("capacity_N"),
                   F4_note="BMS cut-off in flight (physics A6.2): the 0.34 to 6.5 kN loads in that report are the arm lock bolts; the park pins are retracted in flight. If a pin were engaged in a drop, 6.5 kN is 2.5x (B) and 4.9x (seam) the pin yield load; the pin is the fuse [calc]"),
        telemetry=dict(field=THETA_FIELD, why="the existing angle14 is electrical (14 pole pairs); the park needs the mechanical angle", prov="[assumed] field layout, [repo] frame 16 bytes today"),
        sim=dict(T3={k: v for k, v in phys.items() if k.startswith("T3") and isinstance(v, dict)}, T4={k: v for k, v in phys.items() if k.startswith("T4") and isinstance(v, dict)},
                 model_limits=["the bistable detent is not modelled (friction 0.5 N); the servo holds the pin in the runs", "contact is soft: 0.3 deg excursion is partly model compliance", "A at 0.3 rad/s stalls short when the seam pin friction is the only hold (powered creep needed)"]),
        pin_loads_file="out/calcs.json park_pin", generated="2026-12-06")
    json.dump(spec, open(os.path.join(HERE, "park_spec.json"), "w"), indent=1, default=float)
    print("park_spec.json:", os.path.getsize(os.path.join(HERE, "park_spec.json")), "bytes")

if __name__ == "__main__":
    main()
