"""Checks on the true solids of the modular hand connector (handmount.py): fits, insertion, twist, latch, wrong
clocking, contacts, printability and loads. Writes handmount_checks.json."""
import json
import numpy as np
import manifold3d as mf
import handmount as H

P = H.P
S = H.arm_socket()
HB = H.hand_body()
LT = H.latch()
SL = S ^ (H.cyl(40, -5, 20) - H.cyl(15.6, -6, 21))        # outer shell of the socket: all the latch can touch
PINB = H.pin_board()
TOL = 0.05                                               # mm3: faceted cones touching at the seats overlap by a few 0.001 mm3
PADB = H.pad_board()
out = {}


def vol(a, b):
    return (a ^ b).volume()


def gap(a, b, L=5.0):
    return a.min_gap(b, L)


def hand(theta=0.0, dz=0.0, defl=0.0):
    return H.place(HB, theta, dz), H.place(H.flex_latch(LT, defl), theta, dz)


# ---- 1. solids
for n, m in (("arm_socket", S), ("hand_base", H.hand_base())):
    t = H.to_trimesh(m)
    out[n] = dict(bodies=len(m.decompose()), watertight=bool(t.is_watertight), volume_cm3=round(m.volume() / 1000, 2),
                  mass_g=round(m.volume() / 1000 * P["rho"], 1))
    print(n, out[n])

# ---- 2. home (locked)
b, l = hand()
home = dict(overlap_body_mm3=round(vol(S, b), 4), overlap_latch_mm3=round(vol(S, l), 4),
            seat_gap=round(gap(S, b), 3), tooth_to_ring=round(gap(S - H.keeper(), l), 3), tooth_to_keeper=round(gap(H.keeper(), l), 3),
            flange_to_mouth=P["gap"], oring_squeeze=round(H.squeeze(), 3), oring_squeeze_pct=round(100 * H.squeeze() / P["oring_cs"], 1))
home["pulled_0.05_down_overlap"] = round(vol(S, H.place(HB, 0, 0.05)), 3)         # > 0: the cone seats really touch
home["turned_0.3_further_overlap"] = round(vol(S, H.place(HB, 0.3, 0)), 3)         # > 0: lugs are on their stops
home["lug_top_to_groove_roof"] = round(P["z_groove_top"] - P["z_lug_top"], 2)
home["barrel_radial"] = round(P["r_bore"] - P["r_barrel"], 2)
home["lug_radial"] = round(P["r_groove"] - P["r_lug"], 2)
out["home"] = home
print("home", home)

# ---- 3. insertion at the entry angle (straight push)
th0 = -P["twist"]
rows = []
for dz in np.arange(16.0, H.squeeze() - 1e-9, -0.25):
    b, l = hand(th0, dz)
    rows.append((dz, vol(S, b) + vol(SL, l), min(gap(S, b), gap(SL, l))))
rows = np.array(rows)
out["insertion"] = dict(max_overlap_mm3=round(float(rows[:, 1].max()), 4), min_gap=round(float(rows[:, 2].min()), 3),
                        slot_side_clear_mm=round(float(np.radians(P["slot_clear"]) * P["r_bore"]), 2))
print("insertion", out["insertion"])

# ---- 4. twist to lock: body must clear; latch deflection needed at each angle
tw = []
prev = 0.0
for th in np.arange(th0, 0.0001, 1.0):
    dz = H.ramp_dz(th)
    b, _ = hand(th, dz)
    need = None
    for d in [0.0] + list(np.arange(max(0.05, prev - 0.25), 2.01, 0.05)):
        _, l = hand(th, dz, d)
        if vol(SL, l) < 1e-6:
            need = round(float(d), 2); break
    prev = 0.0 if need is None else need
    tw.append((th, dz, vol(S, b), gap(S, b), -1 if need is None else need))
tw = np.array(tw)
k = int(np.argmax(tw[:, 4]))
out["twist"] = dict(max_body_overlap_mm3=round(float(tw[:, 2].max()), 4), min_body_gap=round(float(tw[:, 3].min()), 3),
                    latch_defl_max=round(float(tw[:, 4].max()), 2), latch_defl_max_at_deg=float(tw[k, 0]),
                    latch_defl_at_home=float(tw[-1, 4]), latch_blocked_anywhere=bool((tw[:, 4] < 0).any()),
                    latch_rides_from_deg=float(tw[np.argmax(tw[:, 4] > 0), 0]), latch_drops_in_at_deg=float(tw[len(tw) - 1 - np.argmax(tw[::-1, 4] > 0), 0] + 1.0),
                    draw_in_starts_deg=float(tw[np.argmax(tw[:, 1] < H.squeeze() - 1e-9), 0]), draw_in_ends_deg=float(tw[np.argmax(tw[:, 1] < 1e-9), 0]))
print("twist", out["twist"])
np.save("handmount_twist.npy", tw)

# ---- 5. locked: turning back without lifting the latch must be blocked; with the tab pulled it is free
back = {}
for th in (-2.0, -3.0, -5.0, -10.0):
    b, l = hand(th, 0.0)
    back[str(th)] = round(vol(SL, l), 3)
rel = None
for d in np.arange(0.8, 2.51, 0.05):
    if all(vol(SL, hand(th, H.ramp_dz(th), d)[1]) < 1e-6 for th in np.arange(-20.0, 0.0, 1.0)):
        rel = round(float(d), 2); break
out["unlock"] = dict(overlap_when_turned_back_mm3=back, backlash_deg=None, tab_pull_to_release_mm=rel)
for th in np.arange(0.0, -3.0, -0.05):
    if vol(SL, hand(th, 0.0)[1]) > 1e-6:
        out["unlock"]["backlash_deg"] = round(float(-th), 2); break
print("unlock", out["unlock"])

# ---- 6. wrong clocking: with the lugs level with the lips, which angles let the plug through?
free = []
for a in np.arange(0.0, 360.0, 2.0):
    if vol(S, H.place(HB, a, 3.5)) < TOL:
        free.append(a)
free = np.array(free)
ent = (th0) % 360
out["clocking"] = dict(free_angles_deg=[float(free.min()), float(free.max())] if len(free) else [], n_free=int(len(free)),
                       entry_deg=float(ent), only_one_way=bool(len(free) and np.all(np.abs(((free - ent + 180) % 360) - 180) <= P["slot_clear"] + 0.5)))
print("clocking", out["clocking"])

# ---- 7. contacts
pins = H.pogo_pins()
allp = mf.Manifold.compose(pins) if hasattr(mf.Manifold, "compose") else pins[0]
c = dict(z_pinboard=round(P["z_pinboard"], 3), compress_home=P["pogo_mid"], compress_at_entry=round(P["pogo_mid"] - H.squeeze(), 3),
         compress_max_allowed=P["pogo_max"], ring_pitch=[round(P["pin_r"][i + 1] - P["pin_r"][i], 2) for i in range(4)],
         copper_gap=round(min(P["pin_r"][i + 1] - P["pin_r"][i] for i in range(1, 4)) - P["ring_w"], 2),
         dot_to_ring1_gap=round(P["pin_r"][1] - P["ring_w"] / 2 - P["dot_r"], 2))
mg = 9.0
for th in np.arange(th0, 0.01, 2.0):
    b, _ = hand(th, H.ramp_dz(th))
    mg = min(mg, min(gap(p, b) for p in pins))
c["pin_body_to_plug_min"] = round(mg, 3)
pp = [np.array([r * np.cos(np.radians(a)), r * np.sin(np.radians(a))]) for r, a in zip(P["pin_r"], P["pin_az"])]
c["pin_centre_spacing_min"] = round(float(min(np.linalg.norm(pp[i] - pp[j]) for i in range(5) for j in range(i))), 2)
c["pin_flange_dia"] = 2 * P["pogo_flange"]
c["pad_board_in_well_radial"] = round(P["r_well"] - P["r_pad"], 2)
c["pin_board_in_pocket_radial"] = round(P["r_cbore"] - P["r_pinboard"], 2)
c["pin_board_ledge_width"] = round(P["r_cbore"] - P["r_bore"], 2)
c["rim_above_pads"] = round(P["z_lug_top"] - P["z_pad"], 2)
c["radial_play_before_seated"] = round(P["r_bore"] - P["r_barrel"], 2)
c["pin_can_wander_before_wrong_ring"] = round(P["ring_w"] / 2 + c["copper_gap"], 2)
out["contacts"] = c
print("contacts", c)


# ---- 8. printability: down-facing faces steeper than 45 deg, off the bed
def overhang(m):
    t = H.to_trimesh(m)
    n = t.face_normals; a = t.area_faces; zc = t.triangles_center[:, 2]
    bad = (n[:, 2] < -0.72) & (zc > 0.02)
    hs = sorted(set(np.round(zc[bad], 1).tolist()))
    return dict(area_mm2=round(float(a[bad].sum()), 1), at_heights_mm=hs[:12])


out["print"] = dict(arm_socket=overhang(S.rotate([180, 0, 0]).translate([0, 0, P["z_top"]])),
                    hand_base=overhang(H.hand_base().translate([0, 0, -P["flange_bot"]])))
print("print", out["print"])

# ---- 9. loads (statics on the CAD dimensions; PETG strengths are estimates)
F_AX, M_B, T_AX = 100.0, 1.0, 1.0                     # N pull, N*m bending, N*m about the connector axis
S_IN, S_Z = 45.0, 22.0                                 # MPa: in-plane yield, between layers (est.)
rc = (P["r_bore"] + P["r_lug"]) / 2
F_lug = F_AX / 3 + M_B * 1000 / (1.5 * rc)
w = np.radians(P["lug_w"])
b_root = w * P["r_barrel"]; h_root = P["z_lug_top"] - H.seat_z(P["r_barrel"])
b_lip = w * P["r_groove"]; h_lip = H.seat_z(P["r_groove"])
A_bar = np.pi * (P["r_barrel"] ** 2 - P["r_wire"] ** 2); I_bar = np.pi / 4 * (P["r_barrel"] ** 4 - P["r_wire"] ** 4)
r_t = (P["tooth_r"][0] + P["R_ring"] + P["keeper_h"]) / 2
F_t = T_AX * 1000 / r_t
tb = P["beam_r"][1] - P["beam_r"][0]; hb = -P["gap"] - P["flange_bot"]
tooth_len = np.radians(P["az_tooth"][1] - P["az_tooth"][0]) * sum(P["tooth_r"]) / 2
tooth_w = P["tooth_r"][1] - P["tooth_r"][0]
arm_t = P["keeper_top"] / 2 + P["gap"]
Lb = np.radians(P["az_tooth"][0] - P["az_root"][1]) * sum(P["beam_r"]) / 2 + tooth_len / 2
E = 2000.0
k_beam = 3 * E * (hb * tb ** 3 / 12) / Lb ** 3
dmax = out["twist"]["latch_defl_max"]
sx, sy = P["screw_xy"]
loads = {
    "design_load": dict(pull_N=F_AX, bending_Nm=M_B, torque_Nm=T_AX),
    "lug_force_N": round(F_lug, 1),
    "lug_root_shear_MPa": [round(F_lug / (b_root * h_root), 1), "between layers", round(S_Z / (F_lug / (b_root * h_root)), 1)],
    "lug_root_bending_MPa": [round(6 * F_lug * (rc - P["r_barrel"]) / (b_root * h_root ** 2), 1), "in plane", round(S_IN / (6 * F_lug * (rc - P["r_barrel"]) / (b_root * h_root ** 2)), 1)],
    "lip_bending_MPa": [round(6 * F_lug * (P["r_groove"] - rc) / (b_lip * h_lip ** 2), 1), "in plane", round(S_IN / (6 * F_lug * (P["r_groove"] - rc) / (b_lip * h_lip ** 2)), 1)],
    "seat_bearing_MPa": [round(F_lug * np.sqrt(2) / (w * rc * (P["r_lug"] - P["r_bore"]) * np.sqrt(2)), 1), "cone face", round(S_IN / (F_lug / (w * rc * (P["r_lug"] - P["r_bore"]))), 1)],
    "barrel_tension_MPa": [round(F_AX / A_bar + M_B * 1000 * P["r_barrel"] / I_bar, 1), "between layers", round(S_Z / (F_AX / A_bar + M_B * 1000 * P["r_barrel"] / I_bar), 1)],
    "stop_bearing_MPa": [round(T_AX * 1000 / (3 * rc) / ((P["r_lug"] - P["r_bore"]) * (P["z_lug_top"] - H.seat_z(rc))), 1), "lug end on stop", None],
    "latch_force_N": round(F_t, 1),
    "latch_beam_tension_MPa": [round(F_t / (tb * hb), 1), "in plane", round(S_IN / (F_t / (tb * hb)), 1)],
    "latch_tooth_bending_MPa": [round(6 * F_t * arm_t / (tooth_w * tooth_len ** 2), 1), "between layers", round(S_Z / (6 * F_t * arm_t / (tooth_w * tooth_len ** 2)), 1)],
    "latch_tooth_shear_MPa": [round(F_t / (tooth_w * tooth_len), 1), "between layers", round(S_Z / (F_t / (tooth_w * tooth_len)), 1)],
    "latch_spring": dict(length_mm=round(Lb, 1), stiffness_N_per_mm=round(k_beam, 2), force_over_keeper_N=round(k_beam * dmax, 1),
                         strain_pct=round(100 * 3 * tb * dmax / (2 * Lb ** 2), 2)),
    "mount_screw_tension_N": round(F_AX / 4 + M_B * 1000 / (2 * 2 * sx), 1),
    "pin_current": dict(servo_stall_A=2.7, pin_rating_A=6.5, pin_rating_derated_A=5.2),
    "spring_pin_force_N": round(5 * 0.060 * 9.81, 2),
}
# hand twist torque (est.): O-ring 20-50 N, cone wedge, PETG on PETG 0.3, greased O-ring 0.25
for Fo in (20.0, 50.0):
    Fa = Fo + loads["spring_pin_force_N"]
    ramp = np.arctan(P["ramp_rise"] / (np.radians(P["ramp_deg"]) * rc))
    Tq = Fa * (np.tan(ramp) + 0.3 * np.sqrt(2)) * rc / 1000 + Fo * 0.25 * (P["oring_id"] + P["oring_cs"]) / 2 / 1000
    loads[f"twist_torque_Nm_at_oring_{int(Fo)}N"] = round(float(Tq), 2)
out["loads"] = loads
for kk, v in loads.items():
    print(f"  {kk}: {v}")

out["stack"] = dict(socket_height=P["z_top"], base_height=round(-P["flange_bot"], 1), total_below_tip_bay=round(P["z_top"] - P["flange_bot"], 1),
                    ring_dia=2 * P["R_ring"], plate=P["plate"], twist_deg=P["twist"])
def clean(o):
    if isinstance(o, dict):
        return {k: clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, (np.floating, np.integer)):
        return round(float(o), 3)
    return o


out = clean(out)
json.dump(out, open("handmount_checks.json", "w"), indent=1)
ok = (home["overlap_body_mm3"] < TOL and home["overlap_latch_mm3"] < TOL and out["insertion"]["max_overlap_mm3"] < TOL
      and out["twist"]["max_body_overlap_mm3"] < TOL and not out["twist"]["latch_blocked_anywhere"] and out["twist"]["latch_defl_at_home"] == 0
      and all(v > 0 for v in back.values()) and out["clocking"]["only_one_way"])
print("ALL GEOMETRY CHECKS PASS" if ok else "CHECK FAILURES - see above")
