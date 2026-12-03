"""Fit checks for the hands and the tip pad (hands.py) against each other and the connector. Writes hands_checks.json."""
import json
import numpy as np
import manifold3d as mf
import handmount as H
import hands as HD

P = H.P
TOL = 0.05
S = H.arm_socket(); HB = H.hand_base(); TP = HD.tip_pad(); PINB = H.pin_board()
out = {}
ALLOW = {("cable", "tentacle"), ("cable", "tentacle_root"), ("cable", "spool"), ("root_bolts", "tentacle_root"), ("pushrod", "horn"), ("pushrod", "plunger"),
         ("cup_10mm", "suction_body")}


def vol(a, b):
    return (a ^ b).volume()


def check(parts, tag):
    names = [n for n in parts if n != "_info"]
    bad = []
    for i, a in enumerate(names):
        for b in names[:i]:
            if (a, b) in ALLOW or (b, a) in ALLOW:
                continue
            v = vol(parts[a][0], parts[b][0])
            if v > TOL:
                bad.append((a, b, round(v, 2)))
        for n, m in (("hand_base", HB), ("arm_socket", S), ("tip_pad", TP)):
            v = vol(parts[a][0], m)
            if v > TOL:
                bad.append((a, n, round(v, 2)))
    return bad


tp = dict(mass_g=round(TP.volume() / 1000 * P["rho"], 1), overlap_socket=round(vol(TP, S), 3), overlap_pin_board=round(vol(TP, PINB), 3),
          pin_board_rim_clamped_mm=round(P["r_pinboard"] - HD.TP["wire_r"], 2), wire_pads_inside_hole=bool(P["wire_r"] + 0.95 < HD.TP["wire_r"]),
          insert_floor_mm=round(HD.TP["t0"] + HD.TP["R"] - np.sqrt(HD.TP["R"] ** 2 - P["screw_xy"][1] ** 2) - 5.0, 2))
out["tip_pad"] = tp
print("tip_pad", tp)

for hn, fn in HD.HANDS.items():
    states = [fn()] if hn != "picker" else [fn(r) for r in (0.0, 4.0, 8.0)]
    bad = []
    for k, parts in enumerate(states):
        bad += [(k,) + b for b in check(parts, hn)]
    parts = states[0]
    printed = {n: round(v[0].volume() / 1000 * P["rho"], 1) for n, v in parts.items() if n != "_info" and v[1] == "print"}
    hw = HD.HW_MASS[hn]
    allm = mf.Manifold.compose([v[0] for n, v in parts.items() if n != "_info"])
    bb = np.array(allm.bounding_box()).reshape(2, 3)
    # centre of mass: printed parts at PETG density, bought parts at their listed mass spread over their envelopes
    env = {n: v[0] for n, v in parts.items() if n != "_info"}
    def cen(m):
        t = H.to_trimesh(m); return np.array(t.center_mass)
    ms, cs = [], []
    for n, g in printed.items():
        ms.append(g); cs.append(cen(env[n]))
    hwmap = {"fiddlehead": [("STS3215", 55.0), ("tentacle", 26.0), ("tentacle_root", 9.0), ("root_bolts", 4.0)],
             "picker": [("SG92R", 9.0), ("magnet", 0.9), ("buck_5V", 2.0)], "suction": [("pump_ZR370", 50.0), ("mosfet_driver", 3.0), ("buck_5V", 2.0), ("cup_10mm", 2.0)]}[hn]
    for n, g in hwmap:
        ms.append(g); cs.append(cen(env[n]))
    ms = np.array(ms); com = (np.array(cs) * ms[:, None]).sum(0) / ms.sum()
    total = round(sum(printed.values()) + sum(hw.values()), 1)
    r = dict(overlaps=bad, printed_g=printed, bought_g=hw, hand_total_g=total, with_base_g=round(total + 10.6 + 3.0, 1),
             extent_x=[round(bb[0, 0], 1), round(bb[1, 0], 1)], extent_y=[round(bb[0, 1], 1), round(bb[1, 1], 1)], lowest_z=round(bb[0, 2], 1),
             below_tip_bay_floor=round(P["z_top"] - bb[0, 2], 1), com_xyz=np.round(com, 1).tolist(),
             weight_moment_at_connector_Nm=round(total / 1000 * 9.81 * np.hypot(com[0], com[1]) / 1000, 3), info={k: (np.round(v, 2).tolist()) for k, v in parts["_info"].items()})
    out[hn] = r
    print(hn, json.dumps(r, default=float))

# fiddlehead tool loads carried to the connector (campaign loads from fiddlehead-hand.md applied at the handle)
hx, hz = HD.fiddlehead()["_info"]["handle_xz"]
zc = 3.0                                              # height of the lug seats
arm_v = abs(hx) / 1000; arm_s = abs(hz - zc) / 1000
W = out["fiddlehead"]["hand_total_g"] / 1000 * 9.81 + 0.6 * 9.81     # hand + 0.4 kg handle section + 0.2 kg scoop
M_bend = 12.0 * arm_v + 1.0 + out["fiddlehead"]["weight_moment_at_connector_Nm"]
T_ax = 12.0 * arm_v + 0.3
F_ax = 12.0 + W
rc = (P["r_bore"] + P["r_lug"]) / 2
F_lug = F_ax / 3 + M_bend * 1000 / (1.5 * rc)
des = json.load(open("handmount_checks.json"))["loads"]
scale = F_lug / des["lug_force_N"]
out["fiddlehead_connector_load"] = dict(pull_N=round(F_ax, 1), bending_Nm=round(M_bend, 2), torque_Nm=round(T_ax, 2), lug_force_N=round(F_lug, 1),
                                        lip_bending_factor=round(des["lip_bending_MPa"][2] / scale, 1), lug_shear_factor=round(des["lug_root_shear_MPa"][2] / scale, 1),
                                        latch_tooth_factor=round(des["latch_tooth_bending_MPa"][2] / T_ax, 1))
print("fiddlehead_connector_load", out["fiddlehead_connector_load"])
# picker numbers
pk = HD.picker()["_info"]
out["picker_mech"] = dict(stroke_mm=HD.PK["stroke"], horn_swing_deg=round(2 * pk["horn_deg"], 1), servo_force_at_horn_N=round(2.5 * 9.81 / 100 / (HD.PK["horn_r"] / 1000), 1),
                          magnet_pull_est_N=[2, 4], rod_len_mm=round(pk["rod_len"], 1))
su = HD.SU
out["suction_mech"] = dict(vacuum_kPa=55, cup_effective_dia_mm=8.0, lift_theoretical_N=round(55e3 * np.pi * 0.004 ** 2, 2), usable_est_g=100)
print(out["picker_mech"], out["suction_mech"])
json.dump(out, open("hands_checks.json", "w"), indent=1, default=float)
print("ALL HAND FITS PASS" if not any(out[h]["overlaps"] for h in HD.HANDS) and tp["overlap_socket"] < TOL and tp["overlap_pin_board"] < TOL else "OVERLAPS FOUND")
