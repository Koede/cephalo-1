"""leg_cad s4 (L3): the chosen mechanism (b) two-stage 1:1 chain drive, one leg posed along the pop-out path; collision volumes against the dome, own claw, the other three claws, the other three legs;
relief (groove / slot) volumes and sizes needed with the real parts; closed-ball surface check; STL export."""
import sys, time; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad")
from s1_lib import *

t_start = time.time()
G_ = GEO_CH
OPT, VAR = "b", "chain"
claw0 = claw_world("bc", G_)
K0 = kin(0.0, G_)
dome = dome_world()
for leg in range(4):
    dome = dome - to_world(servo_box(K0["P0"], (-1.0, 0.0), *LY_CH["body"], margin=1.0), leg)          # S1 pockets
ball = sphere(R, NSEG)
NAMED = [(0.0, "closed"), (0.08, "claw released"), (0.22, "swinging down"), (0.45, "elbow opening"), (0.65, "dropped, near floor"), (0.85, "almost standing"), (1.0, "standing")]


def pose_solids(t):
    k = kin(t, G_); sol = leg_solids(OPT, k, G_, variant=VAR)
    return k, sol


def world_union(sol, groups, leg=0):
    return union([to_world(m, leg) for n, (m, g) in sol.items() if g in groups])


# ---- pass 1: relief = union over 41 poses of (moving parts x dome), (all leg parts x own claw / other claws) ----------------------------------------------------------------
rel_dome, rel_own, rel_oth = [], [], []
for t in np.linspace(0, 1, 41):
    k, sol = pose_solids(t)
    mov = world_union(sol, ("leg", "claw")); allp = world_union(sol, ("leg", "claw", "dome"))
    d = mov ^ dome
    if not d.is_empty(): rel_dome.append(d)
    T = (k["du"], k["dz"])
    for kk in range(4):
        c = claw_pos(claw0, *T, kk); x = allp ^ c
        if x.is_empty(): continue
        back = x.translate([-T[0] * math.cos(math.radians(45)), -T[0] * math.sin(math.radians(45)), -T[1]]) if kk == 0 else None
        (rel_own if kk == 0 else rel_oth).append((back if kk == 0 else rotz(x.translate([-T[0] * math.cos(math.radians(45 + 90 * kk)), -T[0] * math.sin(math.radians(45 + 90 * kk)), -T[1]]), -90.0 * kk)))
print(f"[{time.time()-t_start:.1f}s] pass 1 done")
RD, RO, RN = union(rel_dome), union(rel_own), union(rel_oth)


def box_dims(m):
    """size of the relief in the LEG frame (u, t, z), mm"""
    if m is None or m.is_empty(): return None
    loc = rotz(m, -45.0); bb = loc.bounding_box(); return dict(u=[float(bb[0]), float(bb[3])], t=[float(bb[1]), float(bb[4])], z=[float(bb[2]), float(bb[5])], size_mm=[float(bb[3] - bb[0]), float(bb[4] - bb[1]), float(bb[5] - bb[2])])

relief = dict(dome_slot_and_pockets=dict(volume_mm3=vol(RD), bbox_leg_frame=box_dims(RD)), own_claw_groove=dict(volume_mm3=vol(RO), bbox_claw_frame_world45=box_dims(RO)),
              neighbour_claw_windows_each=dict(volume_mm3=vol(RN), bbox=box_dims(RN)), record_values=dict(dome_slot_mm3=5815, claw_groove_mm3=34457, groove_deep_mm=28, slot_width_mm=10.6, note="earlier 14 x 24 mm envelope [assumed]"))
skin = RD - sphere(R - WALL, NSEG); relief["dome_skin_notch"] = dict(volume_mm3=vol(skin), bbox_leg_frame=box_dims(skin), note="part of the dome relief that lies in the 2 mm spherical skin (r > 148): this notch is open to the outside in the closed ball unless covered")
dome_cut = dome - RD; claw_cut = claw0 - RO
claw_cut_oth = claw0 - RN      # window volume (in own frame) cut from each neighbour as well (same shape rotated)
print(f"[{time.time()-t_start:.1f}s] relief dome {vol(RD):.0f} own {vol(RO):.0f} neigh {vol(RN):.0f}")

# ---- pass 2: the named poses, raw and after the relief cuts; also held-out poses to test the cuts ------------------------------------------------------------------------------------
def collide(t, cut):
    k, sol = pose_solids(t); T = (k["du"], k["dz"])
    dm = dome_cut if cut else dome; c0 = claw0 - RO if cut else claw0; cN = claw0 - (RO + RN) if cut else claw0
    mov = world_union(sol, ("leg", "claw")); allp = world_union(sol, ("leg", "claw", "dome"))
    out = dict(t=t, h1=k["h1"], h2=k["h2"], E=[float(x) for x in k["E"]], A=[float(x) for x in k["A"]], claw_out_mm=k["du"], claw_down_mm=-k["dz"])
    out["vs_dome"] = inter(mov, dm)
    out["vs_own_claw"] = inter(allp, claw_pos(c0, *T, 0))
    out["vs_other_claws"] = sum(inter(allp, claw_pos(cN, *T, kk)) for kk in (1, 2, 3))
    out["vs_other_legs"] = sum(inter(allp, world_union(sol, ("leg", "claw", "dome"), leg)) for leg in (1, 2, 3))
    out["other_legs_pairwise_mm3"] = [inter(allp, world_union(sol, ("leg", "claw", "dome"), leg)) for leg in (1, 2)]
    names = list(sol); selfc = {}
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = names[i], names[j]
            if ("belt" in a and "pulley" in b) or ("belt" in b and "pulley" in a): continue
            if sol[a][1] == "dome" and sol[b][1] == "dome": continue
            if {a, b} == {"pulley_W", "wrist_pin"} or (a.startswith("pulley") and b.endswith(("stud", "pin"))) or (b.startswith("pulley") and a.endswith(("stud", "pin"))): continue    # clamped or bushed on the pin (designed)
            v = inter(to_world(sol[a][0]), to_world(sol[b][0]))
            if v > 0.5: selfc[f"{a} x {b}"] = v
    out["self"] = selfc; out["self_total"] = sum(selfc.values())
    out["outside_R150"] = vol(allp - ball) if t == 0.0 else None
    return out

poses = []
for t, lab in NAMED:
    raw = collide(t, False); cut = collide(t, True); raw["label"] = lab
    raw["after_relief"] = {k_: cut[k_] for k_ in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")}; poses.append(raw)
    print(f"[{time.time()-t_start:.1f}s] t={t:.2f} {lab}: raw dome {raw['vs_dome']:.0f} own {raw['vs_own_claw']:.0f} oth {raw['vs_other_claws']:.0f} legs {raw['vs_other_legs']:.0f} self {raw['self_total']:.0f} | after cuts {raw['after_relief']}")
held = []
for t in (0.015, 0.035, 0.12, 0.17, 0.33, 0.55, 0.75, 0.92, 0.97):
    c = collide(t, True); held.append({k_: c[k_] for k_ in ("t", "vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")})
print("held-out after cuts:", held)

res = dict(tags="[CAD] manifold3d; chosen mechanism = (b) two-stage 1:1 chain drive (ANSI 25, 9T [assumed/web]); geometry GEO_CH: shoulder pin u=128 (record 150), wrist pin a_c=20 (record 15), 11.5 mm below the claw top",
           geometry=G_, poses=poses, relief=relief, held_out_after_cuts=held)
res["closed_ball_surface"] = dict(outside_R150_mm3=poses[0]["outside_R150"], leg_parts_in_seams_mm3=dict(own_claw_wall=poses[0]["vs_own_claw"], neighbour_claws=poses[0]["vs_other_claws"]),
                                  note="outside_R150 is the volume of any leg/servo/chain part beyond r = 150 (0 = skin unbroken); seam volumes are leg parts inside the 2 mm meridian walls (own and neighbour) before relief")
save("s4_poses", res)

# ---- STL export of the chosen leg (closed and standing), the claw shell and the dome piece ------------------------------------------------------------------------------------------------
for t, tag in ((0.0, "closed"), (1.0, "standing")):
    k, sol = pose_solids(t)
    for n, (m, g) in sol.items():
        if n in ("S1_servo", "S2_servo", "belt1", "belt2") or True:
            write_stl(to_world(m, 0), f"{STL}/leg_{tag}_{n}.stl")
    write_stl(claw_pos(claw0 - RO, k["du"], k["dz"], 0), f"{STL}/claw_{tag}.stl")
write_stl(dome_cut, f"{STL}/dome_piece_with_pockets_and_slot.stl")
print("done", round(time.time() - t_start, 1), "s")
