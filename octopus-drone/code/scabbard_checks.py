"""Scabbard rotor / dock: collision and fit checks on the true solids (manifold3d), plus arm clearances by FK.
python3 scabbard_checks.py  ->  scabbard_checks.json
Each check reports the smallest gap (mm) and the largest overlap volume (mm^3) over its sweep.  Sliding / seating fits
are designed contacts or print clearances; they are listed separately from the running clearances.
"""
import json, sys, time
import numpy as np
import manifold3d as m3
import scabbard as S
import cephalo4 as C

SEARCH = 12.0


def gap(a, b):
    ov = (a ^ b).volume()
    return (0.0 if ov > 1e-6 else a.min_gap(b, SEARCH)), ov


class Tally:
    def __init__(self):
        self.rows = {}

    def add(self, name, a, b, where=""):
        g, ov = gap(a, b); ov0 = ov
        r = self.rows.setdefault(name, dict(gap=1e9, overlap=0.0, where=""))
        if ov > r["overlap"] or (ov <= 1e-6 and r["overlap"] <= 1e-6 and g < r["gap"]):
            r["where"] = where
        if ov < 0.5:                       # under 0.5 mm^3: facet error of two touching round surfaces = contact
            ov = 0.0; g = 0.0 if ov0 > 1e-6 else g
        r["gap"] = min(r["gap"], g); r["overlap"] = max(r["overlap"], ov)

    def show(self, title):
        print(f"\n== {title}")
        for k, r in self.rows.items():
            flag = "OVERLAP" if r["overlap"] > 1e-3 else ""
            print(f"   {k:44s} gap {r['gap']:6.2f} mm   overlap {r['overlap']:8.2f} mm^3  {r['where']:18s} {flag}")
        return {k: dict(gap=round(r["gap"], 3), overlap=round(r["overlap"], 3), where=r["where"]) for k, r in self.rows.items()}


def main():
    out = {}; t0 = time.time()
    blade = S.blade_solid(); bar = S.barrel_solid(); hub = S.hub_solid()
    plate = S.plate_solid(); cage = S.cage_solid(); motor = S.motor_solid()

    # ---------------- 1 packing of the cage
    w, t = S.OWN
    own = S.bx(S.R_S - t / 2 - S.WALL, S.R_S + t / 2 + S.WALL, -w / 2 - S.WALL, w / 2 + S.WALL, 6, 200)
    w, t = S.GUEST
    gst = S.rz(S.bx(S.GUEST_R[0] - 2, S.GUEST_R[1] + 2, -w / 2 - 2, w / 2 + 2, 6, 80), 45)
    T = Tally()
    T.add("own scabbard to neighbouring guest socket", own, gst)
    T.add("own scabbard to motor well", own, S.zcyl(S.WELL_R[1], 6, 39))
    T.add("guest socket to motor well", gst, S.zcyl(S.WELL_R[1], 6, 39))
    T.add("elevator ring (lowest) to motor well + cage", S.elevator_solid(0.0), cage + motor)
    T.add("elevator ring to own scabbard (inboard wall)", S.ring(44, 53, 60, 68), own)
    T.add("motor bell to well wall", motor, S.ring(S.WELL_R[0], S.WELL_R[1], 6, 35) + plate)
    T.add("retracted push rods + followers to cage + plate", S.rods_solid(None)[0], cage + plate)
    T.add("fold ring to cage (rods down)", S.fold_ring(S.rods_solid(90)[1]), cage)
    out["packing"] = T.show("1 packing inside the mantle")

    # ---------------- 2 slide: stowed -> seated, blade hanging, rotor parked
    T = Tally()
    b0 = S.place_barrel(bar, 0, 90)
    for u in np.linspace(S.U_STOW, 0.0, 40):
        bl = S.place_blade(blade, 0, 90, u)
        T.add("blade to own scabbard + plate (sliding fit)", bl, cage + plate, f"u {u:.0f}")
        T.add("blade to its trunnion passage (sliding fit)", bl, b0, f"u {u:.0f}")
        T.add("blade to hub", bl, hub, f"u {u:.0f}")
        T.add("blade to motor", bl, motor, f"u {u:.0f}")
    out["slide"] = T.show("2 slide, stowed -> seated")

    # ---------------- 3 hook: the elevator toes under the head lips; released by swinging the blade out to 72 deg
    T = Tally()
    el = S.elevator_solid(0.0)
    hook = {}
    for beta in np.linspace(90, S.BETA_UNHOOK, 19):
        T.add("finger to blade head while swinging out (fit)", el, S.place_blade(blade, 0, beta), f"beta {beta:.0f}")
        T.add("finger to hub + trunnion", el, hub + S.place_barrel(bar, 0, beta), f"beta {beta:.0f}")
    for beta in (90, 85, 80, S.BETA_UNHOOK):
        free = 0.0
        for dz in np.arange(0.25, 16.01, 0.25):
            if (S.elevator_solid(dz) ^ (S.place_blade(blade, 0, beta) + hub + S.place_barrel(bar, 0, beta))).volume() > 0.05:
                break
            free = dz
        hook[beta] = free
    print(f"   finger free lift (mm) by droop (hooked while small, free when 16): {hook}")
    for dz in np.linspace(0, 14, 15):
        T.add("finger lifting out at 76 deg (fit)", S.elevator_solid(dz), S.place_blade(blade, 0, S.BETA_UNHOOK) + S.place_barrel(bar, 0, S.BETA_UNHOOK) + hub, f"lift {dz:.0f}")
    for u in (S.U_STOW, 100.0, 20.0):
        T.add("finger + ring to cage + plate while sliding", S.elevator_solid(u), cage + plate + motor, f"u {u:.0f}")
        T.add("finger to blade head in the scabbard (fit)", S.elevator_solid(u), S.place_blade(blade, 0, 90, u), f"u {u:.0f}")
    out["hook"] = T.show("3 elevator hook"); out["hook"]["free_lift_by_droop"] = hook

    # ---------------- 4 fold: 90 -> 1 deg at the parked index
    T = Tally()
    for beta in np.linspace(90, 8.0, 42):
        bl = S.place_blade(blade, 0, beta); bb = S.place_barrel(bar, 0, beta)
        rods, zt = S.rods_solid(beta)
        T.add("blade to hub (backing wall)", bl, hub, f"beta {beta:.0f}")
        T.add("trunnion to hub (journal fit)", bb, hub, f"beta {beta:.0f}")
        T.add("blade + trunnion to plate / cage", bl + bb, plate + cage, f"beta {beta:.0f}")
        T.add("blade to neighbouring blade", bl, S.place_blade(blade, 1, beta), f"beta {beta:.0f}")
        T.add("follower to cam (contact)", rods, bb, f"beta {beta:.0f}")
        T.add("push rods to hub + cage + plate", rods, hub + cage + plate, f"beta {beta:.0f}")
        T.add("push rods to blade", rods, bl + S.place_blade(blade, 1, beta) + S.place_blade(blade, 3, beta), f"beta {beta:.0f}")
    out["fold"] = T.show("4 fold, hanging -> flight")
    # backing wall: how far can the blade slide inward at each droop?
    back = {}
    for beta in (1, 30, 60, 70, 75, 80, 85, 90):
        free = 0.0
        for d in np.arange(0.5, 30, 0.5):
            if (S.place_blade(blade, 0, beta, d) ^ (hub + plate + cage)).volume() > 0.5:
                break
            free = d
        back[beta] = free
    print("   inward slide free travel (mm) by droop:", back)
    out["backing_free_travel"] = back

    # ---------------- 5 spin: rotor in the flight position against everything stationary
    T = Tally()
    stat = S.static(None, 14.0)
    st_all = S.union(list(stat.values()))
    rot = S.rotating(S.BETA_F)
    rot_all = S.union(list(rot.values()))
    for psi in np.arange(0, 90, 3.0):
        r = S.rz(rot_all, psi)
        T.add("rotor to plate", r, stat["plate"], f"psi {psi:.0f}")
        T.add("rotor to retracted rods", r, stat["rods"], f"psi {psi:.0f}")
        T.add("rotor to elevator fingers (lifted 14)", r, stat["elevator"], f"psi {psi:.0f}")
        T.add("rotor to cage / motor well / pins", r, stat["cage"] + stat["pins"], f"psi {psi:.0f}")
    T.add("hub to motor bell (bolted face)", hub, motor)
    out["spin"] = T.show("5 spin, flight position")

    # ---------------- 6 legs
    T = Tally()
    rot = S.rotating(S.BETA_L); rods, zt = S.rods_solid(S.BETA_L)
    r_all = S.union(list(rot.values()))
    T.add("legs: rotor to plate + cage", r_all, plate + cage)
    T.add("legs: follower to cam (contact)", rods, rot["barrel0"])
    bb = rot["blade0"].bounding_box()
    out["legs"] = T.show("6 legs at 60 deg"); out["legs"]["lowest_z"] = round(bb[2], 1)
    print(f"   blade tip lowest point z {bb[2]:.1f} mm -> plate {-bb[2]:.0f} mm above the floor")

    # ---------------- 7 dock: both drones, blades extending in sync
    T = Tally()
    Astat = S.union([plate, cage, motor])
    Bstat = S.partner(Astat); Bhub = S.partner(hub)
    Bbars = S.partner(S.union([S.place_barrel(bar, k, 90) for k in range(4)]))
    Abars = S.union([S.place_barrel(bar, k, 90) for k in range(4)])
    for u in np.linspace(S.U_STOW, S.U_DOCK, 28):
        Abl = S.union([S.place_blade(blade, k, 90, u) for k in range(4)])
        Bbl = S.partner(Abl)
        tag = f"stroke {S.U_STOW-u:.0f}"
        T.add("A blades to B hub + trunnions (window)", Abl, Bhub + Bbars, tag)
        T.add("A blades to B plate + sockets", Abl, Bstat, tag)
        T.add("A blades to B blades", Abl, Bbl, tag)
        T.add("B blades to A hub + trunnions (window)", Bbl, hub + Abars, tag)
        T.add("B blades to A plate + sockets", Bbl, Astat, tag)
    T.add("hub pad to hub pad (cones in dimples, contact)", hub, Bhub)
    T.add("A hub + trunnions to B hub + trunnions", hub + Abars, Bhub + Bbars)
    rodsA = S.rods_solid(90)[0]
    T.add("A push rods to B (everything)", rodsA, Bstat + Bhub + Bbars + S.partner(rodsA))
    # latch engaged
    Abl = S.union([S.place_blade(blade, k, 90, S.U_DOCK) for k in range(4)])
    pinsB = S.partner(S.four(S.latch_pin(0.0), 45.0))
    T.add("B latch pins in A eyelets (fit)", pinsB, Abl)
    pin_in = (S.partner(S.four(S.latch_pin(0.0), 45.0)) ^ S.union([S.place_blade(S.blade_solid(holes=False), k, 90, S.U_DOCK) for k in range(4)])).volume()
    # withdrawal: how far can the blade move back before the pin stops it?
    play = None
    for d in np.arange(0.05, 3.0, 0.05):
        if (pinsB ^ S.union([S.place_blade(blade, k, 90, S.U_DOCK + d) for k in range(4)])).volume() > 0.05:
            play = d; break
    playd = None
    for d in np.arange(0.05, 3.0, 0.05):
        if (pinsB ^ S.union([S.place_blade(blade, k, 90, S.U_DOCK - d) for k in range(4)])).volume() > 0.05:
            playd = d; break
    T.add("retracted latch pins to A blades", S.partner(S.four(S.latch_pin(S.PIN_OUT + 0.6), 45.0)), Abl)
    out["dock"] = T.show("7 dock, blades extending in sync")
    out["dock"]["pin_through_blade_mm3"] = round(pin_in, 1); out["dock"]["axial_play_out"] = play; out["dock"]["axial_play_in"] = playd
    print(f"   pin passes through the blade ({pin_in:.0f} mm^3 of pin inside the un-bored blade); axial play before the pin bears: out {play} mm, in {playd} mm")
    # lateral capture: how far off-centre can the partner be and still enter the chamfered mouth / the hub window?
    cap = {}
    Abl0 = S.union([S.place_blade(blade, k, 90, S.U_STOW - (S.GAP + 4 - 30)) for k in range(4)])       # tips 4 mm inside the mouth chamfer
    for name, vec in (("x", (1, 0, 0)), ("diag", (0.7071, 0.7071, 0))):
        ok = 0.0
        for d in np.arange(0.25, 5.01, 0.25):
            if (Abl0.translate([d * vec[0], d * vec[1], 0]) ^ (Bstat + Bhub + Bbars)).volume() > 0.5:
                break
            ok = d
        cap[name] = ok
    for d in np.arange(0.25, 6.01, 0.25):
        if (S.rz(Abl0, d) ^ (Bstat + Bhub + Bbars)).volume() > 0.5:
            break
        cap["yaw_deg"] = d
    print(f"   capture at the socket mouth: lateral {cap}")
    out["dock"]["capture"] = cap

    # ---------------- 8 arms (FK) against the turret and the rotor disc
    prof = S.mantle_profile(True)
    def mantle_dist(P):
        rr = np.hypot(P[:, 0], P[:, 1]) * 1e3; zz = P[:, 2] * 1e3
        d = np.full(len(P), 1e9)
        for (r0, z0), (r1, z1) in zip(prof[:-1], prof[1:]):
            ax, az = r1 - r0, z1 - z0
            tt = np.clip(((rr - r0) * ax + (zz - z0) * az) / (ax * ax + az * az + 1e-12), 0, 1)
            d = np.minimum(d, np.hypot(rr - r0 - tt * ax, zz - z0 - tt * az))
        return d
    poses = {"tulip (flight)": [-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0], "candle (quad mode)": [5.6, 0, -63.4, 0, -45.1, 0, 12.9, 0],
             "high, over the dome": [-40, 0, -60, 0, 20, 0, -10, 0], "j0 at its -59 deg limit": [-59, 0, 0, 0, 0, 0, 0, 0],
             "j0 -59, j2 -100 (curled over)": [-59, 0, -100, 0, 0, 0, 0, 0]}
    arms = {}
    print("\n== 8 arms (FK capsules) against the mantle with turret, and the spinning disc (z -24..-8, r < 278)")
    for name, q in poses.items():
        P, r, tip = C.arm_capsules(0, np.radians(q), np.zeros(3))
        dm = (mantle_dist(P) - r * 1e3).min()
        dold = (C.body_clearance(P, r, np.zeros(3))).min() * 1e3
        rr = np.hypot(P[:, 0], P[:, 1]) * 1e3; zz = P[:, 2] * 1e3
        disc = np.where(rr < S.R_TIP + 5, np.maximum(zz - r * 1e3 - (-8.0), -24.0 - zz - r * 1e3), np.hypot(rr - S.R_TIP, np.clip(zz + 16, -8, 8) - (zz + 16)) - r * 1e3)
        arms[name] = dict(turret_mantle=round(float(dm), 1), rev4_mantle=round(float(dold), 1), disc=round(float(disc.min()), 1))
        print(f"   {name:32s} to mantle+turret {dm:6.1f} mm (rev 4 dome: {dold:6.1f})   to rotor disc {disc.min():6.1f} mm")
    out["arms"] = arms
    json.dump(out, open("scabbard_checks.json", "w"), indent=1, default=float)
    print(f"\ndone in {time.time()-t0:.0f} s")


if __name__ == "__main__":
    main()
