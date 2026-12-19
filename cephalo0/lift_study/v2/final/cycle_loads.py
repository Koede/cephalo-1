#!/usr/bin/env python3
"""Cephalo-0 v2 final: cycle-table loads for the pick (V2-R2 quad), rescaled from the repo-V2 refine numbers to the R2 mass
and hover point in final_round2.json.  Run: python3 -I cycle_loads.py > cycle_loads_out.txt
Tags: [calc] here, [repo-V2 refine] = calc/V2/refine_out.txt, [repo-V2 attack] = calc/V2/adv_review/adv_v2_out.txt, [guessed]."""
import json, math, os
HERE = os.path.dirname(os.path.abspath(__file__))
J = json.load(open(os.path.join(HERE, "final_round2.json")))
c = J["cand"]["Q"]; h = c["h"]
M, M0 = c["mb"]["M"], 6.067                       # R2 mass [calc]; refine mass [repo-V2 refine]
k = M / M0
P = print
P(f"mass ratio R2 / refine = {M:.3f} / {M0} = {k:.3f} [calc]")
# landing (same foot crush and speeds as the refine; force scales with mass)
for lab, F0 in (("normal 0.5 m/s, TPU 8 mm (1.6 g)", 95.0), ("hard 1.5 m/s (14.3 g)", 853.0), ("motor cut, 1 m drop (125 g)", 7440.0)):
    P(f"landing {lab}: foot/mast {F0 * k:.0f} N (refine {F0:.0f} N x {k:.3f}) [calc on repo-V2 refine]")
# Hirth 24 T, capacity 196 N m [repo-V2 refine, v2 locks model]
cap = 196.0
for lab, T0 in (("walk yaw", 10.5), ("12 g leg drop", 41.4)):
    P(f"Hirth {lab}: {T0 * k:.1f} N m vs capacity {cap:.0f} -> SF {cap / (T0 * k):.1f} [calc on repo-V2 refine]")
P(f"Hirth flank separation at 15 deg: walk {30 * k:.0f} N, drop {117 * k:.0f} N vs cam preload 60 N [guessed preload; calc]")
# feather hold at the R2 hover pitch (V2 attack minor: evaluate at hover pitch, not 14 deg)
th = max(h["rot"]["A"]["theta"], h["rot"]["B"]["theta"])
Mp = 0.98 * math.sin(math.radians(2 * th)) / math.sin(math.radians(28.0))
srv = (Mp + 0.15) / 3.0 / 0.9
P(f"feather hold at theta75 {th:.1f} deg: propeller moment {Mp:.2f} N m (0.98 at 14 deg x sin 2theta ratio) + aero 0.15 -> servo {srv:.2f} N m = {srv / 0.98:.2f} x rated [calc on repo-V2 refine]")
# rotor-side power and the 2S pack
hold = J["cand_def"]["Q"]["hold"]
t_fl = h["res"]["full"]["t"] + 1.0
E = hold / 2 * t_fl / 60
Eav = 2.22 * 0.8 * 0.88
P(f"rotor-side power {hold:.1f} W total ({hold/2:.1f} W per rotor); one flight = hover {h['res']['full']['t']:.2f} min + 1 min spin = {E:.2f} Wh per rotor vs 2S 300 mAh 2.22 Wh x 0.8 x 0.88 boost = {Eav:.2f} Wh -> {Eav/E:.1f} flights per charge [calc]")
# rotor-borne g levels
for g in ("A", "B"):
    om = h["rot"][g]["om"]
    for r in (0.042, 0.060):
        P(f"rotor {g} at {h['rot'][g]['rpm']:.0f} rpm: pack or board at r {r*1e3:.0f} mm sees {om**2 * r / 9.81:.0f} g [calc]")
# released arm energy (outboard of the root: seg masses) at its CG radius
d = J["cand_def"]["Q"]; gA = c["geomA"]
m_out = sum(d["mA"]) / 1e3
r_cg = sum(m * (s[0] + s[1]) / 2 for m, s in zip(d["mA"], gA["st"])) / sum(d["mA"])
v = h["rot"]["A"]["om"] * r_cg
P(f"released A arm (segments {m_out*1e3:.0f} g, CG r {r_cg*1e3:.0f} mm): {v:.0f} m/s, {0.5*m_out*v*v:.0f} J -> needs a cage or keep-out [calc]")
# spin-down: rotor inertia ~ sum m r^2 of the arms per rotor (2 arms) + root groups, KE
for g, ms, st in (("A", d["mA"], gA["st"]), ("B", d["mB"], c["geomB"]["st"])):
    I = 2 * sum(m / 1e3 * ((s[0] + s[1]) / 2) ** 2 for m, s in zip(ms, st)) + 2 * d["root"] * (st[0][0] - 0.02) ** 2
    om = h["rot"][g]["om"]
    P(f"rotor {g}: arm inertia about {I:.3f} kg m2, KE {0.5*I*om*om:.0f} J at {h['rot'][g]['rpm']:.0f} rpm; "
      f"stop with aero + regen 7.6 N m [repo-V2 refine 3.5 + 4.1] in about {I*om/7.6:.1f} s (upper bound) [calc]")
# take-off / landing tip strike with the r 50 mm foot ring: tilt at which the foot edge is the pivot
CGh = 93.0 + 37.0                                # CG height on the foot: refine 93 mm on a 3 mm foot [repo-V2 refine] + 37 mm for the 40 mm telescoping foot [calc]
tip = math.degrees(math.atan(50.0 / CGh))
P(f"40 mm telescoping foot, ring r 50 mm, CG {CGh:.0f} mm above the floor: tip-over angle {tip:.1f} deg (refine 25 mm ring: 15.0) [calc]")
E_tip = M * 9.81 * (math.hypot(50.0, CGh) - CGh) / 1e3
P(f"energy to tip over the ring edge {E_tip:.2f} J = lateral drift {math.sqrt(2*E_tip/M):.2f} m/s at touch-down [calc]")
# walking: pogo current
P("pogo: worst rotor draw 10 A at 12 V on 6 V+ / 6 GND pins = 1.7 A per pin [repo-V2 refine, 2 A per pin guessed]")
# take-off / landing blade strike: rotor A plane is low after the hinge moved to polar 36 (blade-gap fix)
gA, gB = c["geomA"], c["geomB"]
for hf in (3.0, 30.0, 40.0):
    zc = 150.0 + hf                                  # sphere centre above the floor on the pole foot (3 mm proud = refine) [repo-V2 refine; guessed options]
    for g, gg in (("A", gA), ("B", gB)):
        clr = zc + gg["z"] * 1e3 - 15.0              # blade underside: plane minus half the 30 mm seg-1 thickness [calc]
        a_ = math.degrees(math.atan(clr / (gg["R"] * 1e3 - 50.0)))   # tilt about the r 50 mm ring edge until the tip touches [calc]
        P(f"pole foot {hf:.0f} mm proud: rotor {g} blade underside {clr:.0f} mm above the floor, tip strikes at {a_:.1f} deg tilt [calc]")
# hip pitch travel: flight 0 (arm horizontal), stow = seg-1 chord direction in the slot, stance from the legs model
kn = J["knee"]["Q"]; L = c["legs"]
for g, pol in (("A", c["pA"]), ("B", 75.0)):
    st = pol + math.degrees(d["segA" if g == "A" else "segB"][0][0] * 1e3 / 150.0) / 2
    lo = min(L["rng"][g]["q1"][0], 0.0)                 # the foot lift raises the femur, so it does not extend the low end
    hi = max(st, L["rng"][g]["q1"][1] + 25.0)
    P(f"hip pitch {g}: stance {L['rng'][g]['q1'][0]:.0f}..{L['rng'][g]['q1'][1]:.0f} deg (+ about 25 deg for the 30 mm lift), flight 0, stow {st:.0f} deg -> joint {lo:.0f}..{hi:.0f} = {hi-lo:.0f} deg, servo x2.5 = {2.5*(hi-lo):.0f} of 360 deg [calc]")
# knee outer-face wedge in ball mode with the deeper pin
curl = math.degrees((d["segA"][0][0] + d["segA"][1][0]) * 1e3 / 2 / 150.0)
for yp in (7, kn["pin"]):
    P(f"knee stow curl {curl:.1f} deg: outer-face wedge at pin depth {yp} mm = {2*yp*math.sin(math.radians(curl/2)):.1f} mm [calc]")
