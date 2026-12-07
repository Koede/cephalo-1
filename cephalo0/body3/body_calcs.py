"""Cephalo-0 body3 (version 3): hand calculations that are not geometry or simulation.  Sections 1 and 12 to 18 are new or rewritten in v3 (park chain, park loads, ESC box, thermal, boards, straps, pose sensing).   python3 body_calcs.py  -> out/calcs.json, out/calcs_out.txt
  1. park chain: tolerance budget of the lock against the 1.5 mm slot clearance (0.573 deg)
  2. rotor bearings: loads (thrust, blade-pull asymmetry, gyroscopic moment) and L10
  3. slip rings: channel plan and currents from the arm engineer's actuators.json
  4. wiring: mast bore fill
  5. motor thermal: duty against the winding limit
  6. rotor sensing: resolution, capture range of the lock funnel
  (v2 additions) 7. B body-hinge lock load path into the band wall; 8. mast wall slots; 9. retention of rotor boards and drum sleeves; 10. CG trim; 11. avionics room (thermal options are in 5)
Every number carries a tag: [CAD] solid or CAD number, [calc], [repo], [assumed], [recall], [web] search-result text only, [sim].
"""
import os, sys, math, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import body_design as BD

OUT = os.path.join(HERE, "out")
L, RES = [], {}
import park_parts as PP
PP_SEAM_R = PP.SEAM_R
_loop0 = json.load(open(os.path.join(OUT, "body_mass_loop.json")))
loop_I_A, loop_I_B = _loop0["I_A"], _loop0["I_B"]
def say(s=""):
    L.append(s); print(s)

# ------------------------------------------------------------------------------------------------------------ 1. park chain
say("1. Park chain: lock tolerance against the slot clearance angle (v3: tapered-nose pins in hardened bushes; the body2 flat-pin chain is kept as the reference)")
tol = SLOT_TOL_DEG
say(f"   slot clearance 1.5 mm at R = 150 mm is {tol:.3f} deg one way [calc from the CAD gap]")
def chain(name, play_mm, r_play, pos_notch_mm, r_notch, pos_pin_mm, r_pin):
    d = lambda mm, r: math.degrees(mm / r)
    a, b, c = d(play_mm, r_play), d(pos_notch_mm, r_notch), d(pos_pin_mm, r_pin)
    return dict(name=name, play_deg=a, notch_pos_deg=b, pin_pos_deg=c, worst=a + b + c, rss=math.sqrt(a * a + b * b + c * c))
def chain_v3(name, r_mm, guide_len_mm, lever_mm):
    """v3 chain at the pin radius r_mm [mm].  Terms in mm at the pin (all tolerance values [assumed] from body_params.TOL, match-drilled in a jig), turned into degrees at r_mm."""
    d = lambda mm, r=r_mm: math.degrees(mm / r)
    terms = {
        "land play (bore 6.014 on land O6: radial 0.007)": d(PIN["hole_clear"] / 2),
        "bush position in flange / lug": d(TOL["hole_pos"]),
        "pin axis position on the bracket": d(TOL["axis_pos"]),
        "bush concentricity to its seat": d(TOL["bush_conc"]),
        f"guide tilt (play {TOL['guide_play']} mm over {guide_len_mm:.1f} mm of guide, lever {lever_mm:.1f} mm)": d(TOL["guide_play"] * lever_mm / guide_len_mm),
        "shell slot position to the bush (jig, +-0.05 mm at R 150)": d(TOL["hole_pos"], 150.0),
    }
    w = sum(terms.values()); rss = math.sqrt(sum(v * v for v in terms.values()))
    return dict(name=name, terms=terms, worst=w, rss=rss)
cB = chain_v3("B park pin, r 33 mm", PARK_B["r_land"], 5.5, 8.1)
cS = chain_v3("seam pin, r 121 mm (A relative to B)", PP_SEAM_R, 9.0, 16.0)
cS["terms"]["second shell slot position to the lug (jig, +-0.05 mm at R 150)"] = math.degrees(TOL["hole_pos"] / 150.0)
cS["worst"] = sum(cS["terms"].values()); cS["rss"] = math.sqrt(sum(v * v for v in cS["terms"].values()))
A_abs_w = cB["worst"] + cS["worst"]; A_abs_rss = math.sqrt(cB["rss"] ** 2 + cS["rss"] ** 2)
for c in (cB, cS):
    say(f"   {c['name']}:")
    for k_, v_ in c["terms"].items(): say(f"     {v_:.4f} deg  {k_}")
    say(f"     worst-case sum {c['worst']:.3f} deg, root-sum-square {c['rss']:.3f} deg, against {tol:.3f} deg: {'inside' if c['worst'] < tol else ('inside by RSS only' if c['rss'] < tol else 'OUTSIDE')}")
say(f"   rotor B to the fixed shell: worst {cB['worst']:.3f} deg, RSS {cB['rss']:.3f} deg.  Rotor A to the fixed shell = B chain + seam chain: worst {A_abs_w:.3f} deg, RSS {A_abs_rss:.3f} deg ({A_abs_w/tol*100:.0f} % of the clearance angle at worst case).")
say(f"   rotor A to rotor B (an arm of group A in the band slot): the seam chain alone: worst {cS['worst']:.3f} deg, RSS {cS['rss']:.3f} deg.  body2 flat pin and notch: 0.86 deg worst against {tol:.3f} deg: closed by the tapered nose and the bush (the notch is gone).")
say("   not in the chain: flexure of the band between the B spokes and the slot, flexure of the cap between the cap spokes and the seam lug (both under the park torque 0.47 N m at most), the soft contact of the model; unproven, bench.")
# body2 reference chain (flat pin and notch)
ref = dict(A=chain("A", 0.0, 22.0, 0.05, 22.0, 0.05, 22.0), B=chain("B", 0.0, 34.0, 0.05, 34.0, 0.05, 34.0))
ref_rel_w = ref["A"]["worst"] + ref["B"]["worst"]; ref_rel_rss = math.sqrt(ref["A"]["rss"] ** 2 + ref["B"]["rss"] ** 2)
flat = dict(A=chain("A", 0.10, 22.0, 0.05, 22.0, 0.05, 22.0), B=chain("B", 0.10, 34.0, 0.05, 34.0, 0.05, 34.0))
flat_rel_w = flat["A"]["worst"] + flat["B"]["worst"]; flat_rel_rss = math.sqrt(flat["A"]["rss"] ** 2 + flat["B"]["rss"] ** 2)
say(f"   body2 reference (flat pin, match-drilled): A {flat['A']['worst']:.3f}, B {flat['B']['worst']:.3f} deg, A to B {flat_rel_w:.3f} deg worst ({flat_rel_rss:.3f} RSS) [calc, body2 formulas]")
RES["park_chain"] = {
    "body2 match-drilled flat pin (reference)": dict(A={k: float(v) for k, v in flat["A"].items() if k != "name"}, B={k: float(v) for k, v in flat["B"].items() if k != "name"}, relative=dict(worst=flat_rel_w, rss=flat_rel_rss)),
    "v3 tapered pin and bush (design of record)": dict(A=dict(worst=A_abs_w, rss=A_abs_rss), B=dict(worst=cB["worst"], rss=cB["rss"]), relative=dict(worst=cS["worst"], rss=cS["rss"]), terms_B=cB["terms"], terms_seam=cS["terms"]),
}
# funnel capture ranges: bush mouth O8 against the nose tip O2.8 (tip centred: the tip is 2.8 mm, the mouth 8 mm: the tip can be off by (8 - 2.8)/2 and still enter the cone)
cap_mm = (PIN["mouth_d"] - PIN["tip_d"]) / 2
capB = math.degrees(cap_mm / PARK_B["r_land"]); capA = math.degrees(cap_mm / PP_SEAM_R); lugA = math.degrees(8.0 / PP_SEAM_R)
say(f"   funnel capture: nose tip O{PIN['tip_d']} into a mouth O{PIN['mouth_d']}: +-{cap_mm:.1f} mm = +-{capB:.1f} deg at r 33 (B) and +-{capA:.1f} deg at r 121 (seam). The seam lug top is 16 mm wide: the pressed pin sits on it only within +-{lugA:.1f} deg [CAD]")
RES["capture_deg"] = dict(A=capA, B=capB, seam_lug_half_width_deg=lugA)
coast_deg = {}
for ab, I_, in (("A", loop_I_A), ("B", loop_I_B)):
    w_ = CREEP["rad_s"]; E_ = 0.5 * I_ * w_ ** 2; th_ = E_ / FRICTION_DRAG_Nm
    coast_deg[ab] = math.degrees(th_)
    say(f"   coast after the torque cut at the creep speed {w_} rad/s: rotor {ab} I = {I_:.4f} kg m2 carries {E_*1e3:.2f} mJ; drag {FRICTION_DRAG_Nm} N m [assumed] stops it in {coast_deg[ab]:.1f} deg (no pin friction counted): inside the funnel capture only if below {capB if ab=='B' else min(capA, lugA):.1f} deg")
RES["coast_after_cut_deg"] = coast_deg
cnt = 2 ** 14
say(f"   encoder: 14 bit over one turn is {360/cnt:.4f} deg per count, {math.radians(360/cnt)*150:.3f} mm at R = 150 [calc; ring and chip class assumed].  v3 telemetry field theta_mech: 16 bit, {THETA_FIELD['lsb_deg']:.5f} deg per LSB, {THETA_FIELD['rate_Hz']} Hz (park_spec.json)")
RES["encoder_deg_per_count"] = 360 / cnt

# ------------------------------------------------------------------------------------------------------------ 2. bearings
span = BRG2["span_mm"]; C_dyn = BRG2["C_N"]; C0 = BRG2["C0_N"]; pre = BRG2["preload_N"]
say(f"\n2. Rotor bearings v2: two 61806-2RS class per rotor [recall: C = {C_dyn:.0f} N, C0 = {C0:.0f} N] now {span} mm apart (v1: 7 mm), preloaded {pre:.0f} N by a wave washer [assumed]")
loop = json.load(open(os.path.join(OUT, "body_mass_loop.json")))
T_A = loop["envelope"][2]["TA"]; T_B = loop["envelope"][2]["TB"]
rows = []
for ab, I, om, T, pull in (("A", loop["I_A"], loop["omA"], T_A, PULL_A), ("B", loop["I_B"], loop["omB"], T_B, PULL_B)):
    H = I * om
    row = dict(rotor=ab, Iz=I, omega=om, H_Nms=H, thrust_N=T, rpm=om * 30 / math.pi)
    n = om * 60 / (2 * math.pi)
    for sp_label, sp in (("v1_7mm", 7.0), ("v2", span)):
        for rate in (0.3, 1.0, 2.0):
            F = H * rate / (sp * 1e-3)                              # radial N on each bearing from the couple (the pair is a force couple)
            P = math.sqrt(F * F + (T / 2) ** 2)                      # dynamic equivalent: thrust shared by the pair
            L10 = (C_dyn / P) ** 3 * 1e6 / (n * 60)
            P0 = F + pre                                             # static: couple radial load plus preload on the most loaded bearing (conservative sum)
            row[f"{sp_label}_F_rate{rate}"] = F; row[f"{sp_label}_L10_h_rate{rate}"] = L10; row[f"{sp_label}_s0_rate{rate}"] = C0 / P0
    dF = 0.05 * pull
    row["asym_N"] = dF; row["L10_h_asym"] = (C_dyn / math.hypot(dF / 2, T / 2)) ** 3 * 1e6 / (n * 60)
    rows.append(row)
    say(f"   rotor {ab}: angular momentum H = I w = {H:.2f} N m s ({row['rpm']:.0f} rpm), thrust {T:.1f} N [mass loop]")
    for rate in (0.3, 1.0, 2.0):
        say(f"     vehicle rate {rate} rad/s: couple {H*rate:.1f} N m; 7 mm span {row[f'v1_7mm_F_rate{rate}']:.0f} N per bearing (L10 {row[f'v1_7mm_L10_h_rate{rate}']:.0f} h, static factor {row[f'v1_7mm_s0_rate{rate}']:.1f}); "
            f"{span} mm span {row[f'v2_F_rate{rate}']:.0f} N (L10 {row[f'v2_L10_h_rate{rate}']:.0f} h, static factor {row[f'v2_s0_rate{rate}']:.1f})")
    say(f"     5 % blade-pull asymmetry ({dF:.0f} N rotating radial load): L10 {row['L10_h_asym']:.2e} h")
RES["bearings"] = rows
r0 = rows[0]
say(f"   static check at 2 rad/s: {r0['v2_F_rate2.0']:.0f} N couple load + {pre:.0f} N preload = {r0['v2_F_rate2.0']+pre:.0f} N on {C0:.0f} N static rating (factor {r0['v2_s0_rate2.0']:.1f}; v1 span 7 mm: factor {r0['v1_7mm_s0_rate2.0']:.1f}). A factor of 2 is the usual floor for moderate shock [recall]. L10 at 1 rad/s is {r0['v2_L10_h_rate1.0']:.0f} h (A) and {rows[1]['v2_L10_h_rate1.0']:.0f} h (B): flights are 3 minutes, so life is not the issue.")
say(f"   tilt play: 10 um radial clearance over {span} mm is {math.degrees(2*0.010/span):.3f} deg (v1: {math.degrees(2*0.010/7.0):.3f} deg). With the {pre:.0f} N preload the clearance is taken up; the preload must exceed the radial-couple unloading: axial preload does not remove the radial couple load, it keeps the balls loaded on both sides [recall bearing practice].")
say(f"   cost: the pair is {span} mm centre to centre, the stack grows 1.4 mm at the top (collar and wave washer) and 0 at the bottom; B stator sleeve bottom was cut by 2 mm to clear rotor A's top collar (clearance {(Z_TIE_B-36)-(Z_TIE_A+16.9):.2f} mm).")

# ------------------------------------------------------------------------------------------------------------ 3. slip rings
say("\n3. Slip rings: what crosses, and the current")
say("   In this body the motor stators are fixed on the mast and the ESCs are fixed on the deck. No motor phase current crosses a ring. The rings carry arm-servo power and the servo bus only.")
ap = ARMS_ACT
sr = {}
if os.path.exists(ap):
    acts = json.load(open(ap))["actuators"]
    for g in "AB":
        ga = [a for a in acts if a["group"] == g]
        i12 = [a["stall_current_A"] if a["supply_V"] == 12.0 else a["stall_current_A"] * a["supply_V"] / 12.0 / 0.9 for a in ga]       # SCS0009 6 V: through a 12 -> 6 V buck, 90 % [assumed]
        n12 = [a["no_load_current_A"] if a["supply_V"] == 12.0 else a["no_load_current_A"] * a["supply_V"] / 12.0 / 0.9 for a in ga]
        one = max(i12); allst = sum(i12); idle = sum(n12)
        V = PACK["V_nom"]; k = 12.0 / (V * 0.9)                    # 12 V rail from the 29.6 V ring supply through a 90 % buck on the rotor board [assumed]
        sr[g] = dict(n_servos=len(ga), stall_all_A_12V=allst, stall_one_A_12V=one, no_load_all_A_12V=idle, ring_A_all_stalled=allst * k, ring_A_one_stalled=one * k, ring_A_idle=idle * k,
                     mass_servos_g=sum(a["mass_g"] for a in ga))
        say(f"   rotor {g}: {len(ga)} servos ({sum(a['mass_g'] for a in ga):.0f} g). At 12 V: all stalled {allst:.1f} A, one stalled {one:.1f} A, idle {idle:.2f} A. "
            f"Through the rings at {V} V with a buck on the rotor board: {allst*k:.1f} A / {one*k:.1f} A / {idle*k:.2f} A")
    RES["slipring"] = sr
else:
    say("   rev5/arms_actuators.json not found")
n_ring = 8
say(f"   drum: {n_ring} rings per rotor [CAD drum_sleeve], ring radius {STACK['drum']['ring_r']} mm, surface speed {loop['omA']*STACK['drum']['ring_r']*1e-3:.1f} m/s (A) and {loop['omB']*STACK['drum']['ring_r']*1e-3:.1f} m/s (B) at hover [calc]")
say("   channel plan per rotor (8 rings): V+ x3, GND x3, servo bus data x2 (one per arm bus). The 29.6 V pack voltage goes through the rings, a buck on the rotor board makes the 12 V and 6 V rails [assumed concept].")
say("   with 2 A per ring [web: SenRing 12-circuit capsule class, 2 A per circuit; the drum here is custom and its rating is not known], 3 rings carry 6 A: enough for one stalled servo at a time and for the idle load, not for all six stalled (6.7 A). Firmware must serialise the servo moves on each rotor.")
say("   speed rating: commodity capsule rings are rated near a few hundred rpm [recall]. These run at 1650 to 1900 rpm. Unproven; bench test first.")
RES["slipring_plan"] = dict(rings=n_ring, plan="V+ x3, GND x3, data x2", per_ring_A=2.0, surface_speed_m_s=dict(A=loop["omA"] * 0.024, B=loop["omB"] * 0.024))

# ------------------------------------------------------------------------------------------------------------ 4. wiring bore fill
say("\n4. Wiring: the mast bore (OD 30, ID 24, 6061)")
wires = [("motor phase leads (2 motors x 3), 10 AWG silicone, 3.59 mm OD [repo sizing.json phase_lead_compare]", 6, 3.59), ("slip ring brush leads (2 drums x 8), 22 AWG, 1.3 mm OD [recall]", 16, 1.3),
         ("encoder boards (2 x 6 wires), 28 AWG, 0.8 mm OD [recall]", 12, 0.8), ("flow and range sensor (6 wires), 28 AWG", 6, 0.8), ("lock A solenoid (2 wires), 26 AWG, 1.0 mm", 2, 1.0),
         ("lock B servo (3 wires), 28 AWG", 3, 0.8), ("rotor board A and B bus taps (4 wires), 26 AWG", 4, 1.0), ("rotor board enable/MCU supply lines, none extra (see below)", 0, 0.8)]
area = sum(n * math.pi / 4 * d * d for _, n, d in wires)
bore = math.pi / 4 * (2 * STACK["mast_ri"]) ** 2
fill = area * 1.6 / bore
for nm, n, d in wires: say(f"   {n:2d} x {nm}")
say(f"   conductor area {area:.0f} mm2, with a 1.6 packing factor {area*1.6:.0f} mm2 in a {bore:.0f} mm2 bore: {fill*100:.0f} % fill (limit {BORE_FILL['limit']*100:.0f} %) [calc]; the power study's own count with its longer wire list is {BORE_FILL['fill']*100:.0f} % [repo sizing.json bore_fill]. Both are inside the limit.")
say("   The 10 AWG phase leads (3.59 mm OD) are 7 percent fatter than the 12 AWG of v1. Six leads side by side at the sleeve notch need 3 x 3.59 = 10.8 mm: the slot is 13 mm wide, 6 mm tall (rounded ends not drawn).")
say("   path v2: ESCs are on the deck top at the two free diagonals (z 11 to 23, r 92 to 136) -> deck hole at the mast top (z +9) -> down the bore -> out of the 13 mm wall slots at the stator sleeve notches (rotor B at az 180, z about -61; rotor A at az 0, z about -116). Brush leads leave through 14 mm slots at az 90 (carrier A, z -137) and az 270 (carrier B, z -6).")
LA = math.hypot(ESC_BOX["W"] / 2 + 92.0 - 15.0, 0) + (11.0 - (Z_TIE_A - 31.0)) ; LB = (ESC_BOX["W"] / 2 + 92.0 - 15.0) + (11.0 - (Z_TIE_B - 31.0))
say(f"   lead length from the ESC edge to the stator pads, routed along the deck and down the bore: rotor B {LB*1.15:.0f} mm, rotor A {LA*1.15:.0f} mm (with 15 % for bends) [calc]; the power study assumed {PHASE_LEAD['length_mm']:.0f} mm: A is about {(LA*1.15/PHASE_LEAD['length_mm']-1)*100:.0f} % longer (+0.01 W of lead loss, no consequence), the rotor B lead is shorter.")
say("   Rotor-board enable and the separate MCU supply: no mechanical consequence. The MCU's own buck takes the V+ rings, the enable of the 12 V and 6 V rails is a GPIO of that MCU, and the order from the fixed side comes over the data ring pair. A hardware enable line would need a 9th ring: the drum cannot grow (B drum top is 0.5 mm under the deck at 16 mm length). [calc, geometry from body_design.py]")
RES["wiring"] = dict(area_mm2=area, bore_mm2=bore, fill_frac=fill, power_study_fill=BORE_FILL["fill"], lead_len_mm=dict(A=LA * 1.15, B=LB * 1.15))

# ------------------------------------------------------------------------------------------------------------ 5. motor thermal
say("\n5. Motor thermal (RO80 class; constants [assumed], see body_params MOTOR).  v1 used a 160 J/K lump for the whole 352 g motor.  That is wrong for a winding that is heated at 80 W: the copper and the stator are the heated mass.")
Pcu = loop["thermal"]["P_cu_each_W"]; Q = loop["Q"]; T_hover = loop["hover_min"] * 60
m_stator = MOTOR["mass_g"] * MOTOR["stator_frac"]
C1 = m_stator * 0.42                       # J/K, stator iron + copper at about 0.42 J/gK [recall]
m_sleeve = math.pi * (19.0 ** 2 - 15.0 ** 2) * 22.5 * 2.7e-3                       # g, the Al sleeve under the stator [CAD]
m_mast = math.pi * (15.0 ** 2 - 12.0 ** 2) * 153.0 * 2.7e-3 + math.pi * 68.0 ** 2 * 2.0 * 2.7e-3 + 0.6 * 0.0     # g, mast tube + deck disc [CAD]
C2 = (m_sleeve + 0.5 * m_mast) * 0.90      # J/K per motor: its own sleeve + half the mast and deck (the two motors share them) (Al 0.9 J/gK) [recall]
R12 = 0.25                                  # K/W stator to sleeve to mast: press-fit contact about 2000 W/m2K over 2.4e-3 m2 plus the sleeve [assumed]
R2a = 4.0                                   # K/W mast and deck to air inside the shell by natural convection and the shell, about 0.25 W/K [assumed]
def run(Pcu_, t_end, C1_=C1, C2_=C2, R12_=R12, R2a_=R2a, dt=0.1, extra=6.0):
    T1 = T2 = 0.0; n = int(t_end / dt)
    for _ in range(n):
        q = Pcu_ + extra
        dT1 = (q - (T1 - T2) / R12_) / C1_; dT2 = ((T1 - T2) / R12_ - T2 / R2a_) / C2_
        T1 += dT1 * dt; T2 += dT2 * dt
    return T1, T2
T1_end, T2_end = run(Pcu, T_hover)
T1_adiab = (Pcu + 6.0) * T_hover / C1
T_v1 = (Pcu + 6.0) * MOTOR["Rth_K_per_W"] * (1 - math.exp(-T_hover / (MOTOR["therm_cap_J_per_K"] * MOTOR["Rth_K_per_W"])))
say(f"   hover torque {Q:.2f} N m ({Q/MOTOR['rated_torque']:.1f} x the listed rated {MOTOR['rated_torque']} N m [web]); copper {Pcu:.0f} W + iron 6 W per motor at hover; hover lasts {T_hover:.0f} s.")
say(f"   stator mass {m_stator:.0f} g -> C1 = {C1:.0f} J/K; sleeve + half of mast and deck {m_sleeve+0.5*m_mast:.0f} g -> C2 = {C2:.0f} J/K per motor; R12 {R12} K/W, R2a {R2a} K/W [assumed]")
say(f"   winding rise at the end of hover: 2-node model {T1_end:.0f} K (mast and deck rise {T2_end:.0f} K); adiabatic stator only {T1_adiab:.0f} K; v1 lump model {T_v1:.0f} K. At 25 C ambient the winding is at {25+T1_end:.0f} C. Class F enamel is 155 C, class H 180 C, and N-grade magnets lose strength above 80 to 150 C depending on grade [recall].")
sens = []
for r12 in (0.25, 0.5, 1.0, 2.0, 4.0):
    t1, _ = run(Pcu, T_hover, R12_=r12); sens.append((r12, t1))
say("   sensitivity to the stator-to-mast resistance R12 (the number I trust least): " + ", ".join(f"{r:.2f} K/W -> +{t:.0f} K ({25+t:.0f} C)" for r, t in sens) + ". Press fit with thermal paste is 0.2 to 0.5 K/W, a dry fit or a PETG-printed carrier would be 2 K/W or worse [assumed].")
RES["thermal"] = dict(P_cu_W=Pcu, C1=C1, C2=C2, R12=R12, R2a=R2a, dT1_end_hover_K=T1_end, dT_adiabatic_K=T1_adiab, dT_v1_lump_K=T_v1, T_hover_s=T_hover, R12_sensitivity=sens)
# options: copper loss scales as Q^2 / Km^2 and Km^2 ~ D^6 L (frame scaling); Km ~ D^3 sqrt(L)
Km = MOTOR["KT_sine_per_Apk"]
opts = []
def opt(name, f_cu, note, dm_g):
    t1, t2 = run(Pcu * f_cu, T_hover)
    opts.append(dict(name=name, P_cu_W=Pcu * f_cu, dT1_K=t1, T_winding_C=25 + t1, d_mass_g_per_motor=dm_g, note=note))
opt("as built (RO80 class, 20 mm stator)", 1.0, "baseline", 0.0)
opt("longer stator on rotor A (+8 mm = 28 mm, the geometry limit)", 20.0 / 28.0, "Km^2 ~ L: copper loss falls with L; limit +8 mm: bell skirt bottom meets rotor A's stator sleeve flange and the pole drum zone", 0.4 * 8 / 20 * MOTOR["mass_g"])
opt("longer stator on rotor B (+4 mm = 24 mm, the geometry limit)", 20.0 / 24.0, "limit +4 mm: B bell skirt bottom is 2.4 mm over rotor A's top collar; the B stator sleeve is already cut 2 mm", 0.4 * 4 / 20 * MOTOR["mass_g"])
opt("same frame, winding KV 160 with a 2:1 second stage (not designed)", 1.0 / 2.56, "R falls as 1/KV^2 at the same current at half the torque per turn; needs the 8S no-load speed 325 rad/s above the 2 x 199 rad/s = 398 rad/s motor speed: it does NOT; needs 12S or KV 105 with 1.5:1", 60.0)
opt("diameter +12 % (RO90 class, not a part number: scaling only)", 1.0 / 1.12 ** 6 * 1.0 * (1.0 / 1.0), "blocked: the bell skirt corner is 1.3 mm inside the pocket sphere r 78.5 already (checked); a bigger bell hits the arm pockets", 90.0)
say("   options (copper loss ~ Q^2 / Km^2, Km^2 ~ D^6 L [calc scaling]); winding temperature at the end of a hover of the same length:")
for o in opts:
    say(f"     {o['name']}: copper {o['P_cu_W']:.0f} W, winding rise {o['dT1_K']:.0f} K ({o['T_winding_C']:.0f} C), mass {o['d_mass_g_per_motor']:+.0f} g per motor. {o['note']}")
RES["thermal_options"] = opts
t_end_ = 25 + T1_end
say(f"   cooling path v2 (drawn): stator -> Al sleeve (22.5 mm, 4 mm wall) -> mast -> deck -> ESC plates (the ESC plates are Al 2 mm). Nothing leaves the ball except through the PETG shell, so the heat of a flight stays inside as stored heat: mast and deck rise {T2_end:.0f} K at the end of hover.")
say(f"   verdict: with the press-fit path (R12 {R12} K/W) the winding ends hover at {t_end_:.0f} C: inside class F (155 C). With a poor path (R12 2 K/W) it is {25+sens[3][1]:.0f} C: not acceptable. So the thing to bench-test is R12, and a winding NTC in the end turns is required (flight policy: abort hover at 130 C). A second hover needs a cool-down: the mast and deck are {25+T2_end:.0f} C and cool through the PETG shell only.")
say("   8S is already the design (the v1 6S question is closed). A second stage or a different motor is not needed for the 3 minute hover if R12 is as assumed. For a 5 minute hover the longer stators (A +8 mm, B +4 mm) are the first step, and they cost 56 g and 28 g per motor (mass-loop cost about 0.1 min each).")

# ------------------------------------------------------------------------------------------------------------ 6. summary of shaft loads
say("\n6. Check of the shell-drive torque path")
Q = loop["Q"]
FA = Q / 4 / 0.048; MA = FA * 0.052; sA = 6 * MA / (2e-3 * (14e-3) ** 2) / 1e6
FB = Q / 4 / 0.088; MB = FB * 0.109; sB = 6 * MB / (3e-3 * (12e-3) ** 2) / 1e6
say(f"   motor torque {Q:.2f} N m reaches each shell through the hub plate and 4 spokes.")
say(f"   rotor A spokes (14 x 2 mm CFRP, 52 mm long on the cone line, mean radius 48 mm): {FA:.1f} N tangential each, root bending stress {sA:.0f} MPa [calc]")
say(f"   rotor B spokes (12 x 3 mm CFRP, 109 mm long, mean radius 88 mm): {FB:.1f} N tangential each, root bending stress {sB:.0f} MPa [calc]")
say("   these are the steady hover torque only; angular-acceleration and arm-contact loads are not included.")
RES["spokes"] = dict(A_N=FA, A_MPa=sA, B_N=FB, B_MPa=sB)


# ------------------------------------------------------------------------------------------------------------ 7. B body-hinge lock load path into the band wall
say("\n7. B body-hinge lock load path (rev 5 loads.json / cephalo0-rev5.md section 8 [repo]): the Ø4 bolts L0 (+y and -y) hold the root segment at a lever of 24 mm about the body hinge pin")
F_hov, F_max = 1047.0, 1369.0       # N per bolt: rev 5 sim at hover and at 2060 rpm [repo rev5 md]; task statement 1047 N each at 2060 rpm (hand), 41 to 53 N m
d = 4.0; Z_b = math.pi * d ** 3 / 32; A_b = math.pi * d ** 2 / 4
say(f"   design load {F_max:.0f} N per bolt (rev 5 simulation at 2060 rpm; hover {F_hov:.0f} N). Moment {F_max*0.024:.1f} N m at 24 mm for one bolt: 41 to 53 N m hand numbers = 1708 to 2208 N per pair at 24 mm: two bolts share it [repo].")
for lbl, e in (("load applied at the lug mid-length, reaction at the bush mid-length (v2 housing: bush y 40.3 to 46.0)", None),):
    pass
# the bolt is a cantilever from the inner face of its bush; the arm's lug bore (y 32 to 40, 8 mm engaged) loads it at its mid-length y = 36
lug_mid = 36.0
rows7 = []
for lbl, y_face, dd in (("v2 as drawn (bush inner face y 40.3), Ø4", 40.3, 4.0), ("bush extended inward to y 38.5 (arm lug bore must start at y 38.5), Ø4", 38.5, 4.0), ("bush extended to y 38.5, bolt Ø5 (needs rev 5 change)", 38.5, 5.0)):
    e = y_face - lug_mid
    Zb = math.pi * dd ** 3 / 32
    M = F_max * e
    sig = M / Zb; tau = F_max / (math.pi * dd ** 2 / 4)
    rows7.append(dict(case=lbl, e_mm=e, sigma_MPa=sig, tau_MPa=tau))
    say(f"   bolt bending, {lbl}: lever e = {e:.1f} mm, M = F e = {M:.0f} N mm, bending stress {sig:.0f} MPa (shear {tau:.0f} MPa). Steel yield needed for SF 1.3: {1.3*sig:.0f} MPa (4140 or 17-4 PH hardened is about 1000 to 1400 MPa [recall]; an A2 screw is 450 MPa).")
RES["bolt_bending"] = rows7
# bush and doubler bearing
t_w, t_d = 1.2, 2.3
say(f"   bearing of the bush on the wall stack: bush OD 8 through {t_w} mm PETG + {t_d} mm Al doubler: Al part {F_max/(8.0*t_d):.0f} MPa (6061-T6 bearing yield above 400 MPa [recall]: OK), PETG part {F_max/(8.0*t_w):.0f} MPa (PETG about 50 MPa: NOT OK alone, it must not carry the load: the doubler must).")
say(f"   bearing of the bolt in its own bush (length 5.7 mm): {F_max/(4.0*5.7):.0f} MPa on hardened steel: OK; in the arm's PETG-printed lug the arm engineer owns that (1369 N / (4.4 x 8) = {F_max/(4.4*8.0):.0f} MPa on printed PETG: the arm needs a steel insert, rev 5 open item).")
# doubler to wall bond and screws
A_bond = (124.0 + 148.4) / 2 * math.radians(18.0) * (148.4 - 124.0) * 0.7
say(f"   doubler bond: footprint about {A_bond:.0f} mm2 (sector r 124 to 148.4, +-9 deg, 70 % wetted), shear {F_max/A_bond:.2f} MPa. PETG lap shear with structural adhesive is about 2 to 4 MPa [recall]: factor {2.0/(F_max/A_bond):.0f} to {4.0/(F_max/A_bond):.0f}. Four M2 screws through doubler and wall are added as the primary path: each carries {F_max/4:.0f} N in shear on a 1.2 mm PETG hole bearing {F_max/4/(2.0*1.2):.0f} MPa: NOT OK for PETG alone, so the wall at the bolt is the doubler and a 0.8 mm steel washer plate inside; the doubler carries the screws. [design intent, not drawn]")
# the skin cannot be the path
E_p, nu = 2100.0, 0.38; t = 1.2; Rr = 150.0
k_skin = 4 * E_p * t ** 2 / (Rr * math.sqrt(3 * (1 - nu ** 2)))
d_skin = 0.9 * F_max / k_skin
say(f"   the skin as the path: point-load stiffness of a spherical shell 4 E t^2 / (R sqrt(3(1-nu^2))) = {k_skin:.0f} N/mm [recall formula, PETG E {E_p:.0f} MPa [recall]]: the radial part of the bolt force (0.9 x {F_max:.0f} N) moves the wall {d_skin:.0f} mm. The skin cannot be the path.")
# CFRP tie strap to the hub
A_s = 6.0 * 3.0
say(f"   needed instead: the radial part of the bolt force goes by tension into the hub: a UD CFRP strap 6 x 3 mm from each doubler to the B plate bar end (r 70, az 90 and 270) along y = 47 to 49 (outside the pocket, inside the sphere). Strap stress {0.9*F_max/A_s:.0f} MPa (CFRP UD tension above 1000 MPa [recall]; the screwed end bearing governs). L1 (z -29) sits at the band ring plane z -30.25: its doubler overlaps the CFRP ring (3 x 4 mm), the other two bolts (z -39.4) are 9 mm below it. The ring alone cannot carry a radial point load at its broken end: cantilever of 68 mm to the spoke gives {1232*68**3/(3*70e3*16):.0f} mm deflection at 1232 N [calc: E 70 GPa assumed, I = 3 x 4^3/12].")
say("   what is needed (NOT drawn, no CAD check possible yet): (a) hardened steel bolts, 4 mm minimum, bush as long as the arm engineer's lug allows; (b) Al doubler 2.3 mm bonded and screwed (drawn); (c) four CFRP tie straps (one per side of each B arm), 90 mm of 6 x 3 mm UD, about 2.4 g each: 10 g, carried as a lumped mass 'tie_straps_B' in the parts list; (d) a steel insert in the arm lug (arm engineer).")
say("   MuJoCo check: the rev 5 MuJoCo model already carries 1047 N / 807 N per bolt at hover and 1369 / 1050 N at 2060 rpm with 0.3 mm of play [repo rev5 sim]. This body2 model attaches the arms to rigid cap and band bodies, so the wall flexibility is NOT in it: the wall path is hand calculation only. [fidelity statement]")
RES["lock_path"] = dict(F_max_N=F_max, skin_stiffness_N_per_mm=k_skin, skin_deflection_mm=d_skin, bond_shear_MPa=F_max / A_bond, strap_stress_MPa=0.9 * F_max / A_s, bolt=rows7)

# ------------------------------------------------------------------------------------------------------------ 8. mast wall slots
say("\n8. Mast wall slots (4 slots, 13 or 14 mm wide, 6 mm tall, rounded ends)")
I0 = math.pi / 64 * (30.0 ** 4 - 24.0 ** 4); Z0 = I0 / 15.0
def net_I(w):
    th = 2 * math.asin(w / 2 / 15.0)           # slot arc angle at the OD, rad
    # remove the arc sector between r 12 and 15 centred on the +x side (worst: the slot on the tension side)
    return I0 - (0.25 * (15.0 ** 4 - 12.0 ** 4) * (th / 2 + math.sin(th) / 4 * 0) * 0.0) - (15.0 ** 4 - 12.0 ** 4) / 8.0 * (th - math.sin(th) * 0.0) * 0.0
# numeric net section by sampling
def net_section(w):
    n = 20000; dA = []; tot = 0.0; Itot = 0.0
    rr = np.linspace(12.0, 15.0, 61); aa = np.linspace(-math.pi, math.pi, 1441)
    R_, A_ = np.meshgrid(rr, aa, indexing="ij"); y = R_ * np.sin(A_); x = R_ * np.cos(A_)
    mask = ~((x > 0) & (np.abs(y) < w / 2))          # slot on +x, passes through the wall
    dArea = R_ * (rr[1] - rr[0]) * (aa[1] - aa[0])
    Ar = (dArea * mask).sum(); xc = (x * dArea * mask).sum() / Ar
    Ix_bend_about_y = ((x - xc) ** 2 * dArea * mask).sum()          # bending that stretches the slotted side
    return Ar, Ix_bend_about_y, xc
A0 = math.pi * (15.0 ** 2 - 12.0 ** 2)
for w in (13.0, 14.0):
    Ar, Ixn, xc = net_section(w)
    Ktg = 3.0                                # hole in a wide plate in tension [recall]; slot ends are rounded, so this is conservative
    M = loop["I_A"] * loop["omA"] * 2.0      # N m: gyro couple at 2 rad/s, all of it on the mast (worst case)
    ymax = 15.0 + abs(xc)
    sig = M * 1e3 * ymax / Ixn * Ktg
    say(f"   slot {w:.0f} mm: net area {Ar/A0*100:.0f} % of the tube, net second moment {Ixn/I0*100:.0f} %; couple {M:.1f} N m (2 rad/s gyro, all on the mast) gives {sig:.0f} MPa with Kt {Ktg} against 6061-T6 yield 275 MPa [recall]: factor {275/sig:.1f}")
    RES[f"mast_slot_{int(w)}"] = dict(area_frac=Ar / A0, I_frac=Ixn / I0, sigma_MPa=sig, couple_Nm=M)
say(f"   torque: motor reaction {loop['Q']:.2f} N m on a tube of J = {math.pi/32*(30.0**4-24.0**4):.0f} mm4: shear {loop['Q']*1e3*15.0/(math.pi/32*(30.0**4-24.0**4)):.1f} MPa: negligible. Axial: vehicle weight {loop['mass_kg']*9.81:.0f} N on {A0:.0f} mm2 = {loop['mass_kg']*9.81/A0:.2f} MPa. Landing and ball-mode shocks are NOT checked.")
say("   slot positions: A phase slot at az 0, z -119.5 to -113.5; B phase slot at az 180, z -64.25 to -58.25; carrier slots at az 90 (z -140 to -134) and az 270 (z -9 to -3): no two slots in one azimuth line, 55 mm or more apart in z. Stator sleeve notches at the same azimuth and z as the phase slots (drawn). Not drawn: edge deburring and the grommets that protect the 10 AWG insulation.")

# ------------------------------------------------------------------------------------------------------------ 9. retention
say("\n9. Retention of rotor boards and drum sleeves at 2060 rpm (216 rad/s)")
w2 = (RPM_MAX_B * math.pi / 30) ** 2
for nm, m_g, r_mm in (("rotor board (30 g, centre of mass r 31 mm)", BOARD_MASS["rotor"], 31.0), ("drum sleeve B (35 g, r 26 mm)", 35.0, 26.0)):
    Fc = m_g * 1e-3 * w2 * r_mm * 1e-3
    say(f"   {nm}: centrifugal {Fc:.0f} N ({Fc/(m_g*1e-3*9.81):.0f} g)")
Fb = BOARD_MASS["rotor"] * 1e-3 * w2 * 0.031
say(f"   board: 4 x M2.5 screws into the 4 mm plate and the 1 mm flange at r 30: {Fb/4:.0f} N per screw in shear, bearing on the 1.6 mm FR4 hole {Fb/4/(2.5*1.6):.1f} MPa (FR4 bearing about 300 MPa [recall]): OK with margin {300/(Fb/4/(2.5*1.6)):.0f}. The board is a ring with its ID 1 mm outside the boss: it also bears on the boss when it moves outward? No: the centrifugal load pushes it OUT; the screws hold it. Drawn: screws and 6 mm slot.")
sig_h = RHO["PETG"] * 1e3 * w2 * (0.028) ** 2 / 1e6
say(f"   drum sleeve: hoop stress rho w^2 r^2 = {sig_h:.3f} MPa on PETG (yield about 50 MPa [recall]): no issue by itself. Retention of the sleeve to the boss is by bond plus 3 x M2 screws through the flange [assumed, not drawn]; torque from 8 brush pairs at 0.05 N each and r 0.024 m is 0.02 N m: trivial. The risk is thermal: the sleeve sits 16 mm above the boss, 40 mm from the stator, and PETG softens near 70 to 80 C [recall]; the winding is at {25+T1_end:.0f} C at the end of hover (section 5). Unproven: a bench test of the sleeve temperature.")

# ------------------------------------------------------------------------------------------------------------ 11. CG trim
say("\n10. CG trim to 1.5 mm")
say("   v1 had two brass slugs on M5 screws: 6.7 g x 20 mm = 134 g mm each, 0.03 mm of CG: no authority at all. v2 removes them.")
say("   v2: (a) the pack and the BMS are shifted on the tray by up to 1.5 mm per stage axis at build (CAD), (b) two steel-disc ballast cups on the stage +x' and +y' outrigger ends (r 134, 14 mm deep, 16.4 g each when full), (c) the stage neutral in firmware.")
say("   authority: a cup moves from half to full or empty: +-8.2 g at r 134 = +-1100 g mm = +-0.21 mm of CG each; the pack and BMS (551 g) shifted by 1.5 mm give 826 g mm = 0.16 mm; the stage neutral: 551 g x 30 mm of travel = 3.1 mm of CG for the full travel, so 1 mm of CG costs 9.6 mm (32 %) of the steering travel [calc].")
say("   scatter [assumed]: arm masses +-3 g at r 100 (300 g mm), harness 70 g +-20 mm (1400 g mm), pack seating +-1 mm (531 g mm): about 1700 g mm worst case, 0.32 mm of CG. So the CAD value (0.55 mm) plus scatter stays inside 1.5 mm without any ballast; the cups are there for the measured offset.")

# ------------------------------------------------------------------------------------------------------------ 10. avionics room
say("\n11. Avionics room (for the avionics engineer)")
zA0 = AVIONICS_STACK_Z0
def rho_in(z): return math.sqrt((R - WALL) ** 2 - z ** 2)
rows10 = []
for z in (85.5, 100.0, 114.0, 125.0, 135.0, 140.0, 144.0):
    rows10.append(dict(z=z, rho_inner_mm=rho_in(z), side_for_square_mm=(rho_in(z) - 3.0) * math.sqrt(2.0)))
say("   free column above the pack top (z 75.5, BMS to 83.5): from z %.1f mm to the top of the shell. The inner shell radius at height z, and the largest square board (3 mm edge clearance) that fits:" % zA0)
for r_ in rows10: say(f"     z {r_['z']:.0f}: inner radius {r_['rho_inner_mm']:.1f} mm, square side {r_['side_for_square_mm']:.0f} mm")
vol_used = 3 * 50 * 50 * 8
say(f"   now: three boards 50 x 50 x 8 at z 85.5 / 96.5 / 107.5 ({vol_used/1e3:.0f} cm3, 3 x 3 mm gaps), hung from the shell by three CFRP ribs at z 96.5 to 99.5 (az 30, 150, 270). The eye camera sits at x 112 to 122 above pocket phi 100 (z 24 to 42).")
cap_n = 0
z_top = 135.0
n_boards_possible = int((z_top - zA0 + 3.0) // 11.0)
say(f"   growth: boards of 50 x 50 x 8 on an 11 mm pitch: {n_boards_possible} boards from z {zA0} to {z_top} (an 8 mm board needs 3 mm for the standoff and the clearance); a 60 x 60 board fits up to z {math.sqrt((R-WALL)**2-(3+60/math.sqrt(2))**2):.0f} mm.")
say("   what limits it, in order: (1) the pack sweep below: BMS top is z 83.5 at stage zero and the stage moves it +-30 mm in x' and y' under the lowest board: the stack must stay above z 85.5; (2) the eye pocket and camera at +x (x 100 to 125, z 24 to 42): not a limit above z 45; (3) the upper shell radius: at z 140 the inner radius is only {0:.0f} mm, so the top boards are limited to about 50 mm squares; (4) the CG height: every 100 g at z 110 raises the CG by {dz:.1f} mm (the CG is at z -31 now, below the sphere centre; raising it is a flight question); (5) mass: each 50 g costs {dm:.2f} min of hover [mass loop envelope]; (6) the 3 CFRP ribs: no more than 3 attachment points per 120 degrees. Heat: boards are in still air inside a plastic ball (the only heat path is the shell); 3 W total is acceptable, 10 W is not [assumed].".format(rho_in(140.0), dz=100.0 * (110.0 + 31.0) / (loop["mass_kg"] * 1e3), dm=0.05 * (loop["envelope"][1]["hover_min"] - loop["envelope"][3]["hover_min"]) / 0.4))
RES["avionics_room"] = dict(rows=rows10, z_start=zA0, n_boards_possible=n_boards_possible, boards_now=3)


# ------------------------------------------------------------------------------------------------------------ 12. park pins: loads, strength, servo
say("\n12. Park pins (v3): loads, strength, servo force, stroke, torque path")
_parts, _sh = BD.build(); PN = {p.name: p for p in _parts}
d_ = PIN["d"]; Zp = math.pi * d_ ** 3 / 32.0
eB = 4.125 - (-4.0); eS = -52.0 - (-68.0)       # lever: from the guide edge to the middle of the bush [CAD z values of park_parts.py]
cap = {"B": PIN["yield_MPa"] * Zp / eB, "seam": PIN["yield_MPa"] * Zp / eS}
shear_cap = 0.58 * PIN["yield_MPa"] * math.pi * d_ ** 2 / 4
say(f"   pin O{d_:g} {PIN['mat']} yield {PIN['yield_MPa']:.0f} MPa [recall]; bending section modulus {Zp:.1f} mm3; the pin is a cantilever from the lower edge of its guide to the middle of the bush: lever B {eB:.1f} mm, seam {eS:.1f} mm [CAD]")
say(f"   bending capacity at yield: B pin {cap['B']:.0f} N, seam pin {cap['seam']:.0f} N each; with a factor 1.5: {cap['B']/1.5:.0f} N and {cap['seam']/1.5:.0f} N.  Shear capacity (0.58 yield) {shear_cap:.0f} N: not the limit.")
loop = json.load(open(os.path.join(OUT, "body_mass_loop.json")))
tq = {"ESC creep torque cap (0.47 N m)": CREEP["torque_cap_Nm"], "T3 disturbance (0.3 N m, arm contact or wind)": 0.3, "ESC plant cap while pinned (1.0 N m, repo cx_esc.c park_torque limit)": CREEP["plant_cap_Nm"]}
RES["park_pin"] = dict(capacity_N=cap, lever_mm=dict(B=eB, seam=eS), loads=[])
for nm, T in tq.items():
    fB = T / (PARK_B["r_land"] * 1e-3); fS = T / (PP_SEAM_R * 1e-3) / 2.0
    RES["park_pin"]["loads"].append(dict(case=nm, torque_Nm=T, B_N=fB, seam_N_each_two_pins=fS))
    say(f"   {nm}: B pin {fB:.0f} N ({fB/cap['B']*100:.1f} % of capacity), each of two seam pins {fS:.0f} N ({fS/cap['seam']*100:.1f} %)")
phys = os.path.join(OUT, "physics.json")
if os.path.exists(phys):
    ph = json.load(open(phys)).get("T4", {})
    for w in ("B", "A"):
        if w in ph:
            say(f"   T4 coast catch (MuJoCo, soft contacts): rotor {w} caught up to {ph[w]['w_catch_released']:.1f} rad/s released at the yield load, up to {ph[w].get('w_catch_sf15', float('nan')):.1f} rad/s with a factor 1.5 [sim, body_physics.py T4]; body2 caps were A 4, B 2 rad/s")
    RES["park_pin"]["T4"] = {w: ph[w] for w in ph if w in ("A", "B")}
else:
    say("   physics.json not found: run body_physics.py for the T4 numbers")
bush_B = F = cap["B"]; L_B, L_S = 4.75, 10.0
say(f"   bush bearing at the yield load: B {cap['B']/(d_*L_B):.0f} MPa on the hardened bush (length {L_B} mm), {cap['B']/(PIN['bush_od']*L_B):.0f} MPa on the Al flange; seam {cap['seam']/(d_*L_S):.0f} MPa on the bush (length {L_S:.0f} mm), {cap['seam']/(PIN['bush_od']*L_S):.0f} MPa on the Al lug; 6061-T6 bearing yield about 400 MPa [recall]: OK, the pin yields first (the pin is the fuse)")
say("   F4 (BMS cut-off at hover, physics A6.2): the 'pin' loads of 0.34 to 6.5 kN in that table are the ARM LOCK BOLTS (limit F4a 2.1 kN) [repo physics md, I read it so]; the park pins are retracted in flight (bistable detent, fail as is) and are not in that path. If a drop on the ground hits with the pins engaged, 6.5 kN is 2.5 times the B pin and 4.9 times the seam pin yield load: the pins bend, the bushes and lugs do not (see bearing above).")
# servo
sv = SERVO_PARK
st_B, st_S = 8.5, 18.0
rows_sv = []
for nm, st, r_h in (("B park pin", st_B, 6.0), ("seam pin", st_S, 11.0)):
    th = 2 * math.degrees(math.asin(min(1.0, st / (2 * r_h)))); F_pin = sv["stall_Nm"] / (r_h * 1e-3); F_eff = 0.8 * F_pin
    margin = F_eff / (PIN["detent_N"] + 0.5 + 1.0)
    rows_sv.append(dict(pin=nm, stroke_mm=st, horn_radius_mm=r_h, swing_deg=th, force_N_stall=F_pin, force_eff_N=F_eff, margin_over_detent_friction=margin))
    say(f"   servo {sv['name']} (stall {sv['stall_Nm']} N m [repo servos.py]): {nm} stroke {st} mm, horn radius {r_h} mm gives a swing of {th:.0f} deg and {F_pin:.0f} N at stall ({F_eff:.0f} N with a 0.8 link factor); the detent is {PIN['detent_N']} N plus friction 1.5 N: margin {margin:.1f}")
RES["park_servo"] = rows_sv
say(f"   drawn horn of the seam unit is 8 mm radius (park_parts.py): too short for 18 mm of stroke (the maximum is 2 x 8 = 16 mm at 180 deg); the horn must be 11 mm radius or the shaft moved: OPEN ITEM, not redrawn")
say(f"   compliant link: spring {PIN['spring_k_N_mm']} N/mm, preload {PIN['spring_pre_N']} N, so the pin presses with 5 to 7 N while the rotor creeps; friction at the surface (mu 0.3 [assumed]) is 1.5 to 2.1 N per pin: a drag of {0.3*PIN['spring_pre_N']*PARK_B['r_land']*1e-3:.3f} N m (B) and {2*0.3*PIN['spring_pre_N']*PP_SEAM_R*1e-3:.3f} N m (A, two pins) that the creep speed loop has to push through (T4: a released rotor at 0.3 rad/s stops short of the seam bush).")
# torque path
say("   torque path while parked: A -> cap spokes -> the two seam lugs -> seam pins -> band (B) -> B spokes and the B drum flange -> B pin -> bracket on the deck underside -> deck -> mast.  So the B pin carries A and B together: capacity "
    f"{cap['B']*PARK_B['r_land']*1e-3:.0f} N m at yield; the seam pins {cap['seam']*PP_SEAM_R*1e-3:.0f} N m each at yield.  Loads in service are at most the ESC cap 0.47 N m (creep) or 1.0 N m (plant cap) plus the arm contact, below 1.5 N m: a factor of 50 or more.")
say("   the seam unit survives the arm hardware only because of the rotor layering: A hardware reaches z -57 at r 110 to 134, B hardware z -58 and up (probe in out/probe.py); the pin tips (retracted at z -55) clear A hardware by 2 mm [CAD sweep check passes]")

# ------------------------------------------------------------------------------------------------------------ 13. park sequence timing
say("\n13. Park sequence: timing and what the ESC does (firmware: cx_esc.c brake, creep, cut 0.15 deg early)")
for ab, I_, w0 in (("A", loop["I_A"], loop["omA"]), ("B", loop["I_B"], loop["omB"])):
    tb = I_ * w0 / (MOTOR["KT_sine_per_Apk"] * 50.0); w_idx = 1.0
    t_idx = 2 * math.pi / w_idx
    t_creep = math.radians(10.0) / CREEP["rad_s"]
    say(f"   rotor {ab}: brake from hover {tb:.1f} s at the 50 A limit (regen {0.5*I_*w0**2:.0f} J into the pack), index search at {w_idx} rad/s: at most {t_idx:.1f} s for a full turn, final creep from 10 deg at {CREEP['rad_s']} rad/s {t_creep:.1f} s, cut 0.15 deg early, pin in; about {tb+t_idx+t_creep+1.0:.0f} s in all")
RES["park_time_s"] = {ab: dict(brake=(I_ * w0 / (MOTOR["KT_sine_per_Apk"] * 50.0))) for ab, I_, w0 in (("A", loop["I_A"], loop["omA"]), ("B", loop["I_B"], loop["omB"]))}
say("   order: B first (pin B on the fixed body), then A (seam pins on the lugs while B is held): A to the index search cannot happen before B is pinned, because the seam index is relative to B.  Both motors released only after the pins are in and the detents hold.")
say(f"   telemetry: new field theta_mech u16, {THETA_FIELD['lsb_deg']:.5f} deg per LSB, zero at the index pellet, {THETA_FIELD['rate_Hz']} Hz, frame 16 to 20 bytes with idx_count (u8) and flags (u8: pin_in bits, index seen); angle14 stays the electrical angle (14 pole pairs) [calc]")

# ------------------------------------------------------------------------------------------------------------ 14. ESC housing, tray, cable path
say("\n14. ESC housing, tray, cable path (v3)")
E_ = ESC_BOX
say(f"   housing {E_['L']:.1f} x {E_['W']:.1f} x {E_['H']:.1f} mm = board {ESC_BOARD['L']} x {ESC_BOARD['W']} x {ESC_BOARD['H']} + 2 x {ESC_WALL} mm wall [repo power2 s7 + calc]; PETG, drawn closed, mass {PN['esc_housing_A'].props()[0]:.1f} g; plate 2 mm Al {PN['esc_plate_A'].props()[0]:.1f} g")
rmax = {nm: float(np.linalg.norm(np.asarray(PN[nm].solid.to_mesh().vert_properties)[:, :3], axis=1).max()) for nm in ("esc_housing_A", "esc_housing_B", "esc_plate_A", "esc_plate_B")}
for nm, r_ in rmax.items(): say(f"   {nm}: farthest corner at r {r_:.2f} mm from the centre, shell inner radius {R-WALL:.1f}: margin {R-WALL-r_:.2f} mm [CAD]  (power2 states 1.17 mm [repo])")
zt = BD.Z_TRAY[0]; say(f"   tray bottom z {zt:.1f}, housing top z {PN['esc_housing_A'].solid.bounding_box()[5]:.1f}: {zt-PN['esc_housing_A'].solid.bounding_box()[5]:.2f} mm [CAD]")
RES["esc_box"] = dict(box=E_, rmax=rmax, shell_margin_mm={k: R - WALL - v for k, v in rmax.items()})
od10 = PHASE_LEAD["od_mm"]; od28 = 0.8
rows_b = [("10 AWG silicone phase lead, OD %.2f" % od10, od10, "3 x OD (high-flex silicone) and 4 x OD (general) [recall]", 12.0, "mast bore radius 12 mm: the lead must turn from the deck (horizontal) into the bore"),
          ("28 AWG pigtail (pose, sensor), OD 0.8", od28, "3 x OD", 4.0, "bend at the connector exits and the arm hinges, 4 mm radius available [assumed]"),
          ("FFC / FPC to the sensor board and the pose flex", 0.3, "1.0 mm minimum bend radius for 0.1 mm flex [recall]", 3.0, "radius at the housing corner [assumed]")]
for nm, od, rule, avail, where in rows_b:
    r3, r4 = 3 * od, 4 * od
    say(f"   {nm}: bend radius needed {r3:.1f} mm (3 x OD) to {r4:.1f} mm (4 x OD); available {avail:.1f} mm: {where}: {'OK at 3 x OD only' if r3 <= avail < r4 else ('OK' if r4 <= avail else 'NOT OK')}")
RES["bend_radii"] = [dict(wire=nm, od=od, r3=3 * od, r4=4 * od, avail=av) for nm, od, rule, av, where in rows_b]
say(f"   ESC to stator cable path: from the housing edge along the deck top to the mast hole (r 15), down the bore, out of the 13 mm wall slot at the stator sleeve; length B {LB*1.15:.0f} mm, A {LA*1.15:.0f} mm [calc, section 4]; 3 leads side by side need {3*od10:.1f} mm of the 13 mm slot")
say("   hold-up capacitor: see section 16; the cable exit of each housing is on the mast side (a 12 x 8 mm notch in the housing wall, not drawn) [assumed]")

# ------------------------------------------------------------------------------------------------------------ 15. thermal 63 C against 60 C
say("\n15. ESC box heat: 63.2 C against the 60 C limit at max thrust held for 184 s (design2 s_thermal), recomputed for this body")
SZ = json.load(open(os.path.join(HERE, "..", "electronics", "design2", "sizing.json")))
FSW, E_REF = 20e3, 25e-6
R_LEG = 1.45 * 2.6e-3 / 2 + 0.5e-3 + 0.3e-3; P_LOGIC = 1.6; T_AMB = 25.0
def losses(ipk, vbus):
    pc = 3 * (ipk / math.sqrt(2)) ** 2 * R_LEG; ps = 3 * FSW * E_REF * (vbus / 30.0) * (2 * ipk / math.pi / 30.0); return pc + ps + P_LOGIC
cases = {"hover (sizing, 35.3 A peak)": (SZ["operating_points"]["hover"]["rows"]["soc50"]["B"]["iq_pk"], SZ["operating_points"]["hover"]["rows"]["soc50"]["vbus"]),
         "max thrust held (41.5 A peak, 25.9 V)": (SZ["headline"]["max_thrust_iq_pk"], SZ["headline"]["max_thrust_V_soc15"])}
def one_node(P, T, R_box, C_box, d_air):
    return T_AMB + d_air + P * R_box * (1 - math.exp(-T / (R_box * C_box)))
# design2 constants
H_EXT, A_EXT = 8.0, 45.6e-4; R_EXT = 1 / (H_EXT * A_EXT); R_PLATE = 8.0; R_BOX = 1 / (1 / R_EXT + 1 / R_PLATE); C_BOX = 42.0
T_d2 = 183.8; P_ROB_d2 = 2 * (79.5 + 6.0 + 8.2) + 14.0; C_ROB_d2 = 5.26e3 * 0.9; d_air_d2 = P_ROB_d2 * T_d2 / C_ROB_d2
# this body: mass 5.42 kg, hover 2.73 min, copper 82 W, ESC loss from the loop
P_ROB = 2 * (loop["thermal"]["P_cu_each_W"] + 6.0 + 8.5) + 14.0; T_h = loop["hover_min"] * 60.0; C_ROB = loop["mass_kg"] * 1e3 * 0.9; d_air = P_ROB * T_h / C_ROB
say(f"   design2 as written: robot loss {P_ROB_d2:.0f} W, 5.26 kg, hover 183.8 s: interior air +{d_air_d2:.1f} K, box R {R_BOX:.2f} K/W, C {C_BOX:.0f} J/K (reproduces its 63.2 C at max thrust)")
say(f"   this body: robot loss {P_ROB:.0f} W [copper {loop['thermal']['P_cu_each_W']:.0f} W each from the mass loop, ESC 8.5 W], {loop['mass_kg']:.2f} kg, hover {T_h:.0f} s: interior air +{d_air:.1f} K")
th = {}
for nm, (ip, vb) in cases.items():
    P_ = losses(ip, vb)
    t_d2 = one_node(P_, T_d2, R_BOX, C_BOX, d_air_d2)
    t_v3 = one_node(P_, T_h, R_BOX, C_BOX, d_air)            # same box model, shorter hover, heavier robot
    th[nm] = dict(P_W=P_, T_design2_C=t_d2, T_this_body_184s_C=one_node(P_, 183.8, R_BOX, C_BOX, d_air), T_this_body_hover_len_C=t_v3)
    say(f"   {nm}: {P_:.1f} W; design2 {t_d2:.1f} C; this body at 184 s {th[nm]['T_this_body_184s_C']:.1f} C, at its hover length {T_h:.0f} s {t_v3:.1f} C")
# v3 box: PETG housing 60.8 cm2 outer, 15.8 g PETG + 35 g board + 16.8 g Al plate
A_h = 2 * (E_["L"] * E_["W"] + E_["L"] * E_["H"] + E_["W"] * E_["H"]) * 1e-2 * 1e-2     # m2: use 1e-6 below
A_h = 2 * (E_["L"] * E_["W"] + E_["L"] * E_["H"] + E_["W"] * E_["H"]) * 1e-6
C_v3 = 15.8 * 1.3 + 35.0 * 0.9 + 16.82 * 0.9
V2b = ESC_BOX_V2; A_v2 = 2 * (V2b['L'] * V2b['W'] + V2b['L'] * V2b['H'] + V2b['W'] * V2b['H']) * 1e-6
expo = A_EXT / A_v2                          # exposed fraction implied by design2 (45.6 cm2 of the 68.2 cm2 of the body2 box)
R_ext3 = 1 / (H_EXT * A_h * expo)
R_pl3 = 8.0
R_v3 = 1 / (1 / R_ext3 + 1 / R_pl3)
P_mt = losses(*cases["max thrust held (41.5 A peak, 25.9 V)"])
T_v3_mt = one_node(P_mt, 183.8, R_v3, C_v3, d_air_d2)
say(f"   v3 box: outer surface {A_h*1e4:.1f} cm2, exposed fraction {expo:.2f} as design2 implies, i.e. {A_h*expo*1e4:.1f} cm2 (design2 45.6), thermal mass {C_v3:.0f} J/K (design2 42), box to air {R_ext3:.1f} K/W in parallel with the plate path {R_pl3} K/W [assumed, as design2]: R {R_v3:.2f} K/W; max thrust held 184 s: {T_v3_mt:.1f} C")
# two-node with the deck and mast as the sink of the plate path
C_deck = (math.pi * 68.0 ** 2 * 2.0 * 2.7e-3 + math.pi * (15.0 ** 2 - 12.0 ** 2) * 153.0 * 2.7e-3 * 0.5) * 0.9
R_pad = 0.5e-3 / (1.5 * 40e-3 * 40e-3) + math.log(68.0 / 30.5) / (2 * math.pi * 167.0 * 0.002)
def two_node(P, T, C1, R_air, Rp, C2, R2a, d_air_):
    T1 = T2 = 0.0; dt = 0.05
    for _ in range(int(T / dt)):
        q12 = (T1 - T2) / Rp
        T1 += dt * (P - T1 / R_air - q12) / C1; T2 += dt * (q12 - T2 / R2a) / C2
    return T_AMB + d_air_ + T1
R_deck_air = 1 / (8.0 * 2 * math.pi * 68.0 ** 2 * 1e-6)
T_two = two_node(P_mt, 183.8, C_v3, R_ext3, R_pad, C_deck, R_deck_air, d_air_d2)
say(f"   two-node check: the plate path goes into the deck and mast as a thermal mass: C_deck {C_deck:.0f} J/K [calc], pad 0.5 mm at 1.5 W/mK over 40 x 40 mm plus the spreading in the 2 mm deck: {R_pad:.2f} K/W, deck to air {R_deck_air:.1f} K/W: max thrust held 184 s: {T_two:.1f} C [assumed values, not measured]")
lim = dict(PLA=60.0, PETG=75.0)
Tmt2 = th['max thrust held (41.5 A peak, 25.9 V)']['T_design2_C']
say(f"   verdict: design2 box at max thrust held 184 s {Tmt2:.1f} C: fails the 60 C PLA-class limit by {Tmt2-60:.1f} K.  The v3 housing (bigger and heavier, plate as design2, same constants otherwise) gives {T_v3_mt:.1f} C one-node and {T_two:.1f} C two-node: {'inside' if T_v3_mt < 60 else 'NOT inside'} 60 C by {60-T_v3_mt:.1f} K in the one-node model.  The gain comes from the thermal mass ({C_v3:.0f} against {C_BOX:.0f} J/K: the flight is short) and the surface, not from a new path.  With PETG as the housing material (limit about {lim['PETG']:.0f} C [recall, not checked]) the margin is {lim['PETG']-T_v3_mt:.0f} K.  Both models are lumped and unmeasured: the margin of {60-T_v3_mt:.1f} K to 60 C is inside the model uncertainty (design2 sensitivity: 3 to 24 K/W changes the box by 13 K). In hover the box ends at {th['hover (sizing, 35.3 A peak)']['T_this_body_hover_len_C']:.1f} C (design2 box, this body, {T_h:.0f} s).")
say("   hover steady state if held for ever stays above 60 C for any housing here (design2: 80.5 C); the 3 minute flight does not get there.  A closed-ball heat run is still needed [design2 open item].")
RES["thermal_esc"] = dict(cases=th, v3_box_one_node_C=T_v3_mt, v3_box_two_node_C=T_two, R_v3=R_v3, C_v3=C_v3, A_housing_cm2=A_h * 1e4, limit_PETG_C=lim["PETG"], limit_PLA_C=lim["PLA"], d_air_K=d_air, T_hover_s=T_h)

# ------------------------------------------------------------------------------------------------------------ 16. boards: heights, caps, connectors
say("\n16. Boards: rotor board, BMS, sensor board, hold-up capacitor, connector stacks")
hb = ROTOR_BOARD_H; slot = 8.0
say(f"   rotor board: needs {hb} mm of height [repo power2 s7], slot between the tie plate and the flange {slot} mm [CAD v1]: free {slot-hb:.1f} mm, centred 1.2 mm each side; drawn 5.6 mm (v2 drew 6.0 [repo body2])")
say(f"   BMS {BMS_BOX['L']} x {BMS_BOX['W']} x {BMS_BOX['H']} mm on the pack top, z 75.5 to 83.5; avionics stack starts at z {AVIONICS_STACK_Z0}: 2.0 mm over it [CAD]")
sbz = PN["sensor_board"].solid.bounding_box(); say(f"   sensor board O{SENSOR_BOARD['dia']:g} x {SENSOR_BOARD['h']:g}: z {sbz[2]:.1f} to {sbz[5]:.1f}, in a PETG sleeve O23.8 pressed in the mast bore end (bore 24); the carrier A brush tube (O30, bore from z -143) and the pole tube end at -146: the v2 lock nose zone is now the sensor board [CAD]")
vcap = math.pi * (HOLDUP_CAP["dia"] / 2) ** 2 * HOLDUP_CAP["h"] * HOLDUP_CAP["n"]
say(f"   hold-up: {HOLDUP_CAP['C_uF']:.0f} uF = {HOLDUP_CAP['n']} x 100 uF 50 V radial {HOLDUP_CAP['dia']:g} x {HOLDUP_CAP['h']:g} mm: {vcap/1e3:.2f} cm3 of cans, drawn as an 8 x 18 x 12 box beside each housing on the plate (3 mm gap, {8*18*12/1e3:.2f} cm3). Needed 84 uF [repo power2 s8], so 200 uF is a factor of {HOLDUP_CAP['C_uF']/84:.1f}; ripple and ESR not checked")
cst = dict(pcb=CONN["pcb_h"], bb=CONN["bb_stack"]); stack = 2 * cst["pcb"] + cst["bb"]
say(f"   board-to-board stack: {cst['pcb']} mm board + {cst['bb']} mm connector + {cst['pcb']} mm board = {stack:.1f} mm [assumed connector]; the rotor board slot allows {slot:.0f} mm: a mezzanine pair would need {stack + 2.4:.1f} mm with the 2.4 mm component height: does NOT fit, so the rotor board has no mezzanine: ring pads and wires only")
RES["boards"] = dict(rotor_board_free_mm=slot - hb, holdup_cap_cm3=vcap / 1e3, stack_mm=stack)

# ------------------------------------------------------------------------------------------------------------ 17. CFRP straps and the lock path, rev 6
say("\n17. B body-hinge lock path in rev 6: bolt O5, doubler, CFRP straps (drawn), wall")
d5 = 5.0; sig5 = F_max * (38.5 - 36.0) / (math.pi * d5 ** 3 / 32)
say(f"   L0 / L0n bolt O5 with a steel insert, bush nose from y 38.5: bending {sig5:.0f} MPa at {F_max:.0f} N, lever 2.5 mm [calc; rev6 states 279 MPa]; Ø4 would have been {F_max*2.3/(math.pi*4**3/32):.0f} MPa")
for nm in ("arm1_strap_L0", "arm1_strap_L1", "arm1_strap_yoke", "arm1_doubler_p", "arm1_doubler_n"):
    p_ = PN[nm]; m_, c_, I_, V_ = p_.props(); say(f"   {nm}: {m_:.2f} g, {V_/1e3:.2f} cm3, {p_.mat}")
Vst = PN["arm1_strap_L0"].props()[3]; Ast = 6.0 * 3.0; Lst = Vst / Ast
say(f"   strap 6 x 3 mm, run length {Lst:.0f} mm from the volume [CAD]: tension {0.9*F_max:.0f} N / {Ast:.0f} mm2 = {0.9*F_max/Ast:.0f} MPa against UD CFRP 600 MPa allowable [recall]: factor {600/(0.9*F_max/Ast):.1f}")
lap = 25.0; say(f"   lap of the strap on the doubler {lap:.0f} x 6 mm = {lap*6:.0f} mm2 [assumed]: shear {0.9*F_max/(lap*6):.1f} MPa against structural epoxy on abraded Al about 15 MPa [recall]: factor {15/(0.9*F_max/(lap*6)):.1f}; the doubler to the PETG wall bond is {PN['arm1_doubler_p'].props()[3]/2.3:.0f} mm2 of footprint: {F_max/(PN['arm1_doubler_p'].props()[3]/2.3):.1f} MPa against PETG lap shear 2 to 4 MPa: factor 0.7 to 1.4: the two M2 screws per doubler carry the rest, and the strap relieves the wall")
say("   wall thickness and print orientation: shell 1.2 mm PETG printed with the pole up (layers parallel to the equator), 3 perimeters of 0.4 mm; ESC housing 1.5 mm wall (4 perimeters), lid up, no supports inside; seam rings 3.5 x 3 mm printed with the shell; snap cover 1.2 mm flat on the bed; lock housings, doublers, bushes, plate, brackets are machined 6061 or steel (not printed); straps are cut from pultruded strip [assumed]")
say(f"   CAD check (body_checks.py): housings and doublers pass the interference tests against the arm bolts (retracted and extended) and the shell; the A L2 housing and cam sleeve and the L1 housing and sleeve are trimmed by {sum(BD.TRIM_REPORT.values()):.0f} mm3 in total where they meet the seam rings or the fixed shell wall: {({k: round(v,1) for k, v in BD.TRIM_REPORT.items()})}")
RES["strap"] = dict(strap_MPa=0.9 * F_max / Ast, strap_run_mm=Lst, lap_MPa=0.9 * F_max / (lap * 6), bolt5_sigma_MPa=sig5, trim_mm3=dict(BD.TRIM_REPORT))

# ------------------------------------------------------------------------------------------------------------ 18. pose sensing summary
say("\n18. Pose sensing (pose_sense.py -> pose_sense.json)")
PS = json.load(open(os.path.join(HERE, "pose_sense.json")))
PT_A_LEG = json.load(open(os.path.join(REV6, "pose_table.json")))["arms"]["0"]["poses"]["leg_end"]["lock_window_crank_counts"]
say(f"   input: rev6/pose_table.json (rev 6.1) EXISTS and is used (the task text said it did not); the cosim D2 stops (A leg -130.6, B leg -149.8..-152.2 from the rev 5 plant) are superseded by the table: A leg loaded -134.2, B leg loaded -155.1 deg")
say(f"   method: the angle part of each pose bit comes from the servo position feedback on the existing servo bus (windows in deg and crank counts from the table: A stow/prop +-1 deg, leg +-1.5 deg = {PT_A_LEG} crank counts); new sensors: one Hall bolt-in switch per bolt: A arm {PS['hall_count']['A_arm']}, B arm {PS['hall_count']['B_arm']}, {PS['hall_count']['total']} in all; rotor MCU pins used: rotor A 2 of the 6 LOCK pins, rotor B 6 of 6; conductors: {PS['new_conductors']['per_A_arm']} per A arm, {PS['new_conductors']['per_B_arm']} per B arm, none across a hinge, none across a slip ring; mass {PS['mass_g']['total']} g [assumed], not in the CAD mass")
say("   why not a Hall at each hinge: a +-1 deg window is 0.14 mm at 8 mm from the axis, below the Hall operate-point spread (about +-0.5 mm [assumed]); the B knuckle sensors would sit on a segment that swings on the body hinge (4 conductors across it)")
RES["pose"] = dict(halls=PS["hall_count"], ring_conductors=0, conductors=PS["new_conductors"])

open(os.path.join(OUT, "calcs_out.txt"), "w").write("\n".join(L) + "\n")
json.dump(RES, open(os.path.join(OUT, "calcs.json"), "w"), indent=1, default=float)
