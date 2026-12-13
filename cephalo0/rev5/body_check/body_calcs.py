"""Cephalo-0 body: hand calculations that are not geometry or simulation.   python3 body_calcs.py  -> out/calcs.json, out/calcs_out.txt
  1. park chain: tolerance budget of the lock against the 1.5 mm slot clearance (0.573 deg)
  2. rotor bearings: loads (thrust, blade-pull asymmetry, gyroscopic moment) and L10
  3. slip rings: channel plan and currents from the arm engineer's actuators.json
  4. wiring: mast bore fill
  5. motor thermal: duty against the winding limit
  6. rotor sensing: resolution, capture range of the lock funnel
Every number carries a tag: [CAD] solid or CAD number, [calc], [repo], [assumed], [recall], [web] search-result text only, [sim].
"""
import os, sys, math, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import body_design as BD

OUT = os.path.join(HERE, "out")
L, RES = [], {}
def say(s=""):
    L.append(s); print(s)

# ------------------------------------------------------------------------------------------------------------ 1. park chain
say("1. Park chain: lock tolerance against the slot clearance angle")
tol = SLOT_TOL_DEG
say(f"   slot clearance 1.5 mm at R = 150 mm is {tol:.3f} deg one way [calc from the CAD gap]")
def chain(name, play_mm, r_play, pos_notch_mm, r_notch, pos_pin_mm, r_pin):
    d = lambda mm, r: math.degrees(mm / r)
    a, b, c = d(play_mm, r_play), d(pos_notch_mm, r_notch), d(pos_pin_mm, r_pin)
    return dict(name=name, play_deg=a, notch_pos_deg=b, pin_pos_deg=c, worst=a + b + c, rss=math.sqrt(a * a + b * b + c * c))
# A: notch 4.2 mm wide, pin 4.0 mm, straight engagement r 16.5..22, first contact at the pin tip r = 22
# B: hole 4.2 mm, pin 4.0 mm, hole wall r 24..34, first contact at the outer end r = 34
tolerances = {
    "unmatched (notch cut +-0.15 mm, pin nose +-0.10 mm [assumed machining])": dict(A=chain("A", 0.10, 22.0, 0.15, 22.0, 0.10, 22.0), B=chain("B", 0.10, 34.0, 0.15, 34.0, 0.10, 34.0)),
    "match-drilled (notch and pin nose set at assembly against the slot, +-0.05 mm [assumed])": dict(A=chain("A", 0.10, 22.0, 0.05, 22.0, 0.05, 22.0), B=chain("B", 0.10, 34.0, 0.05, 34.0, 0.05, 34.0)),
}
RES["park_chain"] = {}
for k, v in tolerances.items():
    say(f"   {k}")
    for ab in "AB":
        c = v[ab]
        say(f"     rotor {ab}: play {c['play_deg']:.3f} + notch position {c['notch_pos_deg']:.3f} + pin position {c['pin_pos_deg']:.3f} deg: worst-case sum {c['worst']:.3f} deg, root-sum-square {c['rss']:.3f} deg, against {tol:.3f} deg: "
            f"{'inside' if c['worst'] < tol else ('inside by RSS only' if c['rss'] < tol else 'OUTSIDE')}")
    RES["park_chain"][k] = {ab: {kk: float(vv) if not isinstance(vv, str) else vv for kk, vv in v[ab].items()} for ab in "AB"}
say("   not in the chain: flexure of the shell between the hub and the slot under the lock reaction, and the arm's own mounting error in the shell. Both are unproven.")

# funnel capture ranges
capA = math.degrees((3.6 - 2.0) / 14.6); capB = math.degrees((3.7 - 2.0) / 34.0)
say(f"   funnel capture: A notch mouth 7.2 mm wide at r 14.6 against the 4.0 mm pin: +-{capA:.1f} deg; B countersink 7.4 mm at r 34 against the 4.0 mm pin: +-{capB:.1f} deg [CAD]")
RES["capture_deg"] = dict(A=capA, B=capB)
cnt = 2 ** 14
say(f"   encoder: 14 bit over one turn is {360/cnt:.4f} deg per count, {math.radians(360/cnt)*150:.3f} mm at R = 150; over one pole pair of a 28-pole ring it is {360/14/cnt:.5f} deg per count (the absolute angle then rests on the index pellet) [calc; ring and chip class assumed]")
RES["encoder_deg_per_count"] = 360 / cnt

# ------------------------------------------------------------------------------------------------------------ 2. bearings
say("\n2. Rotor bearings: 2 x 61806-2RS class per rotor, stacked, 7 mm wide each [recall: C = 4.4 kN, C0 = 3.0 kN]")
loop = json.load(open(os.path.join(OUT, "body_mass_loop.json")))
b = STACK["brg"]; span = b["B"]                    # centre to centre of two stacked bearings
C_dyn = b["C_N"]
T_A = loop["envelope"][2]["TA"]; T_B = loop["envelope"][2]["TB"]
rows = []
for ab, I, om, T, pull in (("A", loop["I_A"], loop["omA"], T_A, PULL_A), ("B", loop["I_B"], loop["omB"], T_B, PULL_B)):
    H = I * om
    row = dict(rotor=ab, Iz=I, omega=om, H_Nms=H, thrust_N=T, rpm=om * 30 / math.pi)
    # pitch/roll rate of the vehicle drives a gyroscopic moment H * rate on the rotor, carried as a couple by the two bearings
    for rate in (0.3, 1.0, 2.0):
        F = H * rate / (span * 1e-3) / 1.0                     # N per bearing from the couple
        P = math.sqrt(F * F + (T / 2) ** 2)
        n = om * 60 / (2 * math.pi)                            # rev/min
        L10_h = (C_dyn / P) ** 3 * 1e6 / (n * 60)
        row[f"F_rate{rate}"] = F; row[f"L10_h_rate{rate}"] = L10_h
    # blade-pull asymmetry 5 % between the two blades: net radial load that rotates with the rotor
    dF = 0.05 * pull
    row["asym_N"] = dF; row["L10_h_asym"] = (C_dyn / math.hypot(dF / 2, T / 2)) ** 3 * 1e6 / (om * 60 / (2 * math.pi) * 60)
    # span for 1000 h at 1 rad/s
    n = om * 60 / (2 * math.pi)
    Pmin = C_dyn / ((1000 * n * 60 / 1e6) ** (1 / 3)); row["span_for_1000h_at_1rads_mm"] = H * 1.0 / math.sqrt(max(Pmin ** 2 - (T / 2) ** 2, 1e-9)) * 1e3
    rows.append(row)
    say(f"   rotor {ab}: angular momentum H = I w = {H:.2f} N m s ({row['rpm']:.0f} rpm), thrust {T:.1f} N [sim/calc mass loop], span {span:.0f} mm [CAD]")
    for rate in (0.3, 1.0, 2.0):
        say(f"     vehicle pitch rate {rate} rad/s: gyro couple {H*rate:.1f} N m, {row[f'F_rate{rate}']:.0f} N on each bearing, L10 {row[f'L10_h_rate{rate}']:.0f} h")
    say(f"     5 % blade-pull asymmetry ({dF:.0f} N rotating radial load): L10 {row['L10_h_asym']:.2e} h;  span needed for L10 = 1000 h at 1 rad/s: {row['span_for_1000h_at_1rads_mm']:.0f} mm")
RES["bearings"] = rows
say(f"   life is not the problem at 3 min per flight: 1 rad/s pitch rate gives L10 of about 700 h. The couple load at 2 rad/s ({rows[0]['F_rate2.0']:.0f} N) is {rows[0]['F_rate2.0']/3050*100:.0f} % of the static rating C0 = 3.0 kN [recall], so brinelling in a hard landing or a gyro shock is the risk.")
say(f"   the stacked pair tilts {math.degrees(2*0.010/span):.2f} deg under a couple with 10 um radial play [calc, play assumed]: a clearance-free (preloaded) pair or a wider span is the fix; both rotors need it.")

# ------------------------------------------------------------------------------------------------------------ 3. slip rings
say("\n3. Slip rings: what crosses, and the current")
say("   In this body the motor stators are fixed on the mast and the ESCs are fixed on the deck. No motor phase current crosses a ring. The rings carry arm-servo power and the servo bus only.")
ap = os.path.join(os.path.dirname(HERE), "arms", "actuators.json")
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
    say("   arms/actuators.json not found")
n_ring = 8
say(f"   drum: {n_ring} rings per rotor [CAD drum_sleeve], ring radius {STACK['drum']['ring_r']} mm, surface speed {loop['omA']*STACK['drum']['ring_r']*1e-3:.1f} m/s (A) and {loop['omB']*STACK['drum']['ring_r']*1e-3:.1f} m/s (B) at hover [calc]")
say("   channel plan per rotor (8 rings): V+ x3, GND x3, servo bus data x2 (one per arm bus). The 29.6 V pack voltage goes through the rings, a buck on the rotor board makes the 12 V and 6 V rails [assumed concept].")
say("   with 2 A per ring [web: SenRing 12-circuit capsule class, 2 A per circuit; the drum here is custom and its rating is not known], 3 rings carry 6 A: enough for one stalled servo at a time and for the idle load, not for all six stalled (6.7 A). Firmware must serialise the servo moves on each rotor.")
say("   speed rating: commodity capsule rings are rated near a few hundred rpm [recall]. These run at 1650 to 1900 rpm. Unproven; bench test first.")
RES["slipring_plan"] = dict(rings=n_ring, plan="V+ x3, GND x3, data x2", per_ring_A=2.0, surface_speed_m_s=dict(A=loop["omA"] * 0.024, B=loop["omB"] * 0.024))

# ------------------------------------------------------------------------------------------------------------ 4. wiring bore fill
say("\n4. Wiring: the mast bore (OD 30, ID 24, 6061)")
wires = [("motor phase leads (2 motors x 3), 12 AWG silicone, 3.3 mm OD [recall]", 6, 3.3), ("slip ring brush leads (2 drums x 8), 22 AWG, 1.3 mm OD [recall]", 16, 1.3),
         ("encoder boards (2 x 6 wires), 28 AWG, 0.8 mm OD [recall]", 12, 0.8), ("flow and range sensor (6 wires), 28 AWG", 6, 0.8), ("lock A solenoid (2 wires), 26 AWG, 1.0 mm", 2, 1.0),
         ("lock B servo (3 wires), 28 AWG", 3, 0.8), ("rotor board A and B bus taps (4 wires), 26 AWG", 4, 1.0)]
area = sum(n * math.pi / 4 * d * d for _, n, d in wires)
bore = math.pi / 4 * (2 * STACK["mast_ri"]) ** 2
fill = area * 1.6 / bore
for nm, n, d in wires: say(f"   {n:2d} x {nm}")
say(f"   conductor area {area:.0f} mm2, with a 1.6 packing factor {area*1.6:.0f} mm2 in a {bore:.0f} mm2 bore: {fill*100:.0f} % fill (limit 40 %) [calc]")
say("   path: ESCs under the deck (z -12..0) -> through the deck hole at the mast top (z +9) -> down the bore -> out of 6 mm wall slots at each stator sleeve (z about -110 and -55) to the stator phase pads. Brush carrier B (z -7) and A (z -137) tap into the bore through wall slots. The slots are not drawn (about 1 g).")
RES["wiring"] = dict(area_mm2=area, bore_mm2=bore, fill_frac=fill)

# ------------------------------------------------------------------------------------------------------------ 5. motor thermal
say("\n5. Motor thermal (RO80 class, constants [assumed], see body_params MOTOR)")
th = loop["thermal"]; T_hover = loop["hover_min"] * 60
C_th = MOTOR["therm_cap_J_per_K"]; Rth = MOTOR["Rth_K_per_W"]; Pcu = th["P_cu_each_W"]
tau = C_th * Rth
dT_179 = Pcu * Rth * (1 - math.exp(-T_hover / tau))
say(f"   copper loss {Pcu:.0f} W per motor at hover, thermal capacity {C_th:.0f} J/K and Rth {Rth} K/W give tau {tau:.0f} s [assumed constants]")
say(f"   winding rise at the end of the {loop['hover_min']:.2f} min hover on the usable pack: {dT_179:.0f} K. Time to +95 K: {th['time_to_120C_s']:.0f} s. Steady rise {th['dT_steady_K']:.0f} K: the motor cannot hover indefinitely.")
say(f"   hover torque {th['Q_hover']:.2f} N m is {th['ratio']:.1f} x the listed rated torque {MOTOR['rated_torque']} N m [web]; the peak {MOTOR['peak_torque']} N m is {MOTOR['peak_torque']/th['Q_hover']:.1f} x the hover torque, so 30 % climb margin is available for seconds only.")
RES["thermal"] = dict(dT_end_hover_K=dT_179, tau_s=tau)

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

open(os.path.join(OUT, "calcs_out.txt"), "w").write("\n".join(L) + "\n")
json.dump(RES, open(os.path.join(OUT, "calcs.json"), "w"), indent=1, default=float)
