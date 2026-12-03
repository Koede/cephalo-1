"""Digit-prop concept generator and scorer: 16 ways to give the claw-prop a mid-span knuckle.

Every concept is checked on the same blade (clawblade.py) at the proof speed (1.15 x the rpm for 12.6 N).
Hard rejects: anything powered on the rotor (needs a slip ring at ~24k rpm), a knuckle load element with a safety
factor < 1.5, or a knuckle that needs > 2.2 x the local blade thickness.  The rest are scored.
Writes concepts.json and concepts.md.
"""
import json
import numpy as np
import clawblade as B

RPM = B.RPM_MAX * B.OVERSPEED
RK = 0.042                         # knuckle (proximal end of the fold zone), ~ halfway from the root pin to the tip
T_AV = B.thick(RK + 0.008) * 1e3   # local blade thickness at the knuckle, mm
L0 = B.segment_loads(RK, rpm=RPM)
PRE = 2.0                          # precone at each seated joint, deg


def lock_ratio(precone_deg, L):
    """Centrifugal seating moment / aerodynamic opening moment (rpm-independent: both scale with rpm^2)."""
    return L["Fcf"] * (L["rc"] - RK) * np.sin(np.radians(precone_deg)) / L["Ma"]


tm = B.tape_moments()
tape_area = B.TAPE_WAIST * B.TAPE_T
C = []


def add(key, name, idea, **k):
    d = dict(key=key, name=name, idea=idea, rot_mass_g=0.0, powered_rotor=False, sf=None, t_need=T_AV, lock=0.0,
             grasp="pinch", independent=False, parts=0, aero_loss=0.0, slop_mm=0.0, buildable="", notes="")
    d.update(k)
    C.append(d)


# ---- the concepts ----------------------------------------------------------------------------------------------
add("C0", "Root-fold only (current)", "Rigid blade, root flap pin, tendon folds whole blade 0-60 deg.",
    sf=99, lock=0.0, grasp="pinch", parts=0, aero_loss=0.0, slop_mm=0.1,
    notes="no knuckle; fingers are straight lines, so a ball is held by friction only")
m_srv = 2.0e-3
Ls = B.segment_loads(RK, extra_mass=m_srv, extra_r=RK + 0.006, rpm=RPM)
add("C1", "Micro servo inside each blade", "A 2 g sub-micro servo at mid-span bends the outer half (the literal ask).",
    rot_mass_g=6.0, powered_rotor=True, sf=0.1, t_need=8.0, lock=99, grasp="wrap", independent=True, parts=3,
    aero_loss=25, slop_mm=0.5,
    notes=f"servo case pulled outward with {m_srv * B.omega(RPM) ** 2 * (RK + 0.006):.0f} N; 3 servos need a slip ring rated "
          f"~{RPM:.0f} rpm (hobby slip rings: ~300 rpm); servo is 8 mm thick in a 2 mm blade; 3-servo balance")
add("C2", "Nitinol (SMA) wire in each blade", "Flexinol wire on the front face curls the outer half when heated.",
    rot_mass_g=0.1, powered_rotor=True, sf=3, t_need=T_AV, lock=0.0, grasp="wrap", parts=2, aero_loss=2, slop_mm=0.3,
    notes="needs ~0.5-1 A per wire through the rotor (slip ring), 1-2 s cool-down to open, ~4 % stroke")
lug_t = 1.5 + 2 * 1.4    # Ø1.5 pin + walls
add("C3", "Steel pin knuckle in printed lugs", "M1.5 dowel through printed lugs, tendon curls it, CF straightens it.",
    sf=round(60e6 * 1.5e-3 * 10e-3 / L0["Fcf"], 2), t_need=lug_t, lock=0.0, grasp="adaptive wrap", parts=3,
    aero_loss=6, slop_mm=0.4,
    notes=f"pin hole needs {lug_t:.1f} mm of blade vs {T_AV:.1f}; cones {L0['cone_deg']:.1f} deg and flaps 1/rev in "
          "edgewise flight because nothing seats it")
add("C4", "Metal-strap pin knuckle + precone", "Brass strap clevis, steel pin, 2 deg precone seats it on a back stop.",
    sf=round(250e6 * 2 * 0.4e-3 * 6e-3 / L0["Fcf"], 2), t_need=lug_t + 0.2, lock=lock_ratio(PRE, L0),
    grasp="adaptive wrap", parts=5, aero_loss=6, slop_mm=0.15, rot_mass_g=0.9,
    notes="works, but the knuckle is 2x the blade thickness and needs cut/drilled brass strap per knuckle")
add("C5", "Centrifugal-latch knuckle", "Pin knuckle with a sliding flyweight bolt that locks it straight above ~3k rpm.",
    sf=1.4, t_need=lug_t + 1.0, lock=99, grasp="adaptive wrap", parts=6, aero_loss=8, slop_mm=0.2, rot_mass_g=0.6,
    notes="adds a moving part per knuckle that must release every time the rotor stops; a stuck latch = no grip")
add("C6", "Lead-lag ('iris') knuckle", "Hinge axis along the pod axis: outer halves swing in the rotor plane.",
    sf=1.6, t_need=4.0, lock=0.0, grasp="planar scoop", parts=3, aero_loss=5, slop_mm=0.6,
    notes="drag lags the outer half ~5-10 deg; lag hinges need dampers (ground-resonance risk); fingers close in a plane, "
          "so nothing wraps under an object")
add("C7", "Feathering knuckle", "Outer half rotates about the span axis into a flat grip paddle.",
    sf=1.8, t_need=5.0, lock=0.2, grasp="pinch (paddles)", parts=4, aero_loss=7, slop_mm=0.5,
    notes="the propeller (tennis-racket) moment drives the outer half to flat pitch: needs a stiff pitch lock")
add("C8", "TPU fin-ray outer half", "Soft fin-ray fingertip that wraps passively.",
    sf=0.05, t_need=T_AV, lock=0.0, grasp="soft wrap", parts=1, aero_loss=30, slop_mm=5,
    notes=f"TPU (E ~ 26 MPa) would stretch tens of percent under {L0['Fcf']:.0f} N")
flat_stress = B.E_ST * 0.10e-3 / (2 * 0.006)
add("C9", "Flat feeler-gauge flexure", "0.1 mm spring-steel strip joins the halves and is the hinge.",
    sf=round(B.UTS_TAPE / (L0["Fcf"] / (9e-3 * 0.1e-3)), 2), t_need=T_AV, lock=0.0, grasp="adaptive wrap", parts=2,
    aero_loss=3, slop_mm=0.3,
    notes=f"no flap stiffness when straight (flutters at spin-up); a 6 mm bend radius is {flat_stress / 1e6:.0f} MPa in the strip")
add("C10", "Tape-spring knuckle (CF only)", "Strip of tape-measure steel: stiff when straight, folds with a constant moment.",
    sf=round(B.UTS_TAPE / (L0["Fcf"] / tape_area), 2), t_need=T_AV, lock=tm["M_eq_peak"] / L0["Ma"],
    grasp="adaptive wrap", parts=2, aero_loss=4, slop_mm=0.05,
    notes=f"thrust moment {L0['Ma'] * 1e3:.0f} N mm vs equal-sense snap {tm['M_eq_peak'] * 1e3:.0f} N mm: thrust buckles it in flight; "
          "the bare fold zone is torsionally soft (pitch flutter risk)")
add("C11", "Snap-Digit: precone-locked tape knuckle", "Tape-spring knuckle on the front face + a printed back 'tongue' stop "
    "+ 2 deg precone: centrifugal force seats the outer half on the tongue at every rpm; the tendon snaps it into a curl "
    "only when the rotor is stopped.",
    sf=round(B.UTS_TAPE / (L0["Fcf"] / tape_area), 2), t_need=2.3, lock=lock_ratio(PRE, L0), grasp="adaptive wrap",
    parts=3, aero_loss=3, slop_mm=0.03, rot_mass_g=0.25,
    notes="steel carries the centrifugal load, the tongue keys pitch and flap, the tape re-straightens itself with no spring")
add("C11b", "Snap-Digit + independent knuckle servo", "C11 with a second micro servo on a concentric inner slider "
    "driving only the knuckle tendons.",
    sf=round(B.UTS_TAPE / (L0["Fcf"] / tape_area), 2), t_need=2.3, lock=lock_ratio(PRE, L0), grasp="wrap + pinch",
    independent=True, parts=6, aero_loss=3, slop_mm=0.03, rot_mass_g=0.3,
    notes="+1 servo, +1 bearing, nested sliders; lets the tips pinch without curling")
add("C12", "Rolling-contact (CORE) knuckle", "Two printed rolling cylinders tied by crossed Dyneema straps.",
    sf=round(2 * 400 / L0["Fcf"], 2), t_need=6.0, lock=0.3, grasp="adaptive wrap", parts=4, aero_loss=9, slop_mm=0.1,
    notes="rolling radius needs ~6 mm of thickness; Dyneema creeps under a steady 300+ N")
add("C13", "Magnetic-detent pin knuckle", "Pin knuckle held straight by a pair of 2 mm N52 magnets.",
    sf=1.4, t_need=lug_t + 0.5, lock=0.1, grasp="adaptive wrap", parts=5, aero_loss=7, slop_mm=0.3, rot_mass_g=0.4,
    notes="magnet force (~1 N) is tiny next to the thrust moment; adds mass at mid-span")
add("C14", "Pusher flip ('fold against lift')", "Reverse the pod to a pusher so thrust presses every joint onto its "
    "stop, and fold the fingers into the wake side.",
    sf=round(B.UTS_TAPE / (L0["Fcf"] / tape_area), 2), t_need=2.3, lock=99, grasp="adaptive wrap", parts=3, aero_loss=2,
    slop_mm=0.03, buildable="robot-level",
    notes="best aero (arm moves to the inflow) and locks without precone, but flips every pose, take-off and the mission sim")
add("C15", "Knuckle-in-hub (4-bar)", "A push rod inside each blade drives the outer half from the hub.",
    sf=1.2, t_need=4.5, lock=99, grasp="coupled curl", parts=6, aero_loss=8, slop_mm=0.4,
    notes="the rod and its pivots must carry the full outboard CF; no room in a 2 mm blade")

# ---- scoring ----------------------------------------------------------------------------------------------------
GRASP = {"pinch": 1, "pinch (paddles)": 1, "planar scoop": 1.5, "soft wrap": 2.5, "wrap": 2.5, "coupled curl": 2.5,
         "adaptive wrap": 3.5, "wrap + pinch": 4}
for d in C:
    rej = []
    if d["powered_rotor"]:
        rej.append("powered on the rotor")
    if d["sf"] is not None and d["sf"] < 1.5:
        rej.append(f"knuckle SF {d['sf']:.2f}")
    if d["t_need"] > 2.2 * T_AV:
        rej.append(f"needs {d['t_need']:.1f} mm vs {T_AV:.1f}")
    d["reject"] = "; ".join(rej)
    lock = min(d["lock"], 3.0)
    s = (2.0 * GRASP[d["grasp"]]                      # what it can hold
         + 2.0 * (lock / 3.0) * 3                     # flight: seated joint, no 1/rev flapping
         - 0.25 * d["aero_loss"]                      # thrust loss (est. %)
         - 0.35 * d["parts"]                          # build effort
         - 4.0 * d["slop_mm"]                         # balance repeatability
         - 3.0 * d["rot_mass_g"] / 3)                 # extra rotating mass
    if d["buildable"] == "robot-level":
        s -= 3.0                                      # needs the whole robot re-posed and re-simulated
    d["score"] = round(s, 2) if not d["reject"] else None

ok = sorted([d for d in C if d["score"] is not None], key=lambda d: -d["score"])
with open("concepts.json", "w") as f:
    json.dump(dict(rpm_proof=RPM, rk=RK, t_av=T_AV, loads=L0, concepts=C), f, indent=1, default=float)

rows = ["| # | Concept | Knuckle load SF | Thickness need / have (mm) | Flight lock | Grasp | Verdict / score |",
        "|---|---|---|---|---|---|---|"]
for d in C:
    v = f"rejected: {d['reject']}" if d["reject"] else f"**{d['score']:.1f}**"
    rows.append(f"| {d['key']} | {d['name']} | {d['sf'] if d['sf'] is not None else '-'} | {d['t_need']:.1f} / {T_AV:.1f} | "
                f"{min(d['lock'], 9):.2f} | {d['grasp']} | {v} |")
open("concepts.md", "w").write("\n".join(rows) + "\n")
print(f"proof rpm {RPM:.0f}; knuckle r {RK * 1e3:.0f} mm: Fcf {L0['Fcf']:.0f} N, thrust moment {L0['Ma'] * 1e3:.0f} N mm, "
      f"blade {T_AV:.1f} mm thick")
print("\n".join(rows))
print("ranking:", [(d["key"], d["score"]) for d in ok])
for d in C:
    print(d["key"], "-", d["notes"])
