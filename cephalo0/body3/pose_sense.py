"""Cephalo-0 body3: pose sensing per arm (stowed / propeller / leg, bolt locked).   python3 pose_sense.py  ->  pose_sense.json
Why this exists.  The cosim (cosim D3) found that the firmware reads six lock-sense bits per rotor board (three per arm: stow, prop, legs; masks 0x09 / 0x12 / 0x24 in firmware) and that nothing defines them in hardware: the
plant has bolt position sensors only, and `cosim/cs/world.py lock_bits` composed the three bits from bolt-in and the joint angle as a harness assumption.  This file chooses the sensing and puts it in the CAD.
Input.  rev6/pose_table.json (rev 6.1, written 2026-12-06 12:30 by the arm engineer, READ ONLY here) EXISTS now.  It gives, per arm and pose, the CAD stop, the loaded angle, the lock window in degrees and the servo goal and lock window in
crank counts.  It supersedes the cosim D2 stops (A leg -130.6, B leg -149.8..-152.2: those came from the rev 5 plant); the rev 6.1 plant ends at A -134.2 and B -155.1 deg.
Decision.  The pose is read from the arm servos' own position feedback over the servo bus (STS3215 / SCS0009 report position on the bus; the rotor board already polls the bus), and the only new sensors are the BOLT-IN switches:
one Hall switch per lock bolt.  The three pose bits per arm are computed in the rotor MCU firmware and sent in the existing status frame (masks unchanged).  No Hall switch on any hinge.
Why not Hall switches on the joints: the pose table windows are +-1 deg (stowed, propeller) and +-1.5 deg (leg): at a sensor radius of 8 mm 1 deg is 0.14 mm, below the operate-point spread of a Hall switch against a magnet (about +-0.5 mm
[assumed]); a hinge Hall would also put wires across the hinges (the B knuckle sensors sit on a segment that swings on the body hinge).
Rotor MCU: STM32G071KB, 30 of 30 pins used (design2 pinmap_v2.json [repo]); the six pins PA11 PA12 PB7 PB0 PA15 PB1 (named LOCK1..LOCK6 there) become the six bolt-in inputs: rotor A uses 2 of them, rotor B all 6.
"""
import os, sys, json, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import body_design as BD

HERE_ = os.path.dirname(os.path.abspath(__file__))
PT_PATH = os.path.join(REV6, "pose_table.json")
PT = json.load(open(PT_PATH))
parts, _ = BD.build()
P = {p.name: p for p in parts}
def bbc(name):
    b = P[name].solid.bounding_box(); return [round((b[0] + b[3]) / 2, 1), round((b[1] + b[4]) / 2, 1), round((b[2] + b[5]) / 2, 1)], [round(float(x), 1) for x in b]
def place(part, tag):
    c, b = bbc(part); return dict(on_part=part, centre_mm=c, bbox_mm=b, tag=tag)

SENSOR = dict(part="omnipolar open-drain Hall switch, 3 pin SOT-23 or 2 x 2 mm X2SON class (TI DRV5032 class [recall, not checked]), 1.65 to 5.5 V, 0.5 uA at 5 Hz",
              magnet="N45 disc 2 x 1 mm bonded in a pocket in the bolt tail, operate distance about 3 mm [assumed]; the bolt travels 8 to 9 mm [repo rev6 INTERFACE]",
              centrifugal_g_at_2077rpm=round((2077 * math.pi / 30) ** 2 * 0.134 / 9.81),
              note="480 to 640 g at the arm hardware radius: no glass reed switch (about 100 to 200 g shock rating [recall]); a Hall IC and a bonded magnet are insensitive to it")

def win(arm, pose, j):
    v = PT["arms"][str(arm)]["poses"][pose]["joints"][str(j)]; return v
arms = []
for k in range(4):
    g = "AB"[k % 2]; a = PT["arms"][str(k)]
    ps = a["poses"]
    if g == "A":
        bolts = [("L2", f"arm{k}_housing_L2", "[assumed] inside the L2 housing, top, over the bolt tail (rev 6 bolt, canted)")]
        pose = dict(
            stowed=dict(joint=2, loaded_deg=win(k, "stowed", 2)["loaded_deg"], window_deg=win(k, "stowed", 2)["lock_window_deg"], crank_counts=ps["stowed"]["servo_goal"]["crank_counts"], crank_window_counts="+-12 [calc: window 1 deg x 1.0806 crank deg per hinge deg / 0.0879 deg per count; the table gives no number for stowed]", winch_counts=0),
            propeller=dict(joint=2, cad_deg=win(k, "propeller", 2)["cad_stop_deg"], loaded_deg=win(k, "propeller", 2)["loaded_deg"], window_deg=win(k, "propeller", 2)["lock_window_deg"], crank_counts=ps["propeller"]["servo_goal"]["crank_counts"], crank_window_counts=ps["propeller"]["lock_window_crank_counts"], winch_counts=ps["propeller"]["servo_goal"]["winch_counts"]),
            leg=dict(joint=2, cad_deg=win(k, "leg_end", 2)["cad_stop_deg"], loaded_deg=win(k, "leg_end", 2)["loaded_deg"], window_deg=win(k, "leg_end", 2)["lock_window_deg"], crank_counts=ps["leg_end"]["servo_goal"]["crank_counts"], crank_window_counts=ps["leg_end"]["lock_window_crank_counts"], winch_counts=ps["leg_end"]["servo_goal"]["winch_counts"]))
        logic = dict(LOCK_STOW="L2_in AND |crank - 0| <= 12 counts", LOCK_PROP=f"L2_in AND |crank - ({pose['propeller']['crank_counts']})| <= {pose['propeller']['crank_window_counts']} counts", LOCK_LEGS=f"|crank - ({pose['leg']['crank_counts']})| <= {pose['leg']['crank_window_counts']} counts (no bolt: the leg pose is held by the crank toggle, not by a bolt)")
    else:
        bolts = [("L0", f"arm{k}_housing_L0", "[assumed] inside the L0 housing over the bolt tail (O5 bolt, steel insert)"), ("L0n", f"arm{k}_housing_L0n", "[assumed] same, the -y side"), ("L1", f"arm{k}_housing_L1", "[assumed] inside the L1 housing on the -y face (rev 6 mirror)")]
        pose = dict(
            stowed=dict(joints=[0, 1, 2], loaded_deg={str(j): win(k, "stowed", j)["loaded_deg"] for j in (0, 1, 2)}, window_deg=[-1.0, 1.0], crank_counts=0, winch_counts=0, crank_window_counts="+-12 [calc, as A; the B crank ratio is 5.5454 crank deg per hinge deg at the leg: +-1 deg of hinge is about +-63 counts there; use +-12 at home: the detent seat is +-0.3 deg]"),
            propeller=dict(joints=[0, 1, 2], loaded_deg={str(j): win(k, "propeller", j)["loaded_deg"] for j in (0, 1, 2)}, window_deg={str(j): win(k, "propeller", j)["lock_window_deg"] for j in (0, 1, 2)}, crank_counts=ps["propeller"]["servo_goal"]["crank_counts"], winch_counts=ps["propeller"]["servo_goal"]["winch_counts"], winch_window_counts="not in the table: +-1 deg of the swing hinge j1 is about +-1 deg x (cord lever) / (0.01534 mm per count): the arm engineer must give it (OPEN)"),
            leg=dict(joints=[0], cad_deg=win(k, "leg_end", 0)["cad_stop_deg"], loaded_deg=win(k, "leg_end", 0)["loaded_deg"], window_deg=win(k, "leg_end", 0)["lock_window_deg"], crank_counts=ps["leg_end"]["servo_goal"]["crank_counts"], crank_window_counts=ps["leg_end"]["lock_window_crank_counts"], winch_counts=ps["leg_end"]["servo_goal"]["winch_counts"]))
        logic = dict(LOCK_STOW="L0_in AND L0n_in AND L1_in AND |crank| <= 12 counts AND |winch| <= 12 counts",
                     LOCK_PROP=f"L0_in AND L0n_in AND L1_in AND |crank| <= 12 counts AND |winch - {pose['propeller']['winch_counts']}| <= window (OPEN, see winch_window_counts)",
                     LOCK_LEGS=f"|crank - ({pose['leg']['crank_counts']})| <= {pose['leg']['crank_window_counts']} counts (L0 and L0n are out in the leg pose)")
    arms.append(dict(arm=k, group=g, rotor=g, bolt_switches=[dict(id=b, **place(pn, tag), wires=dict(supply="3V3 shared per arm", ground="GND shared per arm", signal=1)) for b, pn, tag in bolts],
                     poses=pose, logic=logic, conductors_arm_to_rotor_board=2 + len(bolts), hinge_crossings=0,
                     servo_feedback=dict(read="position (2 bytes) of the crank servo and the winch servo of this arm on its servo bus (USART2 for rotor A bus A, USART3 for bus B), polled with the existing bus traffic", counts_per_turn=PT["counts_per_turn"], deg_per_count=PT["deg_per_count"])))

pins = dict(A={"arm0": {"L2_in": "PA11 (LOCK1)"}, "arm2": {"L2_in": "PB0 (LOCK4)"}, "unused": ["PA12 LOCK2", "PB7 LOCK3", "PA15 LOCK5", "PB1 LOCK6"]},
            B={"arm1": {"L0_in": "PA11 (LOCK1)", "L0n_in": "PA12 (LOCK2)", "L1_in": "PB7 (LOCK3)"}, "arm3": {"L0_in": "PB0 (LOCK4)", "L0n_in": "PA15 (LOCK5)", "L1_in": "PB1 (LOCK6)"}, "unused": []})
nb = dict(A=2, B=6)
OUT = dict(
    file="pose_sense.json", version="body3", date="2026-12-06",
    input_note="rev6/pose_table.json EXISTS (rev 6.1, 2026-12-06): used for the angles, windows and servo goals.  The task text said it did not; the cosim D2 stops are NOT used.  Differences: A leg loaded -134.2 deg (D2: -130.6); B leg -155.1 deg (D2: -149.8 to -152.2); windows +-1 deg (stow, prop) and +-1.5 deg (leg) (cosim harness: +-3, +-5, +-3).",
    method="servo position feedback over the existing servo bus gives the angle part of each pose bit; the new sensors are one Hall bolt-in switch per bolt; the bits are computed in the rotor MCU firmware and sent in the existing six-bit status field (masks 0x09 stow, 0x12 prop, 0x24 legs, unchanged)",
    sensor=SENSOR, bit_masks=dict(LOCK_STOWED=0x09, LOCK_PROP=0x12, LOCK_LEGS=0x24, note="bit 0..2 = first arm of the rotor (stow, prop, legs), bit 3..5 = second arm [repo firmware, cosim world.lock_bits]"),
    rotor_mcu_pins=pins, bolt_switches_per_rotor=nb,
    polarity="bolt-in Hall output ACTIVE LOW (open drain, low = bolt in the jaw), 40 kOhm internal pull-up on the MCU pin [recall, G0 class] plus 100 kOhm on the housing flex; firmware inverts; an open or broken wire reads HIGH = bolt not in = no pose bit = the stand-up faults LOCK instead of walking (safe direction); a short to ground reads 'bolt in' and is caught by the bolt-out check (the firmware commands the bolt out and expects the pin to go high)",
    debounce=dict(firmware_ms=5.0, hardware="10 nF at the pin with 100 kOhm pull-up: 1 ms", reason="5 ms is the repo value (cosim, `lock_active_high`, firmware debounce); the bolt travels 8 to 9 mm and the Hall threshold chatters at the end; the servo position is filtered over 3 reads (3 ms at the 1 kHz bus rate [assumed])"),
    across_slip_rings=dict(conductors=0, note="the six bits go from the rotor MCU to the flight computer in the existing RS-485 ring status frame: no pose wire crosses a ring"),
    new_conductors=dict(per_A_arm=3, per_B_arm=5, per_rotor_A=6, per_rotor_B=10, across_any_hinge=0, wire="28 AWG, 0.8 mm OD [recall]", list_A_arm=["3V3", "GND", "L2_in"], list_B_arm=["3V3", "GND", "L0_in", "L0n_in", "L1_in"]),
    hall_count=dict(A_arm=1, B_arm=3, total=8),
    mass_g=dict(per_hall=0.05, per_magnet=0.02, flex_per_arm=0.4, total=round(8 * 0.07 + 4 * 0.4, 2), tag="[assumed], not in the CAD mass"),
    arms=arms,
    risks=[dict(risk="servo position is not hinge position: backlash, lost motion of the coupler and the cord stretch (the table gives the loaded offset: A leg 0.3 deg, B leg 0.9 deg, propeller 0.1 deg)", handled="windows from the table; the leg bit has no bolt, so a leg bit alone does not prove the hinge is at the stop"),
           dict(risk="A leg window is 328.7 crank counts (+-29 crank deg) because the crank sits near its dead centre: the leg bit is insensitive to the crank there by design", handled="it reads true over the whole dead-centre arc; the stand-up must not take the bit as a position measurement"),
           dict(risk="no servo reply (12 V off, bus fault)", handled="all three bits drop (no position), the stand-up faults"),
           dict(risk="B propeller winch window is missing in the table", handled="OPEN: arm engineer to give it; until then the B propeller bit is not defined"),
           dict(risk="Hall switch operate distance and magnet pocket in the bolt are not measured", handled="bench test first; the switch is on/off only")],
    open_items=["arm engineer: the B propeller winch window and the stowed windows in counts (not in pose_table.json)",
                "rotor firmware: replace the LOCK1..6 raw reads by the computation above; flight firmware and its masks do not change",
                "cosim: replace `world.lock_bits` by the same function (plant has the bolt positions and servo positions)",
                "the Hall places here are [assumed] on this CAD's housings; the bolt tail magnet pocket must be drawn by the arm engineer"])
json.dump(OUT, open(os.path.join(HERE_, "pose_sense.json"), "w"), indent=1, default=float)
print("wrote pose_sense.json:", len(arms), "arms,", sum(len(a["bolt_switches"]) for a in arms), "bolt switches")
for a in arms: print(" arm", a["arm"], a["group"], "bolts", [b["id"] for b in a["bolt_switches"]], "conductors", a["conductors_arm_to_rotor_board"])
