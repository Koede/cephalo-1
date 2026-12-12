# Revolver tool hand: CAD (option O1), 2026-12-03

This is the CAD for option O1 from `../toolhand_barrel_study.md`, the offset revolver cylinder. The study recommends O1, but its Decision section still waits on Forest. This build follows that recommendation, so a different choice would replace it.

Source files, all in this folder:

| File | What it does | Output |
|---|---|---|
| `toolhand_revolver_cad.py` | Builds the solids | `toolhand_revolver_parts.json`, STLs in `toolhand_revolver_stl/` |
| `toolhand_revolver_checks.py` | Interference sweeps and load checks | `toolhand_revolver_checks.json` |
| `toolhand_revolver_coupler_fit.py` | Fit on the coupler rev B.7 hand base, the one hand3 uses | `toolhand_revolver_coupler_fit.json` |
| `toolhand_revolver_render.py` | Renders | `toolhand_revolver_1..4.png` |

The frame matches the study: z is the tool axis, z = 0 is the bottom face of the hand base, and +z points away from the arm. Distances are in mm and masses in g.

## Result
- **Every interference check passes.** No two parts overlap when parked. The cylinder turn sweep (-144° to +144°) is clear. The feed sweep (0 to 90 mm) is clear for each of the five chambers. The barrel spin sweep (0° to 360°) is clear with each of the five tools in the barrel.
- **Coupler fit passes.** The tool hand bolts to the hand base's four M3 inserts like hand3's pack plate does. It touches nothing on the hand base, the collar (locked or open), the arm socket or the nose ring. The plate seats on 782 of the hand base's 864 mm² bottom face.
- **Mass is 346.7 g (CAD), against the 335 g target and 350 g cap.** The study estimated 325 g, so only 3.3 g of margin is left. Printed parts make up 106 g at the CF-resin density of 1.20 g/cm³ (estimate). Servos, bearings, tools and hardware make up the rest, at datasheet or estimated masses.
- **Tool change takes 1.23 s any-to-any (worst case), 1.12 s between neighbouring chambers, and 0.75 s from parked.** That matches the study: a 90 mm stroke at 222 mm/s, and a 144° turn in 0.27 s.
- **The longest tool's tip is 205 mm from the hand base.** The widest reach from the axis is 53.6 mm, at the corner of the spin servo next to the barrel. The study sketch had 41 mm.
- **Centre of mass:** 3.2 mm off the axis and 97 mm up when parked (study: 7 mm off, 65 mm up). The moment at the coupler with the arm flat is 0.36 N·m from the hand's weight, against the arm's 1.0 N·m continuous rating.

![parked](toolhand_revolver_1.png)
![tool out](toolhand_revolver_2.png)

## How it works
1. **Selecting a tool.** Five cartridges sit in a five-chamber cylinder whose axis is 14.46 mm off the tool axis. The selector STS3032 sits under the cylinder and turns it directly, by up to 144° either way, so the chosen chamber lands on the tool axis ("station 0").
2. **Holding stored tools.** Each cartridge has a rear neck (Ø10 × 4) and flange. A fixed C-shaped **rail** sits in the necks of all stored cartridges, so they cannot slide either way, whatever the hand's attitude. At station 0 the rail is open, and the **finger** of the feed carriage fills that gap.
3. **Feeding the tool out.** The feed STS3032 drives a GT2 belt through a 2:1 gear step-up to a 30T pulley at the top of the hand. The belt moves a carriage on two Ø3 rods. The finger in the neck pushes the cartridge 90 mm straight up: out of its chamber, through the bulkhead and into the barrel. Driving back, the finger pulls the cartridge into the same chamber, and its neck lands back in line with the rail.
4. **Barrel.** The barrel is a printed spindle on two 6704-2RS bearings. The rear one floats; the front one locates the spindle between a step and a cap. Two ribs in the barrel bore engage two grooves in the cartridge, so the barrel turns the tool. The front lip (bore 12.6) takes the 15 N pull. The spin ST3215-HS drives the barrel 1:1 through an m1.5 z20 gear pair.
5. **Work push.** The 8 N push goes from the cartridge's rear face into the finger. The finger stays in the neck while the barrel turns, 0.5 mm behind the barrel.
6. **Sequencing rule.** The cylinder must not turn while a tool is out. At that point station 0 has neither a cartridge nor the finger, and the empty chamber is the only place that tool can go back to.

![section](toolhand_revolver_3.png)
![rail](toolhand_revolver_4.png)

## Changes from the study sketch
| Study | CAD | Why |
|---|---|---|
| A ball plunger holds stored cartridges | A fixed C-rail in the necks, completed by the finger at station 0 | Holds every stored tool positively both ways, with no detent force to tune and no extra parts |
| Spring pawls in the barrel take the 8 N push | The finger takes it, through the belt into the feed servo | The feed pulls the cartridge out in the same direction as the work push. Pawls would have to hold 8 N but let go below the feed's 23 N stall, which leaves too narrow a window |
| m2 z12 barrel gear, 6 mm face | m1.5 z20, 10 mm face, 30 mm centres | Lewis stress at the 1.96 N·m stall drops from 55.6 to 27.2 MPa, under the 30 MPa printed allowable. The spin servo moves 6 mm further out |
| Keys stand out of the cartridge | Two grooves cut into the cartridge, ribs in the barrel and chambers | Keeps the barrel wall 2.3 mm thick at the 6704 seat |
| Feed servo low beside the cylinder | Drive pulley and feed servo at the top beside the barrel; the bottom has only an idler | There is no room for a pulley under the carriage's park position above the plate |
| 4.5 mm "collar hang" boss under the hand | Flat plate at z = 0 | Coupler rev B.2 and later end the collar 1.2 mm above the hand base's bottom face, so hands bolt on flat (as on hand3) |

## Coupler fit (hand3 coupler, rev B.7 hand base)
- **Clocking:** the tool hand is turned 93° about the axis relative to the coupler (`DELTA`, chosen by a 1° scan). This is the clocking that keeps all four screw seats in solid plate, keeps every head clear of the features printed onto the plate, and leaves a driver path above three of the four heads (27 to 29 mm). The fourth head (az 240) is under the selector servo, so that servo comes off first when the hand is unbolted.
- **Screws:** 4 × M3 × 8 DIN 7991, countersunk flush with the plate top, 5 mm into the hand base inserts. They overlap nothing.
- **Wires:** the 12 V, GND and data leads leave the pin board through the hand base's centre bore (r 3.5). The plate has an r 4.6 hole over it. The tool hand needs no motor bullets, so its hand base can be printed without them (they would clear anyway). The hand3 lead grooves and exit slot are simply covered.
- **Collar:** there is a 1.2 mm gap from the collar bottom to the plate. About 100° of the azimuth has nothing outside r 26 below z = 20, so a thumb and finger can reach the collar's knurl there. The rest is partly blocked by the posts and pedestal; the collar can still be gripped on its side.
- **Coupler loads:** the worst working bending is 1.42 N·m (5 N at the tip plus the weight, arm flat), against the 9.4 N·m design load. The `handmount_b.stresses` margin is 10 against the 30 MPa interlayer limit. Twist at spin stall is 1.96 N·m, 3 % over the coupler's 1.9 N·m design twist; the key bears 10.2 MPa at that load.

## Load checks (hand formulas, `toolhand_revolver_checks.json`)
| Check | Value | Limit |
|---|---|---|
| Barrel ribs, shear / bearing on the groove at 1.96 N·m | 2.5 / 4.9 MPa | 30 MPa |
| Hex shank bearing in the cartridge at 1.96 N·m | 10.2 MPa | 30 MPa |
| Barrel gear m1.5 z20, Lewis, at 1.0 N·m sustained / 1.96 N·m stall | 13.9 / 27.2 MPa | 30 MPa |
| Feed gear m1 z15, Lewis, at feed stall | 20.3 MPa | 30 MPa |
| Finger bending at 8 N push / at feed stall (23 N) | 6.4 / 18.4 MPa | 30 MPa |
| Feed servo torque to hold the 8 N push | 0.153 N·m (0.35 of stall, 1.04 of rated) | see open items |
| Finger friction on the turning cartridge at 8 N push (μ 0.2, est.) | 0.010 N·m, 0.12 W | — |
| Lip bearing at 15 N pull | 0.33 MPa | 30 MPa |
| Barrel bearings, 5 N at the tip, rear / front | 11.9 / 16.9 N | about 1 kN C0r |
| 12 V pin, all three servos stalled | 3.7 A | 5.2 A |

## Parts
| Part | How it's made | Mass (g) |
|---|---|---|
| Rear plate: plate, selector-servo pillars, rod pedestal and post sockets | Printed as one part | 12.8 |
| Cylinder: 5 chambers, hub, spoke webs, front pin | Printed | 21.0 |
| C-rail | Printed | 3.1 |
| Bulkhead | Printed | 5.5 |
| Housing: legs, rear seat, gear chamber | Printed | 6.0 |
| Housing top: step, front seat, feed cheeks, servo clamp, spin-servo bracket | Printed | 8.0 |
| Cap | Printed | 0.7 |
| Spindle (barrel, with gear) | Printed | 10.3 |
| Spin gear | Printed | 7.2 |
| Feed gears z30 and z15 | Printed | 4.9 |
| Carriage with finger | Printed | 4.4 |
| Cartridge | Printed, ×5 | 4.5 each |
| ST3215-HS spin servo | Bought | 68 |
| STS3032 servos | Bought, ×2 | 20 each |
| 6704-2RS bearings | Bought, ×2 | 5 each (est.) |
| GT2 30T pulley, 20T idler, belt | Bought | 12.1 |
| Guide rods: Ø3 steel (+y) and Ø3 carbon (-y, anti-rotation only) | Bought | 7.5 |
| Ø4 carbon posts | Bought, ×3 | 6.9 |
| Shafts, MR63 bearings, 12 V to 6 V buck, screws, wires | Bought | 15.9 |
| Tools | Bought, as the study | 79.6 |

STLs are in `toolhand_revolver_stl/`. The five cartridges are one STL.

## Sim
The full tool-change cycle is animated at real servo speeds, with loads and collision checks along it, in
`toolhand-revolver-sim.md` (viewer: https://claude.ai/artifact/M5rmje8QkFt6QnivjuH71M).

## Open items
- **Mass margin is 3.3 g.** If the real servos or the pulley come in heavier, the next savings are the rear plate (12.8 g) and the spindle wall.
- **Chuck diameter.** The tool passes the barrel lip (bore 12.6), so the mini keyless chuck must be under 12.2 mm across. Measure it; a wider one needs a bigger lip and a bigger cartridge.
- **Feed servo holding the push.** Holding 8 N needs 1.04 × the STS3032's rated torque. That is fine for short pushes, but long screwing could heat the servo. If it does, add a latch at the deployed position.
- **Coupler twist.** The spin stall is 3 % over the coupler's design twist. That is acceptable for a stall-only case, but worth an FEA pass if the spin servo is ever run at stall for long.
- **Estimated geometry.** Servo shaft offsets, ear heights and the regulator outline are estimates. Check them against the real parts before printing. The rail-end lead-ins and gear teeth are modelled simply: the gears as tip-circle rims.
- **Controller:** never turn the cylinder while a tool is out. Park the barrel at 0° or 180° before feeding, so the ribs line up with the grooves.
- **Not yet done:** a printable drawing set, wire routing from the centre hole to the three servos, and a MuJoCo or bench test of the feed and retract.
