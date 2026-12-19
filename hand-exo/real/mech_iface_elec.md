# Pointer Half-Gauntlet: electronics, laser and tester modules, safety tests (R3b, part 2)

Same frame and tags as `mech_iface_spec.md` (mm, g, N, N·m; x along the finger from the MCP axis). Scripts: `calc/elec_calc.py`, output `calc/elec_calc.out.txt`. Nothing here was bench-tested.

## 1. Pod and power (P13)
- **Pod:** 104 x 44 x 13 outer, 2 mm walls, x -223 to -119, y -44 to 0, z 16 to 29, open top with a lid. Row A (radial, y -4 to -19): BT2.0 300 mAh cell (67.3 x 11.8 x 6.1) with its protection board stacked on it, the boost, the fuse. Row B (ulnar, y -21 to -40): USB-C charger, XIAO nRF52840, DRV8833 carrier, shunt. Footprint fill 53 %, 19.3 g of electronics (calc from `bom_verified.md`). The INA219 carrier is left out; current is read across a 50 mΩ low-side shunt by the XIAO ADC (guess, resolution not checked).
- **Cell protection:** a DW01A-class board: overcharge 4.25 to 4.35 V by variant, overdischarge 2.4 V (looked up: S9). Series **fast fuse 0451003, 3 A, 125 V, 6.10 x 2.69 mm** (looked up: S4). The cell supplies 2.1 A at the 1.1 A motor cap (70 % of the fuse rating) and 2.6 to 2.9 A at the 1.35 A chop limit (calc). A dead short is about 30 A (cell 80 mΩ, guess); fuse and board must clear it. If 1.35 A bursts blow the fuse, move to a 4 A part (listing not seen).
- **Charging:** USB-C board with MCP73831, PROG 6.65 kΩ for 0.15 A = 0.5 C (looked up: S10, I = 1000 V / R). It ends at 4.2 V while the cell tolerates 4.35 (looked up: bom S4); about 6 % of capacity is left unused. **Hardware lockout:** VBUS pulls the boost enable low through a small N-FET (BSS138 class, guess), so the 6 V rail is dead with a cable in.
- **Motor path** (6 V boost to M±): wire 0.11, driver 0.18 (guess), two switch contacts 0.10 (guess), pogos 0.09 = 0.48 Ω. At 1.1 A the motor sees 5.47 V (9 % lost); hard stall with no chop is 1.42 A (calc). M± wires are AWG26 silicone, the rest AWG30 (guess lengths 0.30 m to the ring, 0.12 m on).

## 2. Dead-man rocker (P14)
A rocker arm over two Omron D2F in a 20 mm ring on the middle finger, thumb-pressed. The NKK rocker is unusable: 0.1 A at 28 V (looked up: S5). The D2F general type is rated 2 A at 30 V DC resistive (looked up: S6, catalog table via search; the -01 variant is only 0.1 A and must not be bought). Wiring per switch: common to the seat M+ (or M-) line, NO to the driver output, NC to one shared brake node. Released: driver open, motor shorted (brake current 0.5 A, 0.08 N·m from 115 rpm, calc). The MCU senses the rocker with a 5 mA test pulse (open circuit means released). No MCU or driver state can energise M± with the rocker released.

## 3. Harness and hinge (P15)
14 conductors in a braided sleeve: pod, plate ulnar edge, ring, then radial to the hinge. The bundle wraps a **Ø26 drum coaxial with the MCP pin**; the path changes by 25 mm over 110 degrees of flexion, taken by a service loop with bend radius of at least 6 mm (guess). Clamps on both sides of the drum pull on the sleeve, not on solder joints. Pod connector: 6-pin 1.25 mm latching header (type not chosen); finger end: the pogo block.

## 4. Laser and tester modules (P16, P17)
Same datum block, rail, pad board and plunger bores as the driver module; the rail stays full length to FT+2 as a thin tail.
- **Laser:** Picotronic DI650-1-3(5x12), Ø5 x 12 mm, 650 nm, 1 mW class 2, 2.7 to 3.3 V, 10 to 35 mA (looked up: bom S10). A 2-diode OR and a 3.3 V LDO in the module take power **from M+/M-**, so the beam exists only while the rocker is held and the driver outputs 4.5 V DC; LDO dissipation 28 mW (calc). The diode sits in a Ø5.3 bore at z 20.5, x 38 to 50 (the CAD diode overlapped the body by 587 mm³, review_cad). The ID chip tells firmware to limit current to 60 mA (guess).
- **Tester:** two Ø1.5 spring probes at y ±3, 0906-1 class, 6.25 mm (looked up: bom S8), 27 k/100 k divider: 3.31 V at 4.2 V, 33 µA (calc; ratio looked up: bom S27) into P4. Range 0 to 4.2 V: 1S, AA, AAA; not a 9 V block. Probe force and any load pulse are not chosen.

## 5. Safety list with bench tests (before wearing)
| # | Item | Test |
|---|---|---|
| 1 | Module cannot leave forward with the gate up | 40 N pull on a loaded module for 10 s; no motion over 0.3 mm |
| 2 | Release force 3 to 10 N | Force gauge, gate pressed, 10 pulls per module; set plungers |
| 3 | Rear stop under push | 90 N rearward for 10 s; no crack, set under 0.2 mm |
| 4 | Dead-man stops the motor | Run to 115 rpm on the bench, release the rocker, record the stop; target under 50 ms; MCU unplugged |
| 5 | Driver cut off when released | Meter on M± pins, driver at 100 %: 0 V |
| 6 | Fuse and board clear a short | Short the cell leads through 20 mΩ behind a shield; fuse opens, cell under 60 degrees |
| 7 | No heat on skin | 10 s stall at 1.1 A in a dummy-finger rig, thermocouple under the splint; stop at 41 degrees |
| 8 | Wrap force 0.8 to 1.6 N | Dummy finger 15 x 10.5 mm on a force gauge, 20 closings; repeat 1 mm wider |
| 9 | Release with power dead, cell out | Time to free a clamped finger by pull pin then hand withdrawal; target under 5 s |
| 10 | Petal pinch | 9 mm probe and finger in the closing gap; no more than 5 N |
| 11 | Laser class | Meter at 100 mm, under 1 mW; dark with the rocker released |
| 12 | Charge lockout | Cable in: M± at 0 V, boost off |
| 13 | Plate load | 0.157 N·m on a hand model, 1000 cycles each way; strap slip under 2 mm |
| 14 | Wrist clearance | Extend a model to 45 degrees: no plate and pod contact |
| 15 | Pogo contact | 100 insertions; each pin under 100 mΩ; fibre bridging test across pads, no leakage |
| 16 | Hinge harness | 5000 flexions of -20 to 90 degrees, continuity on all 14 wires |

## 6. Numbers I could not fix
Fuse melting I²t and the 4 A listing (the 3 A row was garbled in the search summary); DRV8833 carrier Rds(on) and whether its sense pins are exposed; D2F dimensions, operate force and life with a motor load; shunt resolution on the XIAO ADC; ID chip part; pod connector part; laser module current limit; tester probe and load; cell internal resistance; charger default current.

## Sources
S4 Littelfuse 0451003, https://www.littelfuse.com/products/fuses-overcurrent-protection/fuses/surface-mount-fuses/nano-2-fuses/451/0451003 · S5 NKK M2025, https://www.datasheets.com/nkk-switches/m2025tjg01-fc-1b · S6 Omron D2F, https://shop.cpu.com.tw/upload/2012/03/d2f-series-en.pdf · S9 DW01A datasheet, https://uelectronics.com/wp-content/uploads/2021/05/Datasheet-DW01A.pdf (variants differ) · S10 MCP73831 charge-current rule, https://learn.sparkfun.com/tutorials/lipo-usb-charger-hookup-guide/setting-the-charge-current · "bom S#" = `bom_verified.md`.
