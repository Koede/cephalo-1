# Swappable module interface (the "holster") and example modules: WIDEN

Lane: how a tool module locks onto the finger unit, how it gets power and data, and which modules make sense. Frame: x along the index finger from the MCP (tip at x≈94), y to the thumb, z up from the back of the finger. The module seat sits on top (z+) of the finger splint at x≈45–80 (guess). Calcs: `/home/user/cephalo-1/hand-exo/study/calc/iface_calc.py`.

## Main findings

1. **Design loads** at the seat, with a ×3 factor for printed parts (guess): **0.9 N·m twist about x** (0.3 N·m bit reaction, from attach.md), 90 N push (30 N, brief), **45 N pull** (15 N for a stuck bit, guess), and **1.2 N·m bending** (a 10 N knock at 40 mm, guess) (all calc).
2. **Magnets alone fail for the screwdriver.** Two 6.35×3.18 mm N52 discs pull 25 N on steel (looked up: 2.85 lb each, [K&J D42B-N52](https://www.kjmagnetics.com/proddetail.asp?prod=D42)). Through a 0.4 mm printed skin I expect 13–18 N (guess). The 45 N pull needs 2.5–3.5× more, and the peel moment is 0.08–0.11 N·m against 1.2 N·m needed (calc). Magnets are fine for the laser, light, ToF and tester modules (≤10 g, no twist). The screwdriver needs a positive mechanical latch.
3. **Pulling a module off the rail without a release button is easier than it looks.** A printed snap beam (8×5×1.2 mm, 0.8 mm deflection, PETG E≈2 GPa, guess) needs 6.7 N to deflect at 2.2 % strain. With a 45° catch face it pulls off at only 12.5 N (calc). The fix is a **90° catch with a push-button release**. The catch then sees 6 MPa at the design pull (calc).
4. **A bayonet must not turn about the bit axis.** If it does, every unscrew either unlocks it or needs a 0.9 N·m detent, which is too stiff to turn with one hand. Turned about z, the lugs see 56 N and 16 MPa (calc). A side knock then still tries to turn it, and a friction detent would need 150 N at r = 8 mm (calc). So the bayonet needs a **positive latch pin**.
5. **Electrical.** The motor stalls at 1.6 A (Pololu HP 6 V, brief). Magnetic pogo contacts are rated 1–3 A per pin (looked up, [ATTEND 303](https://www.digikey.ca/en/product-highlight/a/attend/303-series-pogo-pin-connectors)). Mill-Max discrete pins are rated 2 A continuous / 3 A peak at 20 mΩ (looked up, [Mill-Max via DigiKey](https://www.digikey.com/en/product-highlight/m/millmax/3-mm-stroke-spring-loaded-connectors)). At stall the V+ and GND contacts drop 64 mV and dissipate 0.1 W (calc). I could not open a per-pin rating for the **Adafruit 5467**: adafruit.com is blocked in this session, and the retailer listings give none. Bench-test it at 2 A before relying on it.
6. **The motor driver's current limit can double as the torque limit.** The DRV8830 is 1 A continuous / 1.3 A peak, 2.75–6.8 V, on I2C. It has a 200 mV sense threshold and up to 9 addresses (looked up, [TI DRV8830](https://www.ti.com/product/DRV8830)). A 0.2 Ω sense resistor gives a 1 A limit (calc). On the 150:1 HP motor that is about 0.14 N·m (calc, assuming linear torque/current and 0.1 A no-load current, guess). That sits inside the 0.05–0.2 N·m window. At 3.7 V the stall current falls below 1 A (guess), so the limit must also be set in firmware.
7. **Honest surprise:** every example module except the screwdriver and the gripper weighs **1–5 g of electronics** (guess). Physically swapping them adds mostly theatre, and a ~3 g latch per swap. The serious alternative (option G) builds them all into one fixed tip.

## Options

| | Option | Lock (twist / pull / bend capacity) | Electrical + bus | One-hand swap | Mass, seat+module side (guess) | Wow |
|---|---|---|---|---|---|---|
| **A** | **Dovetail rail + 90° snap latch + push button.** Module slides on along −x from the tip. | Flanks: 64 N, 1.1 MPa bearing at 0.9 N·m (calc). Catch 6 MPa (calc). Pass ×3 | 6 sprung pogo pins in the seat, flat gold pads on the module. I2C + EEPROM ID | Hold the module in a desk/belt caddy, push the finger in until it clicks; thumb the button to release. ~3 s (guess) | 3 + 2 g | Medium: a solid click |
| **B** | **Quarter-turn bayonet about z + spring latch pin.** 3 lugs, r = 8 mm, ring Ø≈20 mm | Lugs 56 N, 16 MPa (calc). Pass with a latch pin; a friction detent fails (finding 4) | Concentric ring pads + centre pin, so contact works at any angle. I2C + EEPROM | Needs a twist: easy against a caddy, awkward in free air. ~4 s (guess) | 4 + 3 g | High: a "twist-lock" turret |
| **C** | **Magnetic + 2 locating pins + flick latch.** Adafruit 5467-style magnetic pogo block (6 pins, 2.2 mm pitch, looked up, brief). Steel Ø3 mm pins take the twist | Pins 75 N, 11 MPa (calc). Magnets 13–18 N pull, 0.1 N·m peel (guess/calc). The latch carries the pull and bending | Magnetic pogo block. I2C + EEPROM | Best: it self-aligns and snaps on. Flick the latch off. ~2 s (guess) | 4 + 3 g | **Highest**: the module jumps into place |
| **D** | **Mini T-rail + spring plunger** (Picatinny style: 5.23 mm slots at 10.01 mm pitch, looked up, [Wikipedia](https://en.wikipedia.org/wiki/Picatinny_rail)), scaled to a 16 mm wide rail | Plunger in a slot takes the x load; T flanks as in A | A pogo strip that can index at any slot. Can carry 2 small modules at once | Pull the plunger, slide. ~4 s (guess) | 4 + 2 g | Medium-high: "tactical" look, stacked modules |
| **E** | **Camera cold shoe** (foot ≈18.6 mm wide, guess, ISO 518 not checked). It matches finger breadth 17–20 mm | Rails are fine. Standard thumbscrew or quick-release shoe | Add pogo pads to the shoe floor | Thumbscrew: two hands. Quick-release shoe: one (guess) | 5 + 4 g | Low-medium. Bonus: real stock accessories (mini LED lights) fit |
| **F** *(unusual)* | **Auto-swap dock (Iron Man suit-up).** Modules wait in a holster on the forearm cuff or desk. Point the finger in; a micro-servo or SMA latch in the seat grabs the module; a gesture or button releases it | Same latch as A, but motor-driven. The servo only moves the latch and never carries load | As A. Base reads the ID, then powers up | **Zero hands**: dock, click, pull. ~1.5 s (guess) | 3 + 2 g + 2.2 g servo (brief) | **Very high** |
| **G** *(removes the function)* | **No swap: fixed multi-tool tip.** Bit, laser, LED, ToF and tester probes are built into one head. The "holster" comes off only with 2 screws, for service or the gripper | Screws: no latch risk | Board-to-board, no hot swap | None needed: choose the tool in software | ~8 g of extras on one head (guess) | High: "everything at once" (laser and ToF aim where the bit goes) |
| **H** | **USB-C shrouded module.** A USB-C plug on the module and a receptacle on the seat. A printed shroud carries the loads | Shroud as A. The connector carries no load (USB-C holds only ~8–20 N, guess) | USB: 3 A (guess), 10k cycles (guess). Allows **smart modules with their own MCU** | Like A. Plug alignment is fiddly blind (guess) | 4 + 3 g | Medium |

### Pros, cons, killer risk

| | Pros | Cons | Killer risk |
|---|---|---|---|
| A | Simplest; print-tuned; carries all loads with a big margin | Needs a caddy for one-hand use; dovetail fit drifts with print tolerance (±0.1 mm, guess) | Rail wear makes the module rattle and the bit wobble |
| B | Compact round turret; orientation-free contacts | Twist to swap; latch pin adds parts | A knock about z turns it loose if the pin is skipped |
| C | Fastest and most "wow"; self-aligning contacts | Magnets alone fail (finding 2); stray steel screws stick to it | User skips the latch; the screwdriver peels off at about 0.1 N·m bend |
| D | Several modules at once; lots of positions | Longest seat; plunger needs a fingernail | Seat length crowds the PIP joint flex |
| E | Bought accessories fit | Thumbscrew is two-handed; tall | Bought lights or lasers ignore our hot-swap and laser safety rules |
| F | Matches "Iron Man" best; no hand needed | Most complex; an actuator in the seat | Latch fails closed with power dead. Fix: manual release lever (brief rule) |
| G | Lightest total; no wear, no hot swap; tools combine | Breaks Forest's explicit "detach the holster" wish | Forest rejects it |
| H | Standard cable and power; smart modules | USB is fragile under side load; bulky on a finger | The connector carries the load and breaks |

## Bus choice (applies to A–F, H)

| Scheme | Pins | Module parts | Verdict |
|---|---|---|---|
| ID resistor on an ADC pin | 1 | Resistor; module drives itself as dumb analog | Cheap, but cannot run a motor driver or a sensor. Light only |
| 1-Wire ID (DS28E07: 1024 bit, factory 64-bit ID, 3.0–5.25 V; looked up, [ADI](https://www.analog.com/en/products/ds28e07.html)) | 1 | ID chip + dumb power | Good for ID; still needs separate power lines |
| **I2C + EEPROM, dumb peripherals** (DRV8830, INA219 0–26 V bus, ADS1115 16-bit / 860 SPS / ±6.144 V PGA; looked up, [TI INA219](https://www.ti.com/product/INA219), [TI ADS1115](https://www.ti.com/lit/gpn/ADS1113)) | 4 (+DET) | EEPROM + the chip it needs | **Carry forward.** Firmware lives in the base; modules are cheap |
| Smart module with own MCU (I2C target or USB) | 4 | MCU + firmware per module | Most flexible, but each module needs its own firmware to maintain |

**Proposed 6-pin pinout** (fits 5467 or 6 pogo pins): GND, VBAT (3.0–4.2 V, behind a load switch), 3V3, SDA, SCL, DET. Hot-swap rules (guess, to verify): DET is the **last pin to make and first to break**. The base keeps VBAT off until DET is closed and the EEPROM ID has read correctly, and cuts it within 1 ms when DET opens. Use a hot-swap I2C buffer (for example TCA4307, guess) so a half-made contact cannot hang the bus. A laser enable line is pulled low on the module, so a laser always arrives OFF.

## Example modules

| Module | Real part | Key numbers | Safety |
|---|---|---|---|
| **Screwdriver** (other lane sizes it) | Pololu HP 150:1 + DRV8830 on the module | 0.14 N·m at a 1 A limit (calc) | Torque cap through current; stop the motor on release |
| **Battery tester** | INA219 (or ADS1115) + MOSFET + 3 Ω pulse load | Measures open-circuit V, then V under a 0.5 A / 100 ms pulse; R_int = ΔV/ΔI. Pulse 0.75 W, 0.075 J (calc). Range ≤26 V (looked up) | Fused probe; refuse >26 V; probe spacing set so it cannot short a LiPo pack (guess) |
| ↳ probes | Gold pogo at the fingertip + a contact on a thumb ring | **Pinch a cell between thumb and index to test it** (wow) | Thumb wire runs across the hand plate (entanglement check) |
| ↳ display | RGB LED bar (G/A/R) + reading on the base or phone | 0.49" OLED optional (guess) | none |
| **Laser pointer** | Picotronic DI650-1-3(5x12): 650 nm, **1 mW, Class 2**, 2.7–3.3 V, 5×12 mm brass (looked up, [datasheet](https://asset.conrad.com/media10/add/160267/c1/-/en/001283401DS01/datasheet-1283401-picotronic-laser-module-dot-red-1-mw-di650-1-3-5x12.pdf)) | ~2 g (guess) | **Recommend Class 2 ≤1 mW.** Class 3R/IIIa allows up to 5 mW visible (looked up, [LBNL](https://ehs.lbl.gov/resource/laser-classification-explanation/), [FDA](https://www.fda.gov/radiation-emitting-products/laser-products-and-instruments/important-information-laser-pointer-manufacturers)). A finger-aimed beam sweeps faces, so do not use 3R. Never 3B (>5 mW). Also: a 1 mW Class 2 limit (guess, not confirmed in eCFR Table II-A); off by default, two-step arming, 30 s auto-off (guess) |
| **Rangefinder** | ST VL53L1X ToF: up to 4 m, 50 Hz, I2C 0x29, 4.9×2.5×1.56 mm (looked up, [ST](https://www.st.com/en/imaging-and-photonics-solutions/vl53l1x.html)) | Measure the screw depth or the distance to a wall; ~1 g on a board (guess) | Class 1 IR emitter (guess) |
| **Work light** | 1 white LED, ~0.5 W (guess) | Lights the screw head | Hot LED: keep it 41 °C away from skin (wrap.md R6) |
| **UV 365 nm** (optional) | 1 UV LED | Leak dye / ID checks (guess) | **Covered by IEC 62471-6 risk groups**; photokeratitis risk at close range (looked up, [LBNL LEDs](https://ehs.lbl.gov/resource/light-emitting-diodes-leds/)). Limit to RG-0/1, guess. Drop it if it can't be classified |
| **Mini gripper** | 2.2 g micro servo, ~0.1 kg·cm at 3.7 V (brief) | ~1 N at 10 mm jaws (calc: 0.0098 N·m / 0.01 m) | Pinch force too weak to hurt, but also too weak to be useful (guess) |

## What to carry forward

- **A** (dovetail + 90° snap + pogo + I2C/EEPROM) as the robust baseline.
- **C** with a mandatory latch, or **F** (auto-dock) as the "wow" contender. F also suits a forearm-cuff holster.
- **G** as the challenger: offer Forest a fixed sensor tip (laser + ToF + light + tester probes, ~8 g, guess) and swap only the screwdriver/gripper "holster".

## Gaps

- Adafruit 5467 per-pin current and magnet force (site blocked). Bench test planned at 2 A for 10 min.
- The Class 2 ≤1 mW figure: confirm in 21 CFR 1040.10 Table II-A ([Cornell LII](https://www.law.cornell.edu/cfr/text/21/1040.10)).
- ISO 518 shoe dimensions, the USB-C forces, and the TCA4307: all (guess).
