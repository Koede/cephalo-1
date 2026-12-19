# Stow and extend the tool: options study (WIDEN)

Sub-function: move the screwdriver bit from a stowed position (tip behind the fingertip, finger pad free) to a working position (tip past the fingertip, on the index line). Hold it there under screwdriving push, then put it away again. Frame as in the brief: x along the index finger from the MCP, fingertip at x ≈ 94.

## Key findings

1. **The stroke is about 30 mm, and an M3 lead screw is too slow for the wow.** Stowed tip at x ≈ 85, working tip at x ≈ 110–120 (guess: about 20 mm proud so he can see the screw and reach a recess), so the stroke is 25–35 mm (calc). An ISO M3 coarse thread has a 0.5 mm pitch. On the 1000 rpm Bambu N20 that gives 8.3 mm/s, so **30 mm takes 3.6 s**. The 400 rpm version takes 9 s (calc). DFRobot's 150:1 M3-shaft motor is listed at 1.1 mm/s (looked up: https://70ic.com/627897/FIT0577.pdf). The speed target for a "snikt" is ≤0.5 s (guess). Getting there takes a 2–4 mm lead screw, a rack, or a spring.
2. **The hold load comes from the push, not the deployment.** Users in a lab study pushed a Phillips driver with about 67 N on average (looked up: https://www.eng.mu.edu/nagurka/Hickok_Screwdriver-bit-head%20_HFES%202014_Final.pdf). At 0.2 N·m on small screws I expect 15–40 N (guess). **Design hold: 50 N with no backdrive.** Every option must carry this through a hard stop or a self-locking element, never through a servo or a spring.
3. **The twist path decides where the bit lives.** The wrap study says level-II twist (0.28 N·m) cannot go through finger rings (17–50 kPa against a 16 kPa comfort cap) and must go into a back-of-hand plate (looked up via ../widen/wrap.md). So **any bit carried on the finger needs a carrier hinged to the plate at the MCP flexion axis.** A hinge with its pin along y takes torque about x. The finger then only aims the bit up and down. The other choice is to mount the bit on the plate itself (options C, D) and let the finger lie under it as the pointer.
4. **Finger flexion is a reach problem, not a collision problem.** A rigid barrel on the back of the proximal phalanx does not hit the middle and distal phalanges, because they fold away underneath it. Index flexion is about MCP 80–86°, PIP 97–104°, DIP 68–82° (looked up: https://pmc.ncbi.nlm.nih.gov/articles/PMC4372184/table/tbl3 and https://www.thieme-connect.com/products/ejournals/html/10.1055/s-0044-1788593). The real hazard is **a bit left out while he makes a fist**: it then sticks out 70–110 mm from the knuckles like a spike (calc from the geometry). Auto-retract on flexion is a safety feature (option G gives it for free).
5. **Flexible shafts cannot cross a finger joint.** A 3 mm shaft has a minimum bend radius of about 80 mm and passes only about 30% of its power at that radius (looked up: https://www.machinedesign.com/motors-drives/article/21833481/flexible-rotary-shaft-operation-uses-and-advances). The finger joints bend at a 10–15 mm radius (guess).

## Common numbers

| Item | Value | Tag |
|---|---|---|
| Bit | 4 mm hex micro bit, 28 mm long (Wiha 7003Z, Facom ES/EH) | looked up: https://uk.rs-online.com/web/p/screwdriver-bits/1884027 |
| Bit mass | 0.866·4²·28 mm³ × 7.85 g/cm³ ≈ 3.0 g | calc |
| Drive motor | Pololu micro metal gearmotor, 10×12×25 mm, 9.5 g; 298:1 HP = 4.0 kg·cm stall | looked up: https://www.pololu.com/product/2368/specs, brief (/994) |
| Moving pod (motor + bit + magnetic holder + shell) | ≈ 9.5 + 3 + 2 + 5 ≈ 20 g | calc + guess |
| Moment of a 20 g pod at x = 60 about the MCP | 0.02·9.81·0.06 ≈ 0.012 N·m | calc |
| Finger mass budget (from wrap study) | ≤ 15 g | guess (wrap.md R5) |
| M3 lead screw self-locking? | Lead angle atan(0.5/(π·2.7)) = 3.4° < friction angle 11° (μ 0.2) → **yes** | calc |
| M3 screw thrust on a 90 g·cm N20 | F = 2π·T·η/L = 2π·0.0088·0.3/0.0005 ≈ 33 N | calc (η 0.3 guess) |
| 2 mm lead screw, same motor | 33 mm/s, 0.9 s per 30 mm; lead angle 13° > 11° → **not self-locking** | calc |

## Options

| # | Option | How it works | Stroke / time | Holds the 50 N push by | Mass on finger | Envelope | Bit change | Wow |
|---|---|---|---|---|---|---|---|---|
| **A** | **Lead-screw carriage on rails** | The motor-plus-bit pod rides on two printed rails on a finger carrier (hinged at the MCP). An N20 M3 threaded-shaft motor pushes it. | 30 mm in **3.6 s** at 1000 rpm (calc). 0.9 s with a 2 mm lead screw, but that one is not self-locking. | Self-locking M3 (calc) | Pod 20 + N20 ≈ 10 (guess) + rails 4 ≈ **34 g** (calc) | About 18 mm tall over the finger (guess) | Tip exposed, magnetic pull-out | 2: slow whirr |
| **B** | **Fixed motor, hex plunger through a spline** | The drive motor sits at the carrier root (x ≈ 10–35). Its output gear has a 4 mm hex bore. A 55–60 mm hex rod (bit holder at the tip) slides through it. The plunger is moved by a small rack and servo, or a lead screw on the tail. | 30 mm. Servo-and-rack: pinion r = 30/π ≈ 9.5 mm for 180°, **≈0.36 s** at 0.12 s/60° (calc, looked up: https://www.getfpv.com/electronics/servos/emax-es08ma-ii-12g-mini-metal-gear-analog-servo-for-rc-model.html) | Hard stop plus a detent collar. The servo would need 50·0.0095 = 0.48 N·m = 4.8 kg·cm, so it must **not** hold the push (calc). | Motor near the MCP; only a 5 g rod moves (calc) | 12–14 mm (guess) | Holder at the rod tip | 4 |
| **C** | **Switchblade swing arm** | The pod is on a 110 mm arm pivoting on the hand plate at x ≈ -10. Stowed, it lies back along the hand toward the wrist. A servo flips it 180° to lie over the straight finger. | 180° in ≈0.36 s (calc, same servo). Arc radius about 110 mm (calc). | Hard stop on the plate plus an over-centre latch | **0 g** (pod rides on the plate, the finger lies under it) | Big swept arc over the hand; clips chin or desk | Exposed | 5 |
| **D** | **"Hidden blade" telescoping barrel** | The motor is on the wrist or plate. Two or three nested hex tubes (McMaster brass hex tubing 1/16–9/16", telescoping) carry the torque and slide out over the knuckle and along the finger. | Stowed tip at x ≈ 0, out at x ≈ 110, so **110 mm in 3 × 40 mm stages** (calc). Spring out in <0.05 s, or a cable reel. | End-stage collars locked by a twist detent or pawls | 0 g | Flat along the metacarpal. Nothing on the finger. | Tip exposed only when extended | 5 |
| **E** | **Flexible shaft, push-pull** | Motor at the wrist. A flex shaft in a sheath runs to the bit. Sliding the core 30 mm in its sheath extends the bit (Bowden style). | 30 mm, fast | Compressed core in the sheath. It buckles (guess). | About 5 g on the finger | Thin | Exposed | 3 |
| **F** | **Spring pen-click (no actuator)** | Heart-cam push-push latch as in a ballpoint pen. Press a thumb button on the radial side: the bit springs out. Press the tip on the bench (or the button) and it retracts and latches. | 30 mm. 5 g moved by 3 N spring: t = √(2·0.03/600) ≈ **0.01 s** (calc) | Cam pin seated in its notch, as a pen holds writing force. Needs a steel pin (guess). | Like B, about 20 g, or 0 g if on the plate | Same as B | Exposed | 4: loud click |
| **G** *(unusual)* | **Finger-straightening tendon ("extend my finger" literally)** | A cable is anchored on the plate and crosses the back of the MCP to a spring-loaded bit slider. Bending the MCP lengthens the dorsal path by r·θ and pulls the bit in. Straightening lets the spring push it out. A 2:1 pulley adds stroke. | 13 mm × 1.05 rad (60°) × 2 = **27 mm** (calc, r = 13 mm guess). As fast as the finger moves, so zero power and zero lag. | A pawl latches at full extension. The first 1–2 mm of cable travel lifts the pawl (lost motion). | About 20 g (B layout, no motor) | Like B plus a cable | Exposed | 5: the bit "breathes" with the finger |
| **H** *(remove the function)* | **Bit always out, capped** | The screwdriver holster is the detachable module. When it is clipped on, the bit is fixed at x ≈ 105 above the nail line (z ≈ +12), with a 1 g TPU or magnetic cap. When he doesn't need it, he unclips the whole holster (his own swap request). | None | Solid printed body: best stiffness | About 15–17 g (motor + bit + body, calc) | Shortest, about 12 mm tall | Pull cap, pull bit | 1 |

Also considered and folded in:
- **Scissor or lazy-tongs extender.** It has large stroke when compact, but cannot carry the bit's torque. The motor would then have to ride at the tip, which puts 20 g at x ≈ 110. Rejected.
- **Steel tape / STEM boom.** Same problem: it carries no torque. Rejected.

## Pros, cons and the risk that kills each one

| # | Pros | Cons | Killer risk |
|---|---|---|---|
| A | Bought motor with a screw already on it. Self-locks. Simple firmware. | 3.6 s is not "Iron Man". Heaviest on the finger: 34 g is 2× the budget. | Too slow and too heavy. Needs a custom lead screw to be fast, and then it no longer self-locks. |
| B | Only a 5 g rod moves. The motor stays near the MCP, so the moment is low. Fast with a servo. | Spline wear and wobble: 0.05 mm clearance over 15 mm engagement with a 45 mm overhang gives about ±0.15 mm at the tip (calc), which is fine. Needs a detent to hold the push. | Hex rod binding in a printed bore; needs a metal insert (guess). |
| C | Best show move. The twist goes straight into the plate. The finger is free to curl. | The 110 mm sweep needs clear space. Aims with the hand, not the finger. | **Swing collides with the face or objects.** It needs a torque-limited servo and a clear zone. |
| D | Most "Assassin's Creed". Nothing on the finger. Shortest twist path to the plate. | Three-stage telescope tolerance stack. Brass hex tube: τ = T/(2·A_m·t) ≈ 0.2/(2·10.6e-6·0.36e-3) ≈ 26 MPa (calc), so it is fine on torque but wobbles. | **Wobble at 110 mm reach**, plus a 110 mm spike off the knuckles if he makes a fist while it is out. |
| E | Motor mass off the hand. | Bend radius 80 mm vs a 10–15 mm finger radius (looked up, above). Wind-up. | **Physically cannot cross the MCP.** Drop it. |
| F | Zero power. 0.01 s "snikt". Cheapest. Pens prove the mechanism. | Manual: no button or app deploy. A spring-fired bit needs an eye-safe stand-off (guess). | Cam wear under 50 N of push; a printed cam will crush (guess). Needs metal parts. |
| G | Exactly his words: "extend my finger" extends the bit. **Retracts automatically when he curls the finger**, which fixes the spike hazard from finding 4. Zero power. | Pops out every time he points. Needs a lockout slider. Depends on hand size: r and θ must be measured on Forest. | **Unwanted deployment** near the eyes or face when he points casually. The lockout must default to locked. |
| H | Lightest, stiffest, nothing to fail. Fits the swap-module wish directly. | No wow. The bit is always present while the module is on. | Forest rejects it as "not technologically advanced". |

## Early shortlist for the next stage

1. **B + G hybrid.** Plunger-through-spline layout. The tendon gives "point to extend, curl to retract". A small servo or the thumb provides the lockout and override. Low finger mass, automatic safety retract, strong wow. **Needs a bench test of tendon stroke on Forest's hand.**
2. **D (hidden blade)** if the screwdriver is plate-mounted, which the wrap study's twist finding favours. It looks best and puts no mass on the finger. Wobble needs a prototype.
3. **H** as the fallback and the first printable baseline, and also as the battery-tester and laser module shape.
4. Drop **A** (too slow), **E** (cannot bend), and keep **C** only as a show variant.

Hand numbers to measure on Forest: dorsal moment arm at the MCP and PIP, finger length, and MCP flexion range (all drive G and the stroke).

## Sources

- Bit sizes: https://uk.rs-online.com/web/p/screwdriver-bits/1884027, https://wiha.com/nz/en/detail/6733b9a6bbdc80e40ac9d6d3844cd9f4
- Pololu micro gearmotor: https://www.pololu.com/product/2368/specs, https://www.pololu.com/product/997/specs
- DFRobot M3-shaft gearmotor: https://70ic.com/627897/FIT0577.pdf
- Bambu N20 M3: https://us.store.bambulab.com/products/n20-m3-threaded-shaft-reduction-gear-motor (from the brief; the page could not be fetched from this session)
- Push force on a Phillips bit: https://www.eng.mu.edu/nagurka/Hickok_Screwdriver-bit-head%20_HFES%202014_Final.pdf, https://en.wikipedia.org/wiki/Cam_out
- Flex shaft bend radius: https://www.machinedesign.com/motors-drives/article/21833481/flexible-rotary-shaft-operation-uses-and-advances
- Finger ROM: https://pmc.ncbi.nlm.nih.gov/articles/PMC4372184/table/tbl3, https://www.thieme-connect.com/products/ejournals/html/10.1055/s-0044-1788593
- Hex tubing: https://www.mcmaster.com/brass-alloy-260-tubing
- Servo speed: https://www.getfpv.com/electronics/servos/emax-es08ma-ii-12g-mini-metal-gear-analog-servo-for-rc-model.html
